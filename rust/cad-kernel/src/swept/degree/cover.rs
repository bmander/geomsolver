//! Cancel artificial cuts of one parameterized surface. Adjacent
//! faces must agree on the *same lift* of their common pcurve.
//! No surface fit, endpoint snapping or re-inversion of retained trims.
use super::*;
use crate::topo::{Coedge, EdgeId, FaceId, Pcurve, VertexId};

/// Indices refer to the original source, in the order of the
/// corresponding entities of the normalized source.
#[derive(Debug)]
pub struct SourceMap {
    pub patches: Vec<SourcePatch>,
    pub edges: Vec<EdgeId>,
    pub vertices: Vec<VertexId>,
    /// Original vertices with multiple disjoint fans. This is a
    /// cover of the same incident faces, never a manifold repair.
    pub pinches: Vec<VertexId>,
}

#[derive(Debug)]
pub struct SourcePatch {
    pub faces: Vec<FaceId>,
    /// Internal edges whose two oriented contributions cancel.
    pub cuts: Vec<EdgeId>,
}

/// A normalization of the input to an envelope. Requires valid
/// oriented source trims, including the choice of outer wire. Kernel
/// validation is numerical. See lean/SourcePartition.lean for the
/// winding identity and its hypotheses.
pub struct SourceCover {
    pub tool: Brep,
    pub map: SourceMap,
}

fn same(a: &Pcurve, b: &Pcurve) -> bool {
    match (a, b) {
        (Pcurve::Line { a, b }, Pcurve::Line { a: c, b: d })
        | (Pcurve::Inverse { a, b }, Pcurve::Inverse { a: c, b: d }) => a == c && b == d,
        (Pcurve::Curve(a), Pcurve::Curve(b)) => a == b,
        _ => false,
    }
}

fn links_of(b: &Brep) -> Result<Vec<Vec<Vec<usize>>>, KernelError> {
    links::vertex_fans(b).map_err(|v| {
        KernelError::new(
            crate::Kind::NotManifold,
            format!("disconnected source link at vertex {v}"),
        )
        .at(crate::Witness::Point(b[v].p))
    })
}

impl SourceCover {
    /// Only the two outer wires of distinct, equally oriented faces
    /// can cancel. Holes and unmatched cuts retain their original uses.
    /// The tolerance is for native validation, never for cancellation.
    pub fn new(tool: &Brep, tol: f64) -> Result<Self, KernelError> {
        if !(tol.is_finite() && tol > 0.) || tool.faces().is_empty() || !tool.closed() {
            return Err(KernelError::failed(
                "expected a closed source and positive finite tolerance",
            ));
        }
        tool.check(tol)?;
        let original = links_of(tool)?;
        let pinches: Vec<_> = tool
            .vertex_ids()
            .filter(|v| original[v.index()].len() > 1)
            .collect();
        let mut graph = vec![Vec::new(); tool.faces().len()];
        let mut twin = vec![None; tool.edges().len()];
        for id in tool.edge_ids() {
            let [a, b] = tool.edge_uses(id) else { continue };
            if a.face == b.face || a.lp != 0 || b.lp != 0 {
                continue;
            }
            let (f, g) = (&tool[a.face], &tool[b.face]);
            let (u, v) = (&f.loops[0][a.at], &g.loops[0][b.at]);
            if f.reversed == g.reversed
                && f.surface == g.surface
                && u.reversed != v.reversed
                && same(&u.pcurve, &v.pcurve)
            {
                graph[a.face.index()].push((b.face, id));
                graph[b.face.index()].push((a.face, id));
                twin[id.index()] = Some([(a.face, a.at), (b.face, b.at)]);
            }
        }
        let mut seen = vec![false; graph.len()];
        let mut patches = Vec::new();
        for first in tool.face_ids() {
            if seen[first.index()] {
                continue;
            }
            seen[first.index()] = true;
            let mut stack = vec![first];
            let mut patch = SourcePatch {
                faces: Vec::new(),
                cuts: Vec::new(),
            };
            while let Some(i) = stack.pop() {
                patch.faces.push(i);
                for &(j, id) in &graph[i.index()] {
                    if i < j {
                        patch.cuts.push(id)
                    }
                    if !std::mem::replace(&mut seen[j.index()], true) {
                        stack.push(j)
                    }
                }
            }
            patch.faces.sort_unstable();
            patch.cuts.sort_unstable();
            patches.push(patch);
        }
        let mut b = Brep::editor();
        let edges: Vec<_> = tool
            .edge_ids()
            .filter(|id| twin[id.index()].is_none())
            .collect();
        let mut kept = vec![false; tool.vertices().len()];
        for &id in &edges {
            for v in tool[id].v {
                kept[v.index()] = true
            }
        }
        let vertices: Vec<_> = tool.vertex_ids().filter(|v| kept[v.index()]).collect();
        let mut vertex = vec![None; kept.len()];
        for &v in &vertices {
            vertex[v.index()] = Some(b.copy_vertex(&tool[v]))
        }
        let mut edge = vec![None; twin.len()];
        for &id in &edges {
            let e = &tool[id];
            edge[id.index()] = Some(b.copy_edge(e, e.v.map(|v| vertex[v.index()].unwrap())));
        }
        let carry = |c: &Coedge| Coedge {
            edge: edge[c.edge.index()].unwrap(),
            ..c.clone()
        };
        // On the permutation of directed outer sides, arriving at
        // a cut means crossing to its mate then taking the successor
        // there. The first return on retained sides must be one wire.
        let mut passed: Vec<_> = tool
            .faces()
            .iter()
            .map(|f| vec![false; f.loops[0].len()])
            .collect();
        for patch in &patches {
            let mut face = tool[patch.faces[0]].clone();
            let fail = || {
                KernelError::refused("source cuts do not yield one exterior trim wire")
                    .of(crate::About::Face(patch.faces[0].index()))
            };
            let total = patch
                .faces
                .iter()
                .map(|&i| tool[i].loops[0].len())
                .sum::<usize>()
                - 2 * patch.cuts.len();
            let start = patch
                .faces
                .iter()
                .find_map(|&i| {
                    tool[i].loops[0]
                        .iter()
                        .position(|c| twin[c.edge.index()].is_none())
                        .map(|j| (i, j))
                })
                .ok_or_else(fail)?;
            let mut at = start;
            let mut wire = Vec::with_capacity(total);
            loop {
                let (i, j) = at;
                if std::mem::replace(&mut passed[i.index()][j], true) {
                    return Err(fail());
                }
                let side = &tool[i].loops[0][j];
                let (k, m) = match twin[side.edge.index()] {
                    Some([a, b]) => {
                        if a == at {
                            b
                        } else {
                            a
                        }
                    }
                    None => {
                        wire.push(carry(side));
                        at
                    }
                };
                at = (k, (m + 1) % tool[k].loops[0].len());
                if at == start {
                    break;
                }
            }
            if wire.len() != total {
                return Err(fail());
            }
            face.loops = vec![wire];
            for &i in &patch.faces {
                for hole in &tool[i].loops[1..] {
                    face.loops.push(hole.iter().map(carry).collect());
                }
            }
            b.face(face);
        }
        let tool = b.finish_checked(tol)?;
        // Edge compaction preserves index order. Project each old
        // cyclic sequence onto the retained ends, then compare
        // exactly. An existing pinched vertex cannot lose a fan.
        let actual = links_of(&tool)?;
        for (v, fans) in original.into_iter().enumerate() {
            let n = fans.len();
            let mut expected = Vec::new();
            for fan in fans {
                let mut kept: Vec<_> = fan
                    .into_iter()
                    .filter_map(|end| edge[end / 2].map(|id| 2 * id.index() + end % 2))
                    .collect();
                if let Some((k, _)) = kept.iter().enumerate().min_by_key(|(_, x)| **x) {
                    kept.rotate_left(k);
                    expected.push(kept)
                }
            }
            expected.sort_unstable();
            if (n > 1 && expected.len() != n)
                || match vertex[v] {
                    Some(id) => actual[id.index()] != expected,
                    None => !expected.is_empty(),
                }
            {
                return Err(KernelError::refused(format!(
                    "source link changed at vertex {v}"
                )));
            }
        }
        Ok(Self {
            tool,
            map: SourceMap {
                patches,
                edges,
                vertices,
                pinches,
            },
        })
    }
}

impl SourceMap {
    /// Carry a source generator to the normalized chart without
    /// changing its parameters. Removed artificial edge generators
    /// have no image. Their face contacts still have an image.
    pub fn project(&self, g: Generator) -> Option<Generator> {
        use Generator::*;
        let patch = |i: usize| {
            self.patches
                .iter()
                .position(|p| p.faces.iter().any(|f| f.index() == i))
        };
        Some(match g {
            Edge(i) => Edge(self.edges.binary_search_by_key(&i, |e| e.index()).ok()?),
            Start(i) => Start(patch(i)?),
            End(i) => End(patch(i)?),
            Face(i) => Face(patch(i)?),
            Knot(i, k, v) => Knot(patch(i)?, k, v),
            Slid(_) => return None,
        })
    }
}

// For complete component reconstruction we can also check the
// positive local winding hypothesis directly. A single convex
// polygon may have collinear vertices from further subdivision.
pub(super) fn positive_tile(face: &crate::Face, domain: [[f64; 2]; 2]) -> bool {
    use crate::util::predicates::orient2;
    let [wire] = face.loops.as_slice() else {
        return false;
    };
    if face.reversed || wire.len() < 3 {
        return false;
    }
    let mut sides = Vec::new();
    for c in wire {
        let Pcurve::Line { a, b } = c.pcurve else {
            return false;
        };
        // Keep exact expansion determinants clear of overflow and
        // underflow, including products of the low expansion terms.
        if !(0..2).all(|k| {
            domain[k][0] <= a[k]
                && a[k] <= domain[k][1]
                && domain[k][0] <= b[k]
                && b[k] <= domain[k][1]
                && [a[k], b[k]]
                    .iter()
                    .all(|&x| x == 0. || (1e-90..=1e90).contains(&x.abs()))
        }) {
            return false;
        }
        sides.push(if c.reversed { (b, a) } else { (a, b) });
    }
    for (i, &(a, b)) in sides.iter().enumerate() {
        if b != sides[(i + 1) % sides.len()].0 || sides[..i].iter().any(|s| s.0 == a) {
            return false;
        }
        let mut inside = false;
        for &(p, _) in &sides {
            match orient2(a, b, p) {
                -1 => return false,
                1 => inside = true,
                _ => (),
            }
        }
        if !inside {
            return false;
        }
    }
    true
}

#[cfg(test)]
#[path = "partition_tests.rs"]
mod tests;
