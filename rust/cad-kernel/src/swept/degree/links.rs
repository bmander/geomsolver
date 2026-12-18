//! A paired set of edges can still pinch at a vertex. Trace the
//! directed link around each vertex, distinguishing both ends of a
//! loop edge and passing straight through collapsed chart edges.
use super::*;
use crate::topo::VertexId;

pub(super) fn vertex_links(b: &Brep) -> Result<(), VertexId> {
    let fans = vertex_fans(b)?;
    for v in b.vertex_ids() {
        if fans[v.index()].len() != 1 {
            return Err(v);
        }
    }
    Ok(())
}

/// Edge ends in cyclic order for each fan, encoded as twice the
/// edge index plus the endpoint. The first end of each cycle is
/// the least and cycles are in increasing order.
pub(super) fn vertex_fans(b: &Brep) -> Result<Vec<Vec<Vec<usize>>>, VertexId> {
    // Each oriented corner joins the arriving edge end to the departing
    // one. Manifold edge uses give each end one predecessor and successor.
    let mut next = vec![None; 2 * b.edges().len()];
    let mut fans = vec![Vec::new(); b.vertices().len()];
    for wire in b.faces().iter().flat_map(|f| &f.loops) {
        let mut edges = wire
            .iter()
            .filter(|c| !matches!(b[c.edge].curve, EdgeCurve::Degenerate));
        let Some(first) = edges.next() else {
            return Err(b[wire[0].edge].v[0]);
        };
        let mut prev = first;
        for c in edges.chain(std::iter::once(first)) {
            let (i, j) = (usize::from(!prev.reversed), usize::from(c.reversed));
            let (a, d) = (2 * prev.edge.index() + i, 2 * c.edge.index() + j);
            let v = b[prev.edge].v[i];
            if v != b[c.edge].v[j] || next[a].replace(d).is_some() {
                return Err(v);
            }
            prev = c;
        }
    }
    for start in 0..next.len() {
        if next[start].is_none() {
            continue;
        }
        let v = b.edges()[start / 2].v[start % 2];
        let mut at = start;
        let mut fan = Vec::new();
        loop {
            fan.push(at);
            at = next[at].take().ok_or(v)?;
            if at == start {
                break;
            }
        }
        fans[v.index()].push(fan);
    }
    Ok(fans)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn touching_poles_have_two_links_despite_balanced_edges() {
        let sphere = |z| crate::build::sphere([0., 0., z], [0., 0., 1.], 1.).unwrap();
        let pair = sphere(-1.).joined(&sphere(1.));
        assert!(pair.closed() && vertex_links(&pair).is_ok());
        let mut b = Brep::editor();
        let common = b.vertex([0.; 3]);
        let ids: Vec<_> = pair
            .vertices()
            .iter()
            .map(|v| {
                if norm(v.p) < 1e-12 {
                    common
                } else {
                    b.copy_vertex(v)
                }
            })
            .collect();
        for e in pair.edges() {
            b.copy_edge(e, e.v.map(|id| ids[id.index()]));
        }
        for f in pair.faces() {
            b.face(f.clone());
        }
        let pinched = b.finish_checked(1e-8).unwrap();
        assert_eq!(vertex_links(&pinched), Err(common));
    }
}
