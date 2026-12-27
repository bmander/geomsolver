//! A corner of two arcs, at a vertex where the line between two faces bends.
//!
//! A ring's own two seams meet at right angles. What a Boolean leaves of the
//! ring can have both for edges between the same two faces, and their vertex
//! has no third. A contact that goes over that vertex, and the cap that ends
//! there, come to it along the one edge and go on along the other. Two arcs
//! between the same two sheets say of their corner only that it is on a line,
//! and what says where is the vertex.
use super::*;
use SeamKind::{Boundary, Smooth};

impl Envelope<'_> {
    /// Whether two arcs can be the two sides of a bend.
    pub(super) fn can_bend(a: &Seam, b: &Seam) -> bool {
        let same = a.sides[0].generator == b.sides[1].generator && a.sides[1].generator == b.sides[0].generator;
        same && a.kind == b.kind
            && match a.sides.map(|h| h.generator) {
                [Generator::Face(i), Generator::Face(j)] => a.kind == Smooth && i != j,
                [Generator::Start(i), Generator::Start(j)] | [Generator::End(i), Generator::End(j)] => {
                    a.kind == Boundary && i != j
                }
                _ => false,
            }
    }

    /// The corner that two arcs along two edges of the same two faces end at.
    pub(super) fn bend(&self, [a, b]: [&Seam; 2], reach: f64) -> Option<Junction> {
        if !Self::can_bend(a, b) {
            return None;
        }
        let faces = a.sides.map(|h| match h.generator {
            Generator::Face(i) | Generator::Start(i) | Generator::End(i) => i,
            _ => unreachable!("only faces and caps bend"),
        });
        let of = |i: usize| self.tool.faces()[i].loops.iter();
        let shared = |e| of(faces[1]).flatten().any(|c| c.edge == e);
        // Two edges one after the other on the first, and both of the second.
        let bends = of(faces[0]).flat_map(|l| (0..l.len()).map(move |k| [&l[k], &l[(k + 1) % l.len()]]));
        let bends = bends.filter(|[c, d]| c.edge != d.edge && shared(c.edge) && shared(d.edge));
        let t = mean(a.sides[0].args[2], b.sides[0].args[2]);
        let cap = match a.sides[0].generator {
            Generator::Start(_) => Some(self.span[0]),
            Generator::End(_) => Some(self.span[1]),
            _ => None,
        };
        let near = |p: V| [a, b].iter().all(|s| norm(sub(s.point, p)) <= reach);
        let mut found = bends.filter_map(|[c, _]| {
            let e = self.tool.edge(c.edge);
            let end = usize::from(!c.reversed);
            let t = match cap {
                Some(t) => t,
                None => {
                    let i = self.edges.iter().position(|&id| id == c.edge)?;
                    let met = self.coedge_contact(i, e.t[end], t, faces[0], Some(faces[1]), None);
                    met.ok()??.sides[0].args[2]
                }
            };
            let point = self.pose(t)?.point(self.tool.vertices()[e.v[end].index()].p);
            if !near(point) {
                return None;
            }
            let sectors = a.sides.map(|h| self.sheet_at(&h, point, t));
            let sectors = sectors.into_iter().collect::<Option<Vec<_>>>()?;
            let gap = sectors.iter().map(|h| norm(sub(h.point, point))).fold(0., f64::max);
            Some(Junction { point, sectors, gap })
        });
        let one = found.next()?;
        found.next().is_none().then_some(one)
    }
}
