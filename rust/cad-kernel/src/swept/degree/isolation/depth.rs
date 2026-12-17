//! Compare depths at the same line origin. See lean/DepthGap.lean.
use super::*;

#[derive(Clone, Copy)]
struct Depth {
    center: Iv,
    slope: [Iv; 2],
}

impl Equations<'_, '_, '_> {
    // Differentiate the implicit equations along a segment of origins.
    // The right side is (project(delta), 0). Append the fixed-coordinate
    // equation for a two-parameter support. The depth row times the
    // inverse Jacobian gives the response to the projected displacement.
    fn slope(&self, x: Box3) -> Option<[Iv; 2]> {
        let (_, [a, b, c]) = self.read(x)?;
        let g = self.cell.generator;
        let c = match g {
            Face(_) => c,
            Start(_) | End(_) => c3([0., 0., 1.]),
            Edge(_) | Knot(..) => c3([0., 1., 0.]),
        };
        let bc = cross3(b, c);
        let det = dot3(a, bc);
        if det.has_zero() {
            return None;
        }
        let mut src = source(self.index.env, g, x)?;
        if let Face(i) = g {
            if let Surface::BSpline(_, net) = &self.index.env.tool.faces()[i].surface {
                // Use the same one-sided partials as the contact row.
                if let Some((q, _)) =
                    net.contact_span([self.cell.args[0], self.cell.args[1]], [x[0], x[1]])
                {
                    if !q.proved {
                        return None;
                    }
                    src = q;
                }
            }
        }
        let m = Pose::from(self.index.path.motion_jet(iv(x[2]).0?)?);
        let row = [
            matrix(m.r, src.d[0]),
            matrix(m.r, src.d[1]),
            m.velocity(src.at),
        ]
        .map(|v| dot3(self.line.dir, v));
        Some([bc, cross3(c, a)].map(|v| dot3(row, v) / det))
    }

    fn center_depth(&self, mut root: RootBox) -> Option<Iv> {
        self.restrict(&mut root);
        let x = root.within;
        let src = source(self.index.env, root.unique.generator, x)?;
        let m = Pose::from(self.index.path.motion_jet(iv(x[2]).0?)?);
        Some(dot3(self.line.dir, m.point(src.at)))
    }
}

fn gap(a: Depth, b: Depth, delta: [Iv; 2]) -> Iv {
    b.center - a.center
        + (b.slope[0] - a.slope[0]) * delta[0]
        + (b.slope[1] - a.slope[1]) * delta[1]
}

pub(super) fn order(
    index: &SectionIndex,
    proj: &Projection,
    poses: &PoseCache,
    stack: &mut [Candidate],
) -> Result<(), SelectionIssue> {
    stack.sort_unstable_by(|a, b| a.depth[0].total_cmp(&b.depth[0]));
    let mut start = 0;
    while start < stack.len() {
        // Only spend the extra evaluations on connected groups of
        // overlapping intervals. A wide interval may contain many
        // disjoint ones. Reorder the entire group together.
        let mut end = start + 1;
        let mut high = stack[start].depth[1];
        while end < stack.len() && stack[end].depth[0] <= high {
            high = high.max(stack[end].depth[1]);
            end += 1;
        }
        if end - start > 1 {
            relative_order(index, proj, poses, &mut stack[start..end])?;
        }
        start = end;
    }
    Ok(())
}

fn relative_order(
    index: &SectionIndex,
    proj: &Projection,
    poses: &PoseCache,
    stack: &mut [Candidate],
) -> Result<(), SelectionIssue> {
    let mid = proj
        .origin
        .map(|w| Iv::point(w.mid().clamp(w.lo(), w.hi())));
    let center = Projection {
        origin: mid,
        ..*proj
    };
    let delta = proj.project(sub3(proj.origin, mid));
    let mut group = Vec::with_capacity(stack.len());
    for &v in stack.iter() {
        let sys = Equations {
            index,
            line: proj,
            cell: v.root.unique,
            shared: true,
            poses,
        };
        let slope = sys.slope(v.root.within).unwrap_or([Iv::ANY; 2]);
        let at = Equations {
            line: &center,
            ..sys
        };
        let center = at.center_depth(v.root).unwrap_or(Iv::ANY).meet(iv(v.depth));
        group.push((v, Depth { center, slope }));
    }
    // Center order is only a proposal. Every adjacent pair must
    // separate on the full box, either absolutely or by its gap.
    group.sort_unstable_by(|a, b| a.1.center.lo().total_cmp(&b.1.center.lo()));
    for pair in group.windows(2) {
        let [(a, da), (b, db)] = [pair[0], pair[1]];
        if a.depth[1] >= b.depth[0] && !(gap(da, db, delta).lo() > 0.) {
            return Err(SelectionIssue::Depth(Box::new([a.root, b.root])));
        }
    }
    for (dst, (v, _)) in stack.iter_mut().zip(group) {
        *dst = v;
    }
    Ok(())
}
