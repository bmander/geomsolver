//! Recover a single branch through many fragments. The proof of
//! uniqueness always refers to one common parameter box, even when
//! individual origin tiles contract it differently. See SupportFamily.lean.
use super::*;

fn hull(a: Box3, b: Box3) -> Box3 {
    [0, 1, 2].map(|i| [a[i][0].min(b[i][0]), a[i][1].max(b[i][1])])
}

fn pad(x: Span, limits: Span, fraction: f64) -> Span {
    let gap = (width(x) * fraction).max(x[0].abs().max(x[1].abs()).max(1.) * 128. * f64::EPSILON);
    [(x[0] - gap).max(limits[0]), (x[1] + gap).min(limits[1])]
}

enum Tile {
    Included(Box3),
    Empty,
    Undecided,
}

impl Recovery<'_> {
    // Contract from the entire common box, retaining slack for a
    // subsequent strict inclusion. Never use one child's contraction
    // as the search domain of its sibling.
    fn tile<const N: usize>(&mut self, eq: &Equations) -> Tile {
        let axes = eq.cell.axes();
        let mut x: [Span; N] = std::array::from_fn(|k| eq.cell.args[axes[k]]);
        for _ in 0..6 {
            if *self.tested >= self.limit {
                return Tile::Undecided;
            }
            *self.tested += 1;
            let (m, delta) = isolate::about(&x);
            let (f, j) = eq.over(&x);
            if f.iter().any(|v| !v.has_zero()) {
                return Tile::Empty;
            }
            if (0..N).any(|k| !(x[k][0] <= m[k] && m[k] <= x[k][1])) {
                return Tile::Undecided;
            }
            let fm = eq.value(m);
            let Ok((y, image)) = isolate::image(m, delta, fm, j) else {
                return Tile::Undecided;
            };
            if (0..N).all(|i| x[i][0] < image[i].lo() && image[i].hi() < x[i][1]) {
                return Tile::Included(eq.lift(image.map(|z| [z.lo(), z.hi()])));
            }

            // Interval Gauss-Seidel on Y J (x-m) = -Y F(m). Keep the
            // latest enclosure of each coordinate for subsequent rows.
            // This step can only contract, never certify existence.
            let mut d = delta;
            for i in 0..N {
                if image[i].lo() > x[i][1] || image[i].hi() < x[i][0] {
                    return Tile::Empty;
                }
                d[i] = d[i].meet(image[i] - Iv::point(m[i]));
            }
            for (i, row) in y.into_iter().enumerate() {
                let dot =
                    |v: [Iv; N]| (0..N).fold(Iv::point(0.), |a, k| a + Iv::point(row[k]) * v[k]);
                let coeff = |k: usize| dot(std::array::from_fn(|l| j[l][k]));
                let diag = coeff(i);
                if diag.has_zero() {
                    continue;
                }
                let rhs = (0..N)
                    .filter(|&k| k != i)
                    .fold(-dot(fm), |b, k| b - coeff(k) * d[k]);
                let step = rhs / diag;
                if step.hi() < d[i].lo() || d[i].hi() < step.lo() {
                    return Tile::Empty;
                }
                d[i] = d[i].meet(step);
            }
            let mut next = x;
            for i in 0..N {
                let v = Iv::point(m[i]) + d[i];
                let clipped = [v.lo().max(x[i][0]), v.hi().min(x[i][1])];
                if clipped[1] < clipped[0] {
                    return Tile::Empty;
                }
                next[i] = pad(clipped, x[i], 0.04);
            }
            if next == x {
                return Tile::Undecided;
            }
            x = next;
        }
        Tile::Undecided
    }

    pub(super) fn family(
        &mut self,
        index: &SectionIndex,
        node: &RegionNode,
        dir: V,
        g: Generator,
        poses: &PoseCache,
    ) -> bool {
        let mut pieces = node.unresolved.iter().filter(|b| b.generator == g);
        let Some(&first) = pieces.next() else {
            return false;
        };
        let Some(domains) = index.domains.get(&g) else {
            return false;
        };
        let Some(domain) = common_chart(index, first, domains) else {
            return false;
        };
        let mut cell = first;
        for &p in pieces {
            if p.on_sheet != cell.on_sheet || common_chart(index, p, domains) != Some(domain) {
                return false;
            }
            cell.args = hull(cell.args, p.args);
        }
        cell.args = [0, 1, 2].map(|k| pad(cell.args[k], domain[k], 0.25));
        let mut todo = vec![(node.lo, node.hi, 0)];
        let mut joint = None;
        while let Some((lo, hi, level)) = todo.pop() {
            let line =
                Query::new([0, 1, 2].map(|k| Iv::new(lo[k], hi[k])), dir, None, &[]).projection;
            let eq = Equations {
                index,
                line: &line,
                cell,
                shared: true,
                poses,
            };
            let root = if cell.on_sheet || matches!(g, Face(_)) {
                self.tile::<3>(&eq)
            } else {
                self.tile::<2>(&eq)
            };
            match root {
                Tile::Included(bound) => {
                    joint = Some(joint.map_or(bound, |other| hull(other, bound)));
                    continue;
                }
                // Even one missing tile rules out a full branch. The
                // caller keeps the fragments on every tile in that case.
                Tile::Empty => return false,
                Tile::Undecided => {}
            }
            if level >= 4 || *self.tested >= self.limit {
                return false;
            }
            let Some((k, mid)) = RegionNode::bisect_box(lo, hi, dir) else {
                return false;
            };
            let (mut a, mut b) = (lo, hi);
            a[k] = mid;
            b[k] = mid;
            todo.push((a, hi, level + 1));
            todo.push((lo, b, level + 1));
        }
        joint.is_some_and(|within| {
            self.add(RootBox {
                unique: cell,
                within,
                hit: None,
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build, nurbs::BSpline};

    #[test]
    fn one_branch_across_origin_tiles_and_smooth_knots() {
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|v| [v, 0., 0.]), [0.; 3])
                .unwrap();
        let block = build::block([-1.; 3], [1.; 3]).unwrap();
        let id = block
            .edge_ids()
            .find(|&e| {
                let [a, b] = block.edge(e).v.map(|v| block[v].p);
                a[2] != b[2]
            })
            .unwrap();
        let edge = block.edge(id);
        let [a, b] = edge.v.map(|v| block[v].p);
        let at = |t: f64| [0, 1, 2].map(|k| a[k] + t * (b[k] - a[k]));
        let z = |u: f64| at((u + u * u) * 0.5)[2];
        for double in [false, true] {
            // Same straight edge with nonlinear parameter (u+u²)/2.
            // Insert a knot once or twice. Only the first case proves
            // a common smooth chart from the knot vector alone.
            let mut knots = vec![0., 0., 0., 0.5, 1., 1., 1.];
            let mut coeff = vec![0., 0.125, 0.625, 1.];
            if double {
                knots.insert(3, 0.5);
                coeff.insert(2, 0.375);
            }
            let spline = BSpline::of(2, knots, coeff.into_iter().map(at).collect(), None, false);
            let mut edit = block.clone().edit();
            edit.replace_edge(
                id,
                EdgeCurve::Curve(Curve::BSpline(spline.into())),
                [0., 1.],
                edge.v,
            );
            edit.map_coedges(|_, _, _, co| {
                if co.edge == id {
                    use crate::topo::Pcurve;
                    if let Pcurve::Line { a, b } = co.pcurve {
                        co.pcurve = Pcurve::Inverse { a, b };
                    }
                }
            });
            let tool = edit.finish_checked(1e-8).unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            let g = Edge(env.edges.iter().position(|&e| e == id).unwrap());
            let part = |u| SearchBox {
                generator: g,
                on_sheet: false,
                args: [u, [0.; 2], [0.46, 0.54]],
            };
            let mut node = RegionNode {
                lo: [a[0] + 1.5, 0., z(0.2).min(z(0.8))],
                hi: [a[0] + 1.5, 0., z(0.2).max(z(0.8))],
                roots: vec![],
                unresolved: vec![part([0.20, 0.5]), part([0.5, 0.8])],
                tested: 0,
                split: None,
            };
            let run = |node: &RegionNode, limit| {
                let mut count = 0;
                let mut r = Recovery {
                    known: vec![],
                    tested: &mut count,
                    limit,
                };
                let ok = r.family(&index, node, [0., 1., 0.], g, &Default::default());
                assert_eq!(r.known.len(), usize::from(ok));
                assert!(*r.tested <= limit);
                r.known.pop()
            };
            assert!(run(&node, 1).is_none());
            let result = run(&node, 256);
            if double {
                assert!(result.is_none());
                node.unresolved[1] = part([0.5; 2]);
                assert!(common_chart(&index, node.unresolved[1], &index.domains[&g]).is_none());
                continue;
            }
            let root = result.unwrap();
            for u in [0.2, 0.5, 0.8] {
                assert!(contains(root.within, [[u; 2], [0.; 2], [0.5; 2]]));
            }
            node.unresolved.reverse();
            assert_eq!(run(&node, 256).unwrap().within, root.within);
            // One child escapes the physical parameter range.
            node.hi[2] = 1.1;
            assert!(run(&node, 256).is_none());
        }
    }
}
