//! Open intervals strictly inside individual poses. See PoseFill.lean.
//! The pose times propose witnesses. Their number and spacing never
//! supply an approximation to the swept boundary.
use super::*;

impl PoseSource {
    fn build(index: &SectionIndex) -> Option<Self> {
        let mut bounds = Vec::new();
        let mut cells = Vec::new();
        for i in 0..index.env.tool.faces().len() {
            let g = Start(i);
            for &args in index.domains.get(&g)? {
                let x = source(index.env, g, args)?.at;
                if x.into_iter().any(|c| c.0.is_none()) {
                    return None;
                }
                bounds.push(Bounds {
                    lo: x.map(Iv::lo),
                    hi: x.map(Iv::hi),
                });
                cells.push(SearchBox {
                    generator: g,
                    on_sheet: false,
                    args,
                });
            }
        }
        Some(Self {
            tree: Bvh::new(bounds.into_iter()),
            cells,
        })
    }

    // Use the cap equations for position only. A physical crossing
    // of a posed solid has no sweep-velocity selection condition.
    fn read(
        &self,
        index: &SectionIndex,
        line: &Projection,
        poses: &PoseCache,
        t: f64,
    ) -> Option<Vec<Span>> {
        let m = Pose::from(index.path.motion_jet(Iv::point(t).0?)?);
        let mut q = Query::new(line.origin, line.dir.map(Iv::mid), None, &[]);
        q.projection = *line;
        q.adaptive = true;
        let mut counts = ParallelReport::default();
        let equations = |cell| Equations {
            index,
            line,
            cell,
            shared: true,
            poses,
        };
        self.tree.query(
            |b| {
                let x = std::array::from_fn(|k| Iv::new(b.lo[k], b.hi[k]));
                line.residual(m.point(x)).into_iter().all(|v| v.has_zero())
            },
            |i| {
                let mut cell = self.cells[i];
                cell.args[2] = [t; 2];
                equations(cell).route(std::slice::from_mut(&mut q), 1, 512, &mut counts);
            },
        );
        let report = q.report;
        if report.roots.is_empty() || report.unresolved.len() > 128 {
            return None;
        }
        let mut hits = vec![];
        let mut add = |cell: SearchBox, x: Box3, certain: bool| -> Option<()> {
            let Start(i) = cell.generator else {
                return None;
            };
            let uv = [iv(x[0]), iv(x[1])];
            let inside = clip(index, i, uv, 0).or_else(|| clip(index, i, uv, 1));
            if inside == Some(false) {
                return Some(());
            }
            let p = source(index.env, cell.generator, x)?;
            let enter = if certain && inside == Some(true) {
                let n = matrix(m.r, cross3(p.d[0], p.d[1]));
                positive(dot3(n, line.dir)).map(|s| s == index.env.tool.faces()[i].reversed)
            } else {
                None
            };
            let depth = dot3(line.dir, m.point(p.at));
            let tight = equations(cell)
                .depth_range(x)
                .map_or(depth, |v| depth.meet(iv(v)));
            hits.push((tight.bounds()?, enter));
            Some(())
        };
        for mut r in report.roots {
            equations(r.unique).restrict(&mut r);
            add(r.unique, r.within, true)?;
        }
        for cell in report.unresolved {
            if let Some(x) = equations(cell).contract::<2>(cell.args) {
                add(cell, x, false)?;
            }
        }
        Some(gaps(hits))
    }
}

// A transverse crossing gives the material side. No other boundary
// can intervene before the next candidate. Overlapping candidates
// still bound the gap but cannot supply its orientation.
fn gaps(mut hits: Vec<(Span, Option<bool>)>) -> Vec<Span> {
    hits.sort_by(|a, b| a.0[0].total_cmp(&b.0[0]));
    let mut groups: Vec<(Span, Option<bool>)> = vec![];
    for (d, side) in hits {
        if let Some((range, s)) = groups.last_mut() {
            if range[1] >= d[0] {
                range[1] = range[1].max(d[1]);
                *s = None;
                continue;
            }
        }
        groups.push((d, side));
    }
    let mut out = vec![];
    for pair in groups.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if a.1 == Some(true) || b.1 == Some(false) {
            if a.1 == Some(false) || b.1 == Some(true) {
                return vec![];
            }
            out.push([a.0[1], b.0[0]]);
        }
    }
    out
}

pub(super) struct Witness {
    left: usize,
    tried: Vec<f64>,
    ranges: Vec<Span>,
}
impl Witness {
    pub(super) fn new(left: usize) -> Self {
        Self {
            left,
            tried: vec![],
            ranges: vec![],
        }
    }
    fn insert(&mut self, [mut lo, mut hi]: Span) {
        self.ranges.retain(|&[a, b]| {
            if lo < b && a < hi {
                lo = lo.min(a);
                hi = hi.max(b);
                false
            } else {
                true
            }
        });
        self.ranges.push([lo, hi]);
    }
    fn contains(&self, [l, h]: Span) -> bool {
        self.ranges.iter().any(|&[a, b]| a < l && h < b)
    }
    pub(super) fn covers(
        &mut self,
        index: &SectionIndex,
        line: &Projection,
        poses: &PoseCache,
        slab: Span,
        time: f64,
    ) -> bool {
        if self.contains(slab) {
            return true;
        }
        let [a, b] = index.env.span;
        let Some(tree) = index.pose_source.get_or_init(|| PoseSource::build(index)) else {
            return false;
        };
        // Try both sides of a possible contact. The actual proof
        // treats each time as an independent exact placement.
        for offset in [
            0., -0.03125, 0.03125, -0.0625, 0.0625, -0.015625, 0.015625, -0.125, 0.125,
        ] {
            if self.left == 0 {
                break;
            }
            let t = time + offset * (b - a);
            if !(a <= t && t <= b) || self.tried.contains(&t) {
                continue;
            }
            self.tried.push(t);
            self.left -= 1;
            if let Some(ranges) = tree.read(index, line, poses, t) {
                for r in ranges {
                    self.insert(r);
                }
                if self.contains(slab) {
                    return true;
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    #[test]
    fn uncertain_walls_stop_each_inward_side_and_open_ends_cannot_touch() {
        let a = ([0., 1.], Some(true));
        let b = ([7., 8.], Some(false));
        let unknown = ([3., 4.], None);
        assert_eq!(gaps(vec![b, unknown, a]), vec![[1., 3.], [4., 7.]]);
        assert!(gaps(vec![a, ([1., 5.], None), ([5., 7.], None), b]).is_empty());
        let mut w = Witness::new(0);
        w.insert([1., 3.]);
        w.insert([3., 7.]);
        assert!(!w.contains([2., 4.]));
        assert!(!w.contains([3., 3.]));
        w.insert([2.9, 3.1]);
        assert!(w.contains([2., 4.]));
        assert!(!w.contains([1., 4.]));
    }

    #[test]
    fn a_pose_proves_material_on_both_line_orientations_over_a_whole_chart() {
        let block = build::block([-1.; 3], [1.; 3]).unwrap();
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|v| [v, 0., 0.]), [0.; 3])
                .unwrap();
        let env = Envelope::new(&block, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let poses = Default::default();
        for s in [-1., 1.] {
            let dir = [2. * s, 0., 0.];
            let line = Query::region([0., -0.2, -0.3], [0., 0.2, 0.3], dir, &[])
                .unwrap()
                .projection;
            let mut w = Witness::new(1);
            // The pose at t=1/2 occupies [0.5,2.5] in x. Depth is
            // the dot product with the supplied direction.
            let slab = [3. * s - 1.9, 3. * s + 1.9];
            assert!(w.covers(&index, &line, &poses, slab, 0.5));
            assert!(w.covers(&index, &line, &poses, slab, 0.1));
            assert!(!w.covers(&index, &line, &poses, [s, s], 0.5));
            assert!(!w.covers(&index, &line, &poses, [5. * s, 5. * s], 0.5));
            let crossing = Query::region([0., 0.95, 0.], [0., 1.05, 0.], dir, &[])
                .unwrap()
                .projection;
            assert!(!Witness::new(2).covers(&index, &crossing, &poses, slab, 0.5));
        }
    }
}
