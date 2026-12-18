//! Lift a run to all rows of a transverse interval. Each endpoint is
//! now an enclosure of a graph, not a sample at the middle row.
use super::*;

#[derive(Debug)]
pub struct SectionStrip {
    pub transverse: Span,
    /// A family of runs. Use the atlas links for adjacency, since a
    /// long side can meet multiple shorter ones.
    pub run: SectionRun,
    /// Parameter enclosure over the whole strip.
    pub within: Box3,
}

#[derive(Debug, Clone, Copy)]
pub enum StripSeam {
    /// Constant origin coordinate, given as an absolute coordinate.
    Plane { axis: usize, value: f64 },
    /// One shared crossing graph over a transverse interval.
    Parameter { axis: usize, value: f64 },
}

#[derive(Debug, Clone, Copy)]
pub struct StripLink {
    /// From the upper end of the first strip to the lower end of the
    /// next, in the corresponding origin coordinate.
    pub strips: [usize; 2],
    pub seam: StripSeam,
    /// On a plane the other origin coordinate varies over this
    /// interval. On a parameter graph it is the transverse coordinate.
    pub span: Span,
}

#[derive(Debug)]
pub struct SectionAtlas {
    /// Scan and transverse origin axes, in that order.
    pub axes: [usize; 2],
    pub strips: Vec<SectionStrip>,
    /// Positive-length joins only. A missing link is not a trim.
    pub links: Vec<StripLink>,
    /// Raw supports for which strips may be missing. An event witness
    /// does not by itself resolve the two sides of a critical point.
    pub pending: Vec<EventBox>,
    pub splits: usize,
}

impl SectionAtlas {
    /// A representative strip per connected component of proved links.
    /// Unlinked pieces retain separate representatives. Connectivity
    /// implies neither global single-valuedness nor visibility.
    pub fn components(&self) -> Vec<usize> {
        let mut sets = crate::util::union_find::UnionFind::new(self.strips.len());
        for link in &self.links {
            let [a, b] = link.strips;
            sets.union(a, b);
        }
        (0..self.strips.len()).map(|i| sets.find(i)).collect()
    }
}

fn overlap([a, b]: Span, [c, d]: Span) -> Option<Span> {
    let l = a.max(c);
    let h = b.min(d);
    (l < h).then_some([l, h])
}

impl SectionStrip {
    // A guaranteed common scan interval over this whole strip.
    fn interior(&self) -> Span {
        [self.run.ends[0].position[1], self.run.ends[1].position[0]]
    }

    // The key identifies a shared plane or the same parameter level.
    // Source and knot limits never enter the join table.
    fn key(&self, cross: bool, end: usize) -> Option<(Generator, usize, u64)> {
        let s = self.run.support;
        let (a, v) = if cross {
            (4, self.transverse[end])
        } else {
            let e = self.run.ends[end];
            match e.cut {
                RunCut::Region => (3, e.position[0]),
                RunCut::Split { parameter, upper } => {
                    (parameter, s.args[parameter][upper as usize])
                }
                RunCut::Support { .. } => return None,
            }
        };
        Some((s.generator, a, limit_bits(v)))
    }
}

impl BoundaryCover<'_, '_, '_> {
    /// Cover a two-dimensional origin rectangle by single-valued
    /// strips. The other coordinate must be fixed, with the line
    /// direction transverse to this rectangle. The optional split
    /// budget applies only to additional transverse subdivisions.
    pub fn atlas(&self, axes: [usize; 2], steps: usize, limit: usize) -> Option<SectionAtlas> {
        let [a, b] = axes;
        if a >= 3 || b >= 3 || a == b {
            return None;
        }
        let root = &self.nodes()[0];
        let k = 3 - a - b;
        if root.lo[k] != root.hi[k]
            || self.tree.dir[k] == 0.
            || axes.iter().any(|&i| root.lo[i] >= root.hi[i])
        {
            return None;
        }
        let mut out = SectionAtlas {
            axes,
            strips: vec![],
            links: vec![],
            pending: vec![],
            splits: 0,
        };
        let poses = Default::default();
        let mut stack = Vec::new();
        for (id, node) in self.nodes().iter().enumerate() {
            let x = [node.lo[a], node.hi[a]];
            let y = [node.lo[b], node.hi[b]];
            for r in &node.roots {
                out.strips.push(SectionStrip {
                    transverse: y,
                    within: r.within,
                    run: SectionRun {
                        support: r.unique,
                        ends: x.map(|v| region(v, r.within)),
                    },
                });
            }
            for (pos, &cell) in node.unresolved.iter().enumerate() {
                if id == 0 && pos < self.tree.index.deferred.len() {
                    out.pending.push(EventBox {
                        support: cell,
                        scan: x,
                        transverse: y,
                        test: ProjectionTest::Unknown,
                        boundaries: vec![],
                    });
                } else {
                    out.pending
                        .push(self.classify(node.lo, axes, x, y, cell, &poses));
                }
            }
            let proj = Query::new(c3(node.lo), self.tree.dir, None, &[]).projection;
            for branch in &self.branches[id] {
                let sys = Equations {
                    index: self.tree.index,
                    line: &proj,
                    poses: &poses,
                    cell: branch.cell,
                    shared: true,
                };
                stack.push((y, 0));
                while let Some((span, depth)) = stack.pop() {
                    let mut origin = c3(node.lo);
                    origin[b] = iv(span);
                    match branch.clip_strip(&sys, origin, a, x, steps) {
                        Ok(None) => {}
                        Ok(Some(run)) => {
                            origin[a] = iv(x);
                            let v = branch.enclosure(origin);
                            let mut within = branch.cell.args;
                            for i in 0..3 {
                                within[i] =
                                    [within[i][0].max(v[i].lo()), within[i][1].min(v[i].hi())];
                            }
                            out.strips.push(SectionStrip {
                                transverse: span,
                                run,
                                within,
                            });
                        }
                        Err(()) => {
                            let [l, h] = span;
                            let m = l * 0.5 + h * 0.5;
                            if out.splits < limit && depth < 6 && l < m && m < h {
                                stack.push(([m, h], depth + 1));
                                stack.push(([l, m], depth + 1));
                                out.splits += 1;
                            } else {
                                out.pending.push(self.classify(
                                    node.lo,
                                    axes,
                                    x,
                                    span,
                                    branch.cell,
                                    &poses,
                                ));
                            }
                        }
                    }
                }
            }
        }
        for cross in [false, true] {
            let mut heads = BTreeMap::<_, Vec<usize>>::new();
            for (i, s) in out.strips.iter().enumerate() {
                if let Some(key) = s.key(cross, 0) {
                    heads.entry(key).or_default().push(i);
                }
            }
            for (i, s) in out.strips.iter().enumerate() {
                let Some(next) = s.key(cross, 1).and_then(|k| heads.get(&k)) else {
                    continue;
                };
                for &j in next {
                    let t = &out.strips[j];
                    if s.run.support.on_sheet != t.run.support.on_sheet {
                        continue;
                    }
                    let (seam, span) = if !cross && s.run.ends[1].cut != RunCut::Region {
                        let Some(span) = overlap(s.transverse, t.transverse) else {
                            continue;
                        };
                        if !adjacent(&s.run, &t.run) {
                            continue;
                        }
                        let RunCut::Split { parameter, upper } = s.run.ends[1].cut else {
                            continue;
                        };
                        let value = s.run.support.args[parameter][upper as usize];
                        (
                            StripSeam::Parameter {
                                axis: parameter,
                                value,
                            },
                            span,
                        )
                    } else {
                        let (axis, other, value, span, mut left, mut right) = if cross {
                            (
                                b,
                                a,
                                s.transverse[1],
                                overlap(s.interior(), t.interior()),
                                s.within,
                                t.within,
                            )
                        } else {
                            (
                                a,
                                b,
                                s.run.ends[1].position[0],
                                overlap(s.transverse, t.transverse),
                                s.run.ends[1].within,
                                t.run.ends[0].within,
                            )
                        };
                        let Some(span) = span else { continue };
                        if (0..3).any(|l| left[l][1] < right[l][0] || right[l][1] < left[l][0]) {
                            continue;
                        }
                        let mut o = c3(root.lo);
                        o[axis] = Iv::point(value);
                        o[other] = iv(span);
                        let line = Query::new(o, self.tree.dir, None, &[]).projection;
                        let (u, v) = (s.run.support, t.run.support);
                        let mut matched = contains(u, right) || contains(v, left);
                        for _ in 0..steps.min(2) {
                            if matched {
                                break;
                            }
                            for (cell, w) in [(u, &mut left), (v, &mut right)] {
                                let sys = Equations {
                                    index: self.tree.index,
                                    line: &line,
                                    poses: &poses,
                                    cell,
                                    shared: true,
                                };
                                if cell.on_sheet || matches!(cell.generator, Face(_)) {
                                    sys.tighten::<3>(w);
                                } else {
                                    sys.tighten::<2>(w);
                                }
                            }
                            matched = contains(u, right) || contains(v, left);
                        }
                        if !matched {
                            continue;
                        }
                        (StripSeam::Plane { axis, value }, span)
                    };
                    out.links.push(StripLink {
                        strips: [i, j],
                        seam,
                        span,
                    });
                }
            }
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;
    #[test]
    fn unequal_neighboring_strips_share_planes_and_crossing_graphs() {
        let ball = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&ball, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let u = std::f64::consts::FRAC_PI_2;
        // The same regular contact crosses t=0.5 for every height.
        let make = |x: [f64; 2], z: [f64; 2], split| {
            let mut n =
                RegionNode::new([x[0], 0., z[0]], [x[1], 0., z[1]], SectionReport::default());
            n.split = split;
            if n.split.is_none() {
                for t in [[0.49, 0.5], [0.5, 0.51]] {
                    n.unresolved.push(SearchBox {
                        generator: Face(0),
                        on_sheet: false,
                        args: [[u - 0.005, u + 0.005], [0.19, 0.24], t],
                    });
                }
            }
            n
        };
        let z = [0.2, 0.22];
        let right = [1.495, 1.51];
        let nodes = vec![
            make([1.49, 1.51], z, Some((0, 1))),
            make([1.49, 1.495], z, None),
            make(right, z, Some((2, 3))),
            make(right, [0.2, 0.21], None),
            make(right, [0.21, 0.22], None),
        ];
        let tree = RegionCover {
            index: &index,
            dir: [0., 1., 0.],
            nodes,
            tested: 0,
        };
        let cover = tree.continue_boundaries(10);
        assert!(cover.atlas([0, 0], 1, 1).is_none());
        assert!(cover.atlas([1, 0], 1, 1).is_none());
        let atlas = cover.atlas([0, 2], 4, 0).unwrap();
        assert!(atlas.pending.is_empty(), "{atlas:?}");
        assert_eq!(atlas.strips.len(), 5);
        let labels = atlas.components();
        assert!(labels.iter().all(|&i| i == labels[0]));
        let mut count = [0; 3];
        for e in &atlas.links {
            match e.seam {
                StripSeam::Plane { axis: 0, value } => {
                    assert_eq!(value, 1.495);
                    count[0] += 1;
                }
                StripSeam::Plane { axis: 2, value } => {
                    assert_eq!(value, 0.21);
                    count[1] += 1;
                }
                StripSeam::Parameter { axis: 2, value } => {
                    assert_eq!(value, 0.5);
                    let [l, h] = atlas.strips[e.strips[0]].run.ends[1].position;
                    assert!(l <= 1.5 && 1.5 <= h);
                    count[2] += 1;
                }
                _ => panic!("{e:?}"),
            }
        }
        assert_eq!(count, [2, 2, 2], "{atlas:?}");
    }
}
