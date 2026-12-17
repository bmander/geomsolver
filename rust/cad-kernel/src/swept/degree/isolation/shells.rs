//! Assemble the selected annuli and disks. Edges are entire regular
//! cycles. Their proof subdivisions need not match on opposite sides.
use super::*;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy)]
pub enum BoundaryIssue {
    Cap(Generator),
    Wall(usize),
    /// The supplied bands may omit a speed zero.
    Coverage {
        face: usize,
        args: Box3,
    },
    Incidence(Generator),
}

#[derive(Debug)]
pub struct PeriodicBoundary {
    pub caps: Vec<CapAtlas>,
    pub walls: Vec<ContactWall>,
    pub exclusion_tests: usize,
    pub graph: Result<ShellGraph, BoundaryIssue>,
}

#[derive(Debug, Clone, Copy)]
pub struct CycleUse {
    pub region: usize,
    /// Cap transition ordinal in increasing meridian order or
    /// the end (0 or 1) of a wall.
    pub slot: usize,
    /// Orientation of the boundary use in local angular coordinates.
    pub increasing: bool,
}

#[derive(Debug)]
pub struct ClosedRegion {
    pub generator: Generator,
    /// The corresponding ContactWall index, for a side wall.
    pub wall: Option<usize>,
    /// One boundary for a disk, two for an annulus.
    pub cycles: Vec<usize>,
}

#[derive(Debug)]
pub struct ShellGraph {
    pub regions: Vec<ClosedRegion>,
    /// Opposing uses. Local angular directions need not agree
    /// between different source parameterizations.
    pub cycles: Vec<[CycleUse; 2]>,
    /// Connected components by region index.
    pub shells: Vec<Vec<usize>>,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Key {
    Wall(usize, Generator),
    Tie(Generator, Generator),
}

#[derive(Default)]
struct Assembly {
    regions: Vec<ClosedRegion>,
    uses: BTreeMap<Key, Vec<CycleUse>>,
}

impl Assembly {
    fn region(&mut self, g: Generator, wall: Option<usize>, edges: &[(Key, usize, bool)]) {
        let region = self.regions.len();
        self.regions.push(ClosedRegion {
            generator: g,
            wall,
            cycles: Vec::new(),
        });
        for &(key, slot, increasing) in edges {
            self.uses.entry(key).or_default().push(CycleUse {
                region,
                slot,
                increasing,
            });
        }
    }

    fn cap(
        &mut self,
        atlas: &CapAtlas,
        ring: bool,
        walls: &[ContactWall],
    ) -> Result<(), BoundaryIssue> {
        let g = atlas.cap;
        let fail = BoundaryIssue::Incidence(g);
        let mut ids = Vec::new();
        for c in &atlas.columns {
            let mut row = Vec::new();
            for (k, (other, root, below)) in c.transitions().enumerate() {
                let key = match other {
                    Face(i) => {
                        // On the same face these are sign-equivalent
                        // normal-speed graphs. Rim uses are opposed
                        // iff their meridian sign orders agree. Two
                        // such brackets sharing a point have the same
                        // zero (CapVisibility.commonRoot).
                        let mut found = walls.iter().enumerate().filter(|(_, w)| {
                            w.face == i
                                && w.band[0] <= root[1]
                                && root[0] <= w.band[1]
                                && (w.tiles[0].forward ^ matches!(g, End(_))) == below
                        });
                        let id = found.next().ok_or(fail)?.0;
                        if found.next().is_some() {
                            return Err(fail);
                        }
                        Key::Wall(id, g)
                    }
                    Start(_) | End(_) => Key::Tie(g.min(other), g.max(other)),
                    _ => return Err(fail),
                };
                row.push((key, k, !below));
            }
            if row.is_empty() || (!ids.is_empty() && row != ids) {
                return Err(fail);
            }
            ids = row;
        }
        // An increasing use bounds an exposed interval from below.
        // A collapsed pole is a disk center, not a physical edge.
        for (j, &e) in ids.iter().enumerate() {
            if e.2 {
                if j + 1 < ids.len() || ring {
                    let top = ids[(j + 1) % ids.len()];
                    if top.2 {
                        return Err(fail);
                    }
                    self.region(g, None, &[e, top]);
                } else {
                    self.region(g, None, &[e]);
                }
            } else if j == 0 && !ring {
                self.region(g, None, &[e]);
            } else if !ids[(j + ids.len() - 1) % ids.len()].2 {
                return Err(fail);
            }
        }
        Ok(())
    }

    fn finish(mut self) -> Result<ShellGraph, BoundaryIssue> {
        let mut cycles = Vec::new();
        for (key, row) in self.uses {
            let fail = match key {
                Key::Wall(_, g) | Key::Tie(g, _) => BoundaryIssue::Incidence(g),
            };
            let [a, b] = *row.as_slice() else {
                return Err(fail);
            };
            let ra = &self.regions[a.region];
            let rb = &self.regions[b.region];
            let ok = match key {
                Key::Wall(_, _) => {
                    ra.wall.is_some() != rb.wall.is_some() && a.increasing != b.increasing
                }
                // Each atlas found just one complete curve with
                // the same two active endpoints. See reciprocal.
                Key::Tie(_, _) => ra.generator != rb.generator,
            };
            if !ok {
                return Err(fail);
            }
            for side in [a, b] {
                self.regions[side.region].cycles.push(cycles.len());
            }
            cycles.push([a, b]);
        }
        let mut seen = vec![false; self.regions.len()];
        let mut shells = Vec::new();
        for i in 0..self.regions.len() {
            if seen[i] {
                continue;
            }
            let mut stack = vec![i];
            let mut shell = Vec::new();
            while let Some(j) = stack.pop() {
                if std::mem::replace(&mut seen[j], true) {
                    continue;
                }
                shell.push(j);
                for &id in &self.regions[j].cycles {
                    stack.extend(cycles[id].map(|s| s.region));
                }
            }
            shells.push(shell);
        }
        Ok(ShellGraph {
            cycles,
            regions: self.regions,
            shells,
        })
    }
}

impl Envelope<'_> {
    /// All possible regular contacts must be accounted for, including
    /// those at a coordinate pole. The normal here has no vanishing
    /// angular scale factor.
    fn outside_bands(
        &self,
        fields: &[Field],
        bands: &[Vec<Span>],
        tested: &mut usize,
        limit: usize,
    ) -> Result<(), BoundaryIssue> {
        for (face, f) in fields.iter().enumerate() {
            let full = f.v();
            let mut lo = full[0];
            for [hi, next] in bands[face].iter().copied().chain([[full[1]; 2]]) {
                let mut todo = vec![([[0., turn().hi()], [lo, hi], self.span], 0)];
                while let Some((args, level)) = todo.pop() {
                    let issue = BoundaryIssue::Coverage { face, args };
                    if *tested >= limit {
                        return Err(issue);
                    }
                    *tested += 1;
                    let Trajectory::General(path) = self.path else {
                        return Err(issue);
                    };
                    let [u, v, t] = args;
                    let pose = Pose::from(path.motion_jet(iv(t).0.ok_or(issue)?).ok_or(issue)?);
                    let p = source(self, Face(face), args).ok_or(issue)?;
                    if !f.speed(p, &pose, u, v).0.has_zero() {
                        continue;
                    }
                    let k = level % 3;
                    let mid = iv(args[k]).mid();
                    if level >= 15 || !(args[k][0] < mid && mid < args[k][1]) {
                        return Err(issue);
                    }
                    let (mut a, mut b) = (args, args);
                    a[k][1] = mid;
                    b[k][0] = mid;
                    todo.push((b, level + 1));
                    todo.push((a, level + 1));
                }
                lo = next;
            }
        }
        Ok(())
    }

    /// Analytical boundary for complete implicit components with
    /// regular, fully exposed contact bands. One sorted list per face.
    /// The limit applies separately to each cap, wall, and the common
    /// exclusion search. A graph error retains the contributing audits.
    pub fn periodic_boundary(
        &self,
        bands: &[Vec<Span>],
        height: f64,
        limit: usize,
    ) -> Result<PeriodicBoundary, KernelError> {
        let fields: Vec<_> = self
            .tool
            .faces()
            .iter()
            .map(Field::read)
            .collect::<Option<_>>()
            .ok_or_else(|| KernelError::failed("need complete implicit components"))?;
        if bands.len() != fields.len()
            || bands.iter().zip(&fields).any(|(bs, f)| {
                let [l, h] = f.v();
                bs.is_empty()
                    || !bs.windows(2).all(|w| w[0][1] < w[1][0])
                    || !bs.iter().all(|&[a, b]| {
                        l.next_up().next_up() < a && a < b && b < h.next_down().next_down()
                    })
            })
        {
            return Err(KernelError::failed(
                "expected separated wall bands on each face",
            ));
        }
        let mut caps = Vec::new();
        let mut walls = Vec::new();
        for (i, bs) in bands.iter().enumerate() {
            for g in [Start(i), End(i)] {
                caps.push(self.cap_atlas(g, limit)?);
            }
            for &v in bs {
                walls.push(self.contact_wall(i, v, height, limit)?);
            }
        }
        let mut exclusion_tests = 0;
        let graph = (|| {
            let mut assembly = Assembly::default();
            for c in &caps {
                if !c.pending.is_empty() {
                    return Err(BoundaryIssue::Cap(c.cap));
                }
            }
            for (id, w) in walls.iter().enumerate() {
                let rims = w.rims().ok_or(BoundaryIssue::Wall(id))?;
                let edges = [0, 1].map(|k| (Key::Wall(id, rims[k].cap), k, rims[k].increasing));
                assembly.region(Face(w.face), Some(id), &edges);
            }
            self.outside_bands(&fields, bands, &mut exclusion_tests, limit)?;
            for (k, c) in caps.iter().enumerate() {
                assembly.cap(c, fields[k / 2].major > 0., &walls)?;
            }
            assembly.finish()
        })();
        Ok(PeriodicBoundary {
            caps,
            walls,
            exclusion_tests,
            graph,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn path(length: f64) -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|x| [x * length / 3., 0., 0.]),
            [0.; 3],
        )
        .unwrap()
    }
    fn ball(x: f64) -> Brep {
        build::sphere([x, 0., 0.], [1., 0., 0.], 1.).unwrap()
    }
    fn check(b: &PeriodicBoundary, counts: (usize, usize, usize)) {
        let g = b.graph.as_ref().unwrap();
        assert_eq!((g.shells.len(), g.regions.len(), g.cycles.len()), counts);
        let mut members = g.shells.concat();
        members.sort_unstable();
        assert_eq!(members, (0..g.regions.len()).collect::<Vec<_>>());
        for (i, [a, b]) in g.cycles.iter().enumerate() {
            assert_ne!(a.region, b.region);
            for u in [a, b] {
                assert!(g.regions[u.region].cycles.contains(&i));
            }
            assert!(g
                .shells
                .iter()
                .any(|s| s.contains(&a.region) && s.contains(&b.region)));
        }
        assert!(b.caps.iter().all(|c| c.pending.is_empty()));
        assert!(b.walls.iter().all(|w| w.rims().is_some()));
        assert!(b.exclusion_tests > 0);
    }

    #[test]
    fn exposed_intervals_and_poles_follow_the_reference_union() {
        let tool = ball(0.).joined(&ball(4.));
        let bands = vec![vec![[-0.15, 0.15]]; 2];
        for length in [1., 3., -3.] {
            let motion = path(length);
            let e = Envelope::new(&tool, &motion, [0., 1.], 3).unwrap();
            let b = e.periodic_boundary(&bands, 1e-5, 100000).unwrap();
            check(&b, if length == 1. { (2, 6, 4) } else { (1, 6, 5) });
            for c in &b.caps {
                let (i, last) = match c.cap {
                    Start(i) => (i, false),
                    End(i) => (i, true),
                    _ => unreachable!(),
                };
                let positive = last == (length > 0.);
                let inner = length.abs() > 2. && positive == (i == 0);
                let tie = if last { Start(1 - i) } else { End(1 - i) };
                assert_eq!(c.columns[0].u[0], 0.);
                assert!(c.columns.last().unwrap().u[1] >= turn().hi());
                assert!(c.columns.windows(2).all(|w| w[0].u[1] == w[1].u[0]));
                for col in &c.columns {
                    assert!(col.pieces.windows(2).all(|w| w[0].0[1] == w[1].0[0]));
                    assert_eq!(col.transitions().count(), 1 + usize::from(inner));
                    let mut wall = false;
                    let mut exchange = false;
                    for (g, [l, h], below) in col.transitions() {
                        if g == Face(i) {
                            assert!(l <= 0. && h >= 0.);
                            assert_ne!(below, positive);
                            wall = true;
                        } else {
                            assert_eq!(g, tie);
                            assert_eq!(below, positive);
                            let latitude = if positive { PI / 6. } else { -PI / 6. };
                            assert!(l <= latitude && latitude <= h);
                            exchange = true;
                        }
                    }
                    assert!(wall && exchange == inner);
                    // Exact poles, including the collapsed coordinate.
                    for top in [false, true] {
                        let piece = if top {
                            col.pieces.last()
                        } else {
                            col.pieces.first()
                        }
                        .unwrap();
                        let label = match piece.1 {
                            CapPart::Regular(x) => x,
                            CapPart::Graph { sides, .. } => sides[usize::from(top)],
                        };
                        assert_eq!(label == CapLabel::Exposed, top == positive && !inner);
                        if top == positive && inner {
                            assert!(matches!(label,CapLabel::Buried{face,..} if face==1-i));
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn ring_wraps_the_meridian_seam_and_missing_wall_is_reported() {
        let b = build::torus([0.; 3], [1., 0., 0.], 2., 1.).unwrap();
        let motion = path(3.);
        let e = Envelope::new(&b, &motion, [0., 1.], 3).unwrap();
        let out = e
            .periodic_boundary(&[vec![[-0.15, 0.15], [3., 3.28]]], 1e-5, 50000)
            .unwrap();
        check(&out, (1, 4, 4));
        assert!(out
            .graph
            .unwrap()
            .regions
            .iter()
            .all(|r| r.cycles.len() == 2));
        let miss = e
            .periodic_boundary(&[vec![[3., 3.28]]], 1e-5, 50000)
            .unwrap();
        assert!(matches!(
            miss.graph,
            Err(BoundaryIssue::Coverage { face: 0, .. })
        ));
    }

    #[test]
    fn motion_and_source_changes_preserve_wall_ownership() {
        let single = ball(0.);
        for spin in [false, true] {
            let controls = if spin {
                [0., 1., 2., 3.].map(|x| [x, 0., 0.])
            } else {
                [
                    [0., 0., 0.],
                    [1., 0.07, 0.],
                    [2., -0.06, 0.08],
                    [3., 0., 0.],
                ]
            };
            let motion = Trajectory::bezier_tumble(
                [0.; 3],
                controls,
                if spin { [0.15, 0.05, -0.04] } else { [0.; 3] },
            )
            .unwrap();
            let env = Envelope::new(&single, &motion, [0., 1.], 3).unwrap();
            let out = env
                .periodic_boundary(&[vec![[-0.15, 0.15]]], 1e-5, 500000)
                .unwrap();
            check(&out, (1, 3, 2));
        }
        let shifted = single.joined(&build::sphere([4., 0.1, 0.05], [1., 0., 0.], 0.95).unwrap());
        let motion = path(3.);
        let env = Envelope::new(&shifted, &motion, [0., 1.], 3).unwrap();
        check(
            &env.periodic_boundary(&vec![vec![[-0.15, 0.15]]; 2], 1e-5, 50000)
                .unwrap(),
            (1, 6, 5),
        );
    }

    #[test]
    fn incomplete_coverage_never_returns_a_shell() {
        let tool = ball(0.).joined(&ball(4.));
        let bands = vec![vec![[-0.15, 0.15]]; 2];
        for (l, n) in [(2., 10000), (3., 0), (4., 10000), (5., 10000)] {
            let motion = path(l);
            let e = Envelope::new(&tool, &motion, [0., 1.], 3).unwrap();
            let out = e.periodic_boundary(&bands, 1e-5, n).unwrap();
            assert!(out.graph.is_err());
            assert!(out.caps.iter().any(|c| !c.pending.is_empty()));
            assert!(out.caps.iter().all(|c| c.tested <= n));
            assert!(out.walls.iter().all(|w| w.tested <= n));
            assert!(e.cap_atlas(Face(0), 10).is_err());
        }
    }
}
