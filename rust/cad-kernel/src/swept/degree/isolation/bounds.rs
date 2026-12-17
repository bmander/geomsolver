//! Exterior-only selection by bounds on the signed crossing count.
//! See CoverageBounds.lean. A pending box receives either no weight
//! or one possible jump. Never take positive credit for its existence.
use super::*;

struct Band {
    depth: Span,
    step: [isize; 2],
    // Present only for a proved, active visit with a known sign.
    root: Option<RootBox>,
}

fn sign(enter: bool) -> isize {
    if enter {
        1
    } else {
        -1
    }
}

impl Equations<'_, '_, '_> {
    // Evaluate depth minus a constant combination of the equations
    // about the box centre. At any root it equals the original depth.
    // The midpoint inverse only proposes coefficients. No branch or
    // nonsingular Jacobian is needed for this range enclosure.
    fn depth_range(&self, x: Box3) -> Option<Span> {
        let (mid, delta) = isolate::about(&x);
        if !(0..3).all(|k| x[k][0] <= mid[k] && mid[k] <= x[k][1]) {
            return None;
        }
        let center = mid.map(|v| [v; 2]);
        let p = source(self.index.env, self.cell.generator, center)?;
        let m = Pose::from(self.index.path.motion_jet(iv(center[2]).0?)?);
        let h = dot3(self.line.dir, m.point(p.at));
        let (f, _) = self.read(center)?;
        let (_, [a, b, c]) = self.read(x)?;
        let rows = [a, b, self.cell.constraint(c)];
        let gradient = self.depth_gradient(x)?;
        let plain = h + dot3(gradient, delta);
        let [u, v, w] = rows.map(|row| c3(row.map(Iv::mid)));
        let det = dot3(u, cross3(v, w));
        if det.has_zero() {
            return plain.bounds();
        }
        let weights = [cross3(v, w), cross3(w, u), cross3(u, v)]
            .map(|minor| Iv::point((dot3(gradient, minor) / det).mid()));
        let mut rest = gradient;
        for (row, weight) in rows.into_iter().zip(weights) {
            rest = sub3(rest, scale3(row, weight));
        }
        let reduced = h - dot3(weights, f) + dot3(rest, delta);
        plain.meet(reduced).bounds().or_else(|| plain.bounds())
    }

    // Contract possible roots without requiring a complete branch.
    // Only an exclusion or a disjoint image proves the box empty.
    fn contract<const N: usize>(&self, mut x: Box3) -> Option<Box3> {
        let axes = self.cell.axes();
        let bx = std::array::from_fn(|i| x[axes[i]]);
        let image = match isolate::krawczyk::<N>(self, &bx) {
            Ok(Some(image)) => image,
            Ok(None) => return None,
            Err(()) => return Some(x),
        };
        for (k, v) in axes.into_iter().zip(image) {
            x[k][0] = x[k][0].max(v.lo());
            x[k][1] = x[k][1].min(v.hi());
            if x[k][0] > x[k][1] {
                return None;
            }
        }
        Some(x)
    }

    // Split only the parts without a one-root bound. The resulting
    // closed boxes can share a root. Each is optional so every actual
    // crossing can be assigned to one of its covering boxes.
    fn possible_bands(&self, bands: &mut Vec<Band>, remaining: &mut usize) -> Option<()> {
        let mut todo = vec![(self.cell.args, 0)];
        while let Some((raw, level)) = todo.pop() {
            *remaining = remaining.checked_sub(1)?;
            let Some(mut x) = (if self.cell.on_sheet || matches!(self.cell.generator, Face(_)) {
                self.contract::<3>(raw)
            } else {
                self.contract::<2>(raw)
            }) else {
                continue;
            };
            if self.add_band(x, None, bands).is_some() {
                continue;
            }
            if level >= 6 {
                return None;
            }
            let (axis, mid, _) = (0..3)
                .filter_map(|k| {
                    let [a, b] = x[k];
                    let [l, h] = self.cell.args[k];
                    let mid = iv(x[k]).mid();
                    (a < mid && mid < b).then(|| (k, mid, (b - a) / (h - l)))
                })
                .max_by(|a, b| a.2.total_cmp(&b.2))?;
            let mut upper = x;
            x[axis][1] = mid;
            upper[axis][0] = mid;
            todo.push((upper, level + 1));
            todo.push((x, level + 1));
        }
        Some(())
    }

    fn add_band(
        &self,
        mut x: Box3,
        mut root: Option<RootBox>,
        bands: &mut Vec<Band>,
    ) -> Option<()> {
        if let Some(r) = &mut root {
            self.restrict(r);
            x = r.within;
        }
        let crossing = self.crossing(x);
        if matches!(crossing, Ok(None)) {
            return Some(());
        }
        let g = self.cell.generator;
        let mut orientation = None;
        if root.is_none() || (crossing.is_err() && matches!(g, Face(_))) {
            let (values, [a, b, c]) = self.read(x)?;
            if values.into_iter().any(|z| !z.has_zero()) {
                return root.is_none().then_some(());
            }
            // A scalar mean-value row for each equation gives a matrix
            // in this interval family. Include the fixed coordinate for
            // a two-parameter generator. No existence claim follows.
            let rows = [a, b, self.cell.constraint(c)];
            let pivot = self.line.dir[self.line.k];
            let det =
                positive(dot3(a, cross3(b, rows[2])) * pivot).or_else(|| face_sign(rows, pivot));
            if root.is_none() && det.is_none() {
                return None;
            }
            if matches!(g, Face(_)) {
                orientation = det;
            }
        }
        let (depth, step) = match crossing {
            Ok(Some((enter, depth))) => {
                let w = sign(enter);
                (
                    depth,
                    if root.is_some() {
                        [w, w]
                    } else {
                        [w.min(0), w.max(0)]
                    },
                )
            }
            Ok(None) => unreachable!(),
            Err(_) => {
                let src = source(self.index.env, g, x)?;
                let m = Pose::from(self.index.path.motion_jet(iv(x[2]).0?)?);
                let depth = dot3(self.line.dir, m.point(src.at)).bounds()?;
                root = None;
                (
                    depth,
                    match orientation {
                        Some(true) => [0, 1],
                        Some(false) => [-1, 0],
                        None => [-1, 1],
                    },
                )
            }
        };
        let depth = self
            .depth_range(x)
            .and_then(|s| iv(depth).meet(iv(s)).bounds())
            .unwrap_or(depth);
        bands.push(Band { depth, step, root });
        Some(())
    }
}

// At each distinct low endpoint split the bands into past, active
// and future. Between starts a band can only finish, tightening both
// lower bounds. A touching endpoint remains active. Only a single
// isolated mandatory jump may be reported as an exposed crossing.
fn scan(mut bands: Vec<Band>) -> Option<Vec<RegionVisit>> {
    bands.sort_unstable_by(|a, b| a.depth[0].total_cmp(&b.depth[0]));
    let mut ends: Vec<_> = bands.iter().collect();
    ends.sort_unstable_by(|a, b| a.depth[1].total_cmp(&b.depth[1]));
    let mut past = [0isize; 2];
    let mut future = [0isize; 2];
    let mut live = [0isize; 2];
    for b in &bands {
        future[0] += b.step[0];
        future[1] += b.step[1];
    }
    if future[0] > 0 || future[1] < 0 {
        return None;
    }
    let mut out = Vec::new();
    let (mut i, mut j) = (0, 0);
    while i < bands.len() {
        let b = &bands[i];
        let start = b.depth[0];
        while j < i && ends[j].depth[1] < start {
            let [l, h] = ends[j].step;
            past[0] += l;
            past[1] += h;
            live[0] -= l.min(0);
            live[1] -= h.max(0);
            j += 1;
        }
        while i < bands.len() && bands[i].depth[0] == start {
            let [l, h] = bands[i].step;
            future[0] -= l;
            future[1] -= h;
            live[0] += l.min(0);
            live[1] += h.max(0);
            i += 1;
        }
        let low = (past[0] + live[0]).max(-future[1] - live[1]);
        let high = (past[1] + live[1]).min(-future[0] - live[0]);
        if low > high || high < 0 {
            return None;
        }
        if low > 0 {
            continue;
        }
        if i - j != 1 || (i < bands.len() && bands[i].depth[0] <= b.depth[1]) {
            return None;
        }
        let root = b.root?;
        let step = b.step[0];
        let before = past[0].max(-future[1] - step);
        if before != past[1].min(-future[0] - step) {
            return None;
        }
        let visit = RegionVisit {
            root,
            depth: b.depth,
            before: before.try_into().ok()?,
            after: (before + step).try_into().ok()?,
        };
        if visit.exposed() {
            out.push(visit);
        }
    }
    Some(out)
}

impl RegionCover<'_, '_, '_> {
    /// Certify all exposed crossings on a closed subregion of one
    /// leaf, under the same degree assumptions as regular selection.
    /// A successful empty stack means no material boundaries on these
    /// lines. Hidden visits and their order may still be unresolved.
    /// Returns None if the bounds or a unique owning leaf are missing.
    pub fn bound_exterior(&self, lo: V, hi: V) -> Option<Vec<RegionVisit>> {
        if !self.index.deferred.is_empty() {
            return None;
        }
        let line = Query::region(lo, hi, self.dir, &[]).ok()?.projection;
        let mut leaf = 0;
        let report = self.read(lo, |i, _| leaf = i)?;
        if (0..3).any(|k| hi[k] > self.nodes[leaf].hi[k]) || report.unresolved.len() > 256 {
            return None;
        }
        let poses = Default::default();
        let equations = |cell| Equations {
            index: self.index,
            line: &line,
            cell,
            shared: true,
            poses: &poses,
        };
        let mut bands = Vec::new();
        let mut remaining = 512;
        for cell in report.unresolved {
            equations(cell).possible_bands(&mut bands, &mut remaining)?;
        }
        for r in report.roots {
            equations(r.unique).add_band(r.within, Some(r), &mut bands)?;
        }
        scan(bands)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn band(i: usize, step: [isize; 2], depth: Span) -> Band {
        let unique = SearchBox {
            generator: Edge(i),
            on_sheet: false,
            args: [[0.; 2]; 3],
        };
        let root = (step[0] == step[1]).then_some(RootBox {
            unique,
            within: unique.args,
            hit: None,
        });
        Band { depth, step, root }
    }

    #[test]
    fn touching_possible_hole_and_unbalanced_counts_are_not_buried() {
        let check = |x| {
            scan(vec![
                band(0, [1, 1], [0., 0.]),
                band(1, [0, 1], [1., x]),
                band(2, [-1, 0], [2., 3.]),
                band(3, [-1, -1], [4., 4.]),
            ])
        };
        assert_eq!(check(1.9).unwrap().len(), 2);
        assert!(check(2.).is_none());
        assert!(check(2.1).is_none());
        assert!(scan(vec![band(1, [1, 1], [0., 1.])]).is_none());
        assert!(scan(vec![band(0, [-1, -1], [0., 0.]), band(1, [1, 1], [1., 1.])]).is_none());
    }

    // Compare every accepted answer with every admissible completion
    // of six uncertain, depth-ordered supports. Includes changing signs,
    // optional pairs, hidden excursions and up to three components.
    #[test]
    fn every_balanced_completion_has_the_certified_exterior() {
        let choices = [[1, 1], [-1, -1], [0, 1], [-1, 0], [-1, 1]];
        let mut checked = 0;
        for mut code in 0..5usize.pow(6) {
            let steps: [_; 6] = std::array::from_fn(|_| {
                let pair = choices[code % 5];
                code /= 5;
                pair
            });
            let Some(out) = scan(
                steps
                    .into_iter()
                    .enumerate()
                    .map(|(i, w)| band(i, w, [i as f64; 2]))
                    .collect(),
            ) else {
                continue;
            };
            let expected: Vec<_> = out
                .iter()
                .map(|v| (v.root.unique.generator, v.before, v.after))
                .collect();
            'completion: for mut digits in 0..3usize.pow(6) {
                let mut answer = Vec::new();
                let mut n = 0isize;
                for (i, [a, b]) in steps.into_iter().enumerate() {
                    let w = (digits % 3) as isize - 1;
                    digits /= 3;
                    if w < a || w > b || n + w < 0 {
                        continue 'completion;
                    }
                    if (n == 0) != (n + w == 0) {
                        answer.push((Edge(i), n as usize, (n + w) as usize));
                    }
                    n += w;
                }
                if n == 0 {
                    checked += 1;
                    assert_eq!(answer, expected, "{steps:?}");
                }
            }
        }
        assert!(checked > 10);
    }

    #[test]
    fn bounded_depth_contains_both_walls_for_the_whole_family() {
        let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|v| [v, 0., 0.]), [0.; 3])
                .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        for sense in [1., -2.] {
            let lo = [1.31, 0., 0.47];
            let hi = [1.311, 0., 0.471];
            let dir = [0., sense, 0.];
            let mut cover = index.isolate_adaptive(lo, hi, dir, 0, 50000).unwrap();
            cover.recover_support(2000);
            let out = cover.bound_exterior(lo, hi).unwrap();
            assert_eq!(out.len(), 2);
            for (i, v) in out.iter().enumerate() {
                assert_eq!(v.root.unique.generator, Face(0));
                for z in [lo[2], hi[2]] {
                    let depth = sense.abs() * (1. - z * z).sqrt() * if i == 0 { -1. } else { 1. };
                    assert!((v.depth[0]..=v.depth[1]).contains(&depth));
                }
            }
        }
    }

    #[test]
    fn overlapping_bands_above_a_positive_lower_bound_do_not_create_a_wall() {
        let out = scan(vec![
            band(0, [1, 1], [0., 0.]),
            band(1, [1, 1], [1., 1.]),
            band(2, [-1, 1], [2., 4.]),
            band(3, [-1, 1], [4., 5.]),
            band(4, [-1, -1], [6., 6.]),
            band(5, [-1, -1], [7., 7.]),
        ]);
        // With two wholly unknown signs, this particular independent
        // bound must defer on the touching depth.
        assert!(out.is_none());
        let out = scan(vec![
            band(0, [1, 1], [0., 0.]),
            band(1, [1, 1], [1., 1.]),
            band(2, [0, 1], [2., 4.]),
            band(3, [-1, 1], [3., 5.]),
            band(4, [-1, -1], [6., 6.]),
            band(5, [-1, -1], [7., 7.]),
        ])
        .unwrap();
        assert_eq!(out.len(), 2);
        assert_eq!(out[0].root.unique.generator, Edge(0));
        assert_eq!(out[1].root.unique.generator, Edge(5));
    }

    #[test]
    fn uncertified_cap_existence_can_hide_overlap_but_never_a_gap() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        for length in [1., 3.] {
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [0., 1., 2., 3.].map(|v| [length * v / 3., 0., 0.]),
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            let lo = [0., 0.31, 0.17];
            let hi = [0., 0.3101, 0.1701];
            let mut cover = index
                .isolate_adaptive(lo, hi, [1., 0., 0.], 0, 50000)
                .unwrap();
            cover.recover_support(2000);
            let stack = cover.select_regions(0, 0).pop().unwrap().visits.unwrap();
            assert_eq!(stack.len(), 4);
            assert_eq!(
                cover.bound_exterior(lo, hi).unwrap().len(),
                if length == 1. { 4 } else { 2 }
            );
            let node = &mut cover.nodes[0];
            for r in stack[1..3].iter().map(|v| v.root) {
                let i = node
                    .roots
                    .iter()
                    .position(|s| {
                        s.unique.generator == r.unique.generator && s.unique.args == r.unique.args
                    })
                    .unwrap();
                node.roots.remove(i);
                node.unresolved.push(SearchBox {
                    args: r.within,
                    ..r.unique
                });
            }
            assert!(cover.select_regions(0, 0)[0].visits.is_err());
            let result = cover.bound_exterior(lo, hi);
            let report = cover.cross_exposed([-1., 0., 0.], 0, 50000).unwrap();
            assert_eq!(report.regions.len(), 1);
            let checks = &report.regions[0].checks;
            if length == 1. {
                assert!(result.is_none());
                assert!(matches!(checks, Err(SelectionIssue::Support(_))));
                assert_eq!(report.tested, 0);
            } else {
                let checks = checks.as_ref().unwrap();
                assert_eq!(checks.len(), 2);
                assert!(checks
                    .iter()
                    .all(|check| check.target.as_ref().unwrap().reversed));
                let out = result.unwrap();
                assert_eq!(out.len(), 2);
                for (v, w) in out.iter().zip([stack[0], stack[3]]) {
                    assert_eq!(v.root.unique.generator, w.root.unique.generator);
                    assert_eq!((v.before, v.after), (w.before, w.after));
                }
            }
            assert_eq!(cover.at(lo).unwrap().unresolved.len(), 2);
            assert!(cover.bound_exterior(lo, [0., 0.32, 0.18]).is_none());
        }
    }
}
