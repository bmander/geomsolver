//! Close a regular cap boundary by its source parameter, even when
//! neighboring pieces use different viewing rays. See CapCycle.lean.
use super::*;
use std::f64::consts::FRAC_PI_2;

#[derive(Debug)]
pub enum CapCycleIssue {
    Budget,
    /// The strip has no proved single regular speed zero.
    Graph,
    /// No certified transition in the projected search.
    Projection,
    /// The transition does not enclose the whole source arc.
    Identity,
    /// The material counts or the active side change on the cycle.
    Sectors,
}

/// A shared edge between a time cap and a contact sheet. The source
/// zero is unique in the requested v band at every u on this piece.
#[derive(Debug)]
pub struct CapArc {
    /// Canonical source coordinates. The last u interval is padded
    /// outwards to enclose the exact period at the closure.
    pub u: Span,
    pub v: Span,
    pub point: Box3,
    pub direction: V,
    pub pivot: usize,
    /// Lower u bound of the shifted search chart.
    pub cut: f64,
    /// Subtract this many full turns to get the search coordinates.
    pub turns: usize,
    pub transition: Box<CapTransition>,
    /// Counts in order from the material side to the exterior side
    /// of the oriented source sheet, even if both sides are buried.
    pub counts: [usize; 2],
    /// The cap lies on the smaller-v side in source coordinates.
    pub cap_below: bool,
}

#[derive(Debug)]
pub struct CapCycle {
    pub generator: Generator,
    pub band: Span,
    pub tested: usize,
    /// Patches in increasing canonical u. Consecutive indices share
    /// the endpoint by the unique source zero, including last to first.
    pub arcs: Vec<CapArc>,
    pub pending: Vec<(Span, CapCycleIssue)>,
}

/// Vertex i joins arc i-1 to arc i. Vertex zero uses u = 0 on both
/// sides after reducing the exact final turn, even if the projections
/// and locations of their artificial cuts differ.
#[derive(Debug)]
pub struct CapVertex {
    pub u: f64,
    pub v: Span,
    pub point: Box3,
}

impl CapCycle {
    // Endpoint identity comes from uniqueness on the same source
    // fiber. Disjoint enclosures invalidate the certificate.
    fn vertex(&self, i: usize) -> Option<CapVertex> {
        let arc = self.arcs.get(i)?;
        let prev = if i == 0 {
            self.arcs.last()?
        } else {
            &self.arcs[i - 1]
        };
        let shared = if i == 0 {
            arc.u[0] == 0. && prev.u[1] >= turn().hi() && prev.u[0] < turn().lo()
        } else {
            prev.u[1] == arc.u[0]
        };
        if !shared
            || arc.u[0] >= arc.u[1]
            || arc.counts != prev.counts
            || arc.cap_below != prev.cap_below
            || arc.transition.cap.unique.generator != self.generator
        {
            return None;
        }
        let meet = |a: Span, b: Span| {
            let (lo, hi) = (a[0].max(b[0]), a[1].min(b[1]));
            (lo <= hi).then_some([lo, hi])
        };
        let [x, y, z] = [0, 1, 2].map(|k| meet(arc.point[k], prev.point[k]));
        Some(CapVertex {
            u: arc.u[0],
            v: meet(arc.v, prev.v)?,
            point: [x?, y?, z?],
        })
    }

    /// The certificate applies only to the specified source band.
    pub fn closed(&self) -> bool {
        self.pending.is_empty()
            && !self.arcs.is_empty()
            && (0..self.arcs.len()).all(|i| self.vertex(i).is_some())
    }

    /// Only a complete cycle supplies vertices for sewing.
    pub fn vertices(&self) -> Option<Vec<CapVertex>> {
        if !self.pending.is_empty() || self.arcs.is_empty() {
            return None;
        }
        (0..self.arcs.len()).map(|i| self.vertex(i)).collect()
    }
}

struct Strip {
    cap: Generator,
    u: Span,
    v: Span,
    point: I3,
    normal: I3,
    velocity: I3,
    cap_below: bool,
}

impl SectionIndex<'_, '_> {
    fn strip(&self, cap: Generator, u: Span, band: Span) -> Option<Strip> {
        let (i, end) = match cap {
            Start(i) => (i, false),
            End(i) => (i, true),
            _ => return None,
        };
        let t = [self.env.span[usize::from(end)]; 2];
        let (v, gradient) = self.contact_band(i, u, band, t)?;
        let rev = self.env.tool.faces()[i].reversed;
        let cap_below = positive(gradient[1])? ^ rev ^ end;
        let p = source(self.env, cap, [u, v, t])?;
        let pose = Pose::from(self.path.motion_jet(iv(t).0?)?);
        let n = matrix(pose.r, cross3(p.d[0], p.d[1]));
        Some(Strip {
            cap,
            u,
            v,
            point: pose.point(p.at),
            normal: if rev { n.map(|x| -x) } else { n },
            velocity: pose.velocity(p.at),
            cap_below,
        })
    }

    // Solve for v on every fiber of a closed (u,time) rectangle.
    pub(super) fn contact_band(
        &self,
        i: usize,
        u: Span,
        band: Span,
        t: Span,
    ) -> Option<(Span, I3)> {
        let cell = SearchBox {
            generator: Face(i),
            on_sheet: false,
            args: [u, band, t],
        };
        let projection = Query::new(zero(), [1., 0., 0.], None, &[]).projection;
        let poses = Default::default();
        let sys = Equations {
            index: self,
            line: &projection,
            cell,
            shared: true,
            poses: &poses,
        };
        let (g, j) = sys.read(cell.args)?;
        if !g[2].has_zero() {
            return None;
        }
        let rate = j[2][1];
        positive(rate)?;
        // The derivative covers the whole input band. The Newton
        // image strictly inside implies existence and uniqueness for
        // every u, including both boundary fibers.
        let mut v = iv(band);
        for it in 0..5 {
            let m = v.mid();
            let h = sys.read([u, [m; 2], t])?.0[2];
            let next = Iv::point(m) - h / rate;
            if it == 0 && !(v.lo() < next.lo() && next.hi() < v.hi()) {
                return None;
            }
            if v.lo() > next.hi() || v.hi() < next.lo() {
                return None;
            }
            v = v.meet(next);
        }
        let v = v.bounds()?;
        Some((v, j[2]))
    }
}

impl Strip {
    // Direction choices only propose views. The ray must be transverse
    // everywhere and the entire projected arc must be selected.
    fn direction(&self, skew: f64) -> Option<V> {
        let n = normalised(self.normal.map(Iv::mid))?;
        let v = normalised(self.velocity.map(Iv::mid))?;
        let side = normalised(cross(n, v))?;
        // Look toward the endpoint from the outside of the time
        // interval, reducing encounters with interior sheets.
        let tilt = if matches!(self.cap, Start(_)) {
            0.17
        } else {
            -0.17
        };
        Some(add(n, add(scale(v, tilt), scale(side, skew))))
    }

    fn project(
        &self,
        index: &SectionIndex,
        dir: V,
        turns: usize,
        cut: f64,
        used: &mut usize,
        limit: usize,
    ) -> Result<CapArc, CapCycleIssue> {
        use CapCycleIssue::*;
        let line = Query::new(zero(), dir, None, &[]).projection;
        let k = line.k;
        let outward = positive(dot3(self.normal, line.dir)).ok_or(Projection)?;
        let plane = Iv::point(self.point[k].mid());
        let offset = (self.point[k] - plane) / line.dir[k];
        let mut o = sub3(self.point, scale3(line.dir, offset));
        o[k] = plane;
        let width = o.iter().map(|w| w.hi() - w.lo()).fold(0.0_f64, f64::max);
        if !(width > 0. && width.is_finite()) {
            return Err(Projection);
        }
        for (j, w) in o.iter_mut().enumerate() {
            if j != k {
                *w = *w + Iv::new(-0.19 * width, 0.19 * width);
            }
        }
        let remaining = limit.saturating_sub(*used);
        if remaining == 0 {
            return Err(Budget);
        }
        let mut cover = index
            .isolate_adaptive(o.map(Iv::lo), o.map(Iv::hi), dir, 0, remaining.min(12000))
            .map_err(|_| Projection)?;
        *used += cover.tested();
        *used += cover.recover_support(limit.saturating_sub(*used).min(3000));
        let mut regions = cover.arrange_regions(0, 0);
        let Ok(RegionOrder::Transition(c)) = regions.pop().ok_or(Projection)?.order else {
            return Err(Projection);
        };
        let u = if turns == 0 {
            iv(self.u)
        } else {
            iv(self.u) - turn()
        };
        if c.cap.unique.generator != self.cap
            || ![u, iv(self.v)]
                .iter()
                .zip(c.cap.unique.args)
                .all(|(p, [l, h])| l <= p.lo() && p.hi() <= h)
        {
            return Err(Identity);
        }
        let counts = if outward {
            [c.before, c.after]
        } else {
            [c.after, c.before]
        };
        if counts[0].checked_sub(1) != Some(counts[1]) {
            return Err(Sectors);
        }
        let [x, y, z] = self.point;
        Ok(CapArc {
            u: self.u,
            v: self.v,
            point: [
                x.bounds().ok_or(Projection)?,
                y.bounds().ok_or(Projection)?,
                z.bounds().ok_or(Projection)?,
            ],
            direction: dir,
            pivot: k,
            turns,
            cut,
            transition: c,
            counts,
            cap_below: self.cap_below,
        })
    }
}

impl Envelope<'_> {
    /// Cover one closed component of normal speed zero at a time cap.
    /// Requires a complete angular rectangle and a single regular
    /// meridional root in the given v band for each angular fiber.
    /// The work limit counts strip attempts and support search tests.
    pub fn cap_cycle(
        &self,
        cap: Generator,
        band: Span,
        bins: usize,
        limit: usize,
    ) -> Result<CapCycle, KernelError> {
        use CapCycleIssue::*;
        let i = match cap {
            Start(i) | End(i) => i,
            _ => return Err(KernelError::failed("expected a time cap")),
        };
        let Some(source) = self.tool.faces().get(i).and_then(|f| Band::read(f, 0.)) else {
            return Err(KernelError::failed(
                "need a complete periodic source rectangle",
            ));
        };
        if !(source.v[0] < band[0] && band[0] < band[1] && band[1] < source.v[1]) {
            return Err(KernelError::failed("expected an interior source band"));
        }
        let charts = [
            self.index_with_cut(bins, Some(0.))?,
            self.index_with_cut(bins, Some(-FRAC_PI_2))?,
        ];
        let mut result = CapCycle {
            generator: cap,
            band,
            tested: 0,
            arcs: Vec::new(),
            pending: Vec::new(),
        };
        let mut todo = vec![(source.u(), 0)];
        while let Some((u, depth)) = todo.pop() {
            if result.tested >= limit {
                result.pending.push((u, Budget));
                continue;
            }
            result.tested += 1;
            // Do not spend a full support search before an angular
            // interval is narrow enough to propose a useful view.
            if depth < 5 {
                let m = iv(u).mid();
                todo.push(([m, u[1]], depth + 1));
                todo.push(([u[0], m], depth + 1));
                continue;
            }
            let mut attempt = Err(Graph);
            if let Some(strip) = charts[0].strip(cap, u, band) {
                attempt = Err(Projection);
                // Try the chart that puts the arc farther from the cut
                // first. In a second chart the opposite visit can clear
                // a cut even when the seam itself is well inside both.
                let mut views = Vec::new();
                for chart in &charts {
                    let b = chart.bands[i].unwrap();
                    let turns = usize::from(iv(u).mid() > b.u()[1]);
                    let lifted = if turns == 0 { iv(u) } else { iv(u) - turn() };
                    if b.interior([lifted, iv(strip.v)]) {
                        let margin = (lifted.lo() - b.start).min(b.u()[1] - lifted.hi());
                        views.push((margin, chart, turns, b.start));
                    }
                }
                views.sort_by(|a, b| b.0.total_cmp(&a.0));
                'rays: for skew in [0.33, -0.33] {
                    let Some(d) = strip.direction(skew) else {
                        continue;
                    };
                    for &(_, index, turns, cut) in &views {
                        attempt = strip.project(index, d, turns, cut, &mut result.tested, limit);
                        if matches!(attempt, Ok(_) | Err(Budget) | Err(Sectors)) {
                            break 'rays;
                        }
                    }
                }
            }
            match attempt {
                Ok(arc) => {
                    if result
                        .arcs
                        .first()
                        .is_some_and(|a| a.counts != arc.counts || a.cap_below != arc.cap_below)
                    {
                        result.pending.push((u, Sectors));
                    } else {
                        result.arcs.push(arc);
                    }
                }
                Err(reason)
                    if depth >= 14 || result.tested >= limit || matches!(reason, Sectors) =>
                {
                    result.pending.push((
                        u,
                        if result.tested >= limit {
                            Budget
                        } else {
                            reason
                        },
                    ));
                }
                Err(_) => {
                    let m = iv(u).mid();
                    todo.push(([m, u[1]], depth + 1));
                    todo.push(([u[0], m], depth + 1));
                }
            }
        }
        if result.pending.is_empty() {
            for i in 0..result.arcs.len() {
                if result.vertex(i).is_none() {
                    result.pending.push(([result.arcs[i].u[0]; 2], Identity));
                }
            }
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn path(tilt: f64) -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|x| [x, x * tilt, -0.5 * x * tilt]),
            [0.; 3],
        )
        .unwrap()
    }

    fn check(c: &CapCycle, x: f64, tilt: f64) {
        eprintln!(
            "rim {:?} tilt {tilt} pieces {} work {} pending {} {:?}",
            c.generator,
            c.arcs.len(),
            c.tested,
            c.pending.len(),
            c.pending.first()
        );
        let vertices = c.vertices().expect("the cap rim must close");
        assert!(c.closed());
        assert!(c.arcs.iter().any(|a| a.turns == 1));
        assert!(c.arcs.windows(2).any(|w| w[0].cut != w[1].cut));
        assert!(c.arcs.windows(2).any(|w| w[0].pivot != w[1].pivot));
        // Independent reference. For a sphere the contact normal
        // is perpendicular to the translation vector. The source
        // meridian angle varies with u when the velocity tilts.
        for (arc, vertex) in c.arcs.iter().zip(vertices) {
            assert_eq!(arc.counts, [1, 0]);
            assert_eq!(arc.cap_below, matches!(c.generator, Start(_)));
            assert_eq!(arc.u[0], vertex.u);
            let check_point = |u: f64, v: Span, point: Box3| {
                let (s, b) = u.sin_cos();
                let angle = (-tilt * (b - 0.5 * s)).atan();
                let has = |[l, h]: Span, a: f64| l - 1e-12 <= a && a <= h + 1e-12;
                assert!(has(v, angle));
                let p = [x + angle.sin(), b * angle.cos(), s * angle.cos()];
                assert!((0..3).all(|k| has(point[k], p[k])));
            };
            check_point(vertex.u, vertex.v, vertex.point);
            check_point(iv(arc.u).mid(), arc.v, arc.point);
        }
    }

    #[test]
    fn all_four_cap_rims_close_across_cuts_and_projections() {
        let ball = |x| build::sphere([x, 0., 0.], [1., 0., 0.], 1.).unwrap();
        let b = ball(0.).joined(&ball(4.));
        let motion = path(0.);
        let env = Envelope::new(&b, &motion, [0., 1.], 3).unwrap();
        for i in 0..2 {
            let assembly = env
                .wall_with_caps(i, [-0.15, 0.15], 1e-5, 250000, 9, 3500000)
                .unwrap();
            let w = assembly.wall;
            let rims = w.rims().unwrap();
            for (k, mut c) in assembly.caps.into_iter().enumerate() {
                let x = (4 * i + 3 * k) as f64;
                check(&c, x, 0.);
                let links = assembly.links[k].as_ref().unwrap();
                eprintln!(
                    "wall {i} tiles {} work {} rim {k} links {}",
                    w.tiles.len(),
                    w.tested,
                    links.len()
                );
                assert!(links.windows(2).all(|p| p[0].u[1] == p[1].u[0]));
                assert_eq!(links[0].u[0], 0.);
                assert!(links.last().unwrap().u[1] >= turn().hi());
                for link in links {
                    assert_eq!(link.wall_increasing, k == 0);
                    assert!(iv(link.v).has_zero());
                    let (s, b) = iv(link.u).mid().sin_cos();
                    for ([l, h], p) in link.point.into_iter().zip([x, b, s]) {
                        assert!(l <= p && p <= h);
                    }
                }
                c.arcs[0].counts = [2, 1];
                assert!(!c.closed());
                c.arcs[0].counts = [1, 0];
                for a in &mut c.arcs {
                    a.cap_below = !a.cap_below;
                }
                assert!(matches!(
                    wall::join(&w, &rims[k], &c, false),
                    Err(WallJoinIssue::Incidence)
                ));
                c.arcs.remove(1);
                assert!(c.vertices().is_none());
            }
        }
    }

    #[test]
    fn central_exchange_on_the_same_periodic_source_as_the_rims() {
        let ball = |x| build::sphere([x, 0., 0.], [1., 0., 0.], 1.).unwrap();
        let b = ball(0.).joined(&ball(4.));
        let motion = path(0.);
        let env = Envelope::new(&b, &motion, [0., 1.], 3).unwrap();
        let split = PeriodicSplit {
            axis: 2,
            at: -0.003,
            cuts: [FRAC_PI_2, -FRAC_PI_2],
            bins: 7,
            support_depth: 11,
            support_limit: 3_500_000,
            order_depth: 8,
            order_splits: 400_000,
        };
        let run =
            |s| env.arrange_periodic([0., -0.923, -0.923], [0., 0.917, 0.917], [1., 0., 0.], s);
        assert!(run(PeriodicSplit { axis: 0, ..split }).is_err());
        assert!(run(PeriodicSplit {
            cuts: [0., f64::NAN],
            ..split
        })
        .is_err());
        let (empty, work) = run(PeriodicSplit {
            support_limit: 0,
            ..split
        })
        .unwrap();
        assert_eq!(work, [0; 2]);
        assert!(empty.len() >= 2 && empty.iter().all(|r| r.order.is_err()));
        let (cells, work) = run(split).unwrap();
        let mut pending = 0;
        let mut first = None;
        let mut arcs = 0;
        let mut wrapped = 0;
        for (i, r) in cells.iter().enumerate() {
            let rsq = Iv::new(r.lo[1], r.hi[1]).square() + Iv::new(r.lo[2], r.hi[2]).square();
            let touches = rsq.lo() <= 0.75 && rsq.hi() >= 0.75;
            let Ok(RegionOrder::Exchange(x)) = &r.order else {
                assert!(!touches, "missing arc {r:?}");
                pending += usize::from(r.order.is_err());
                continue;
            };
            assert!(touches && x.exposed());
            first.get_or_insert(i);
            arcs += 1;
            for (t, f) in x.ends.into_iter().zip(x.free_ends.unwrap()) {
                assert!((iv(t).square() + iv(f).square() - Iv::point(0.75)).has_zero());
            }
            let pair = |s: &DepthExchange| [s.lower[s.first], s.lower[s.first + 1]];
            for visit in pair(x) {
                // At the tie x=3.5 the two exposed caps are at
                // signed latitudes ±π/6 on the same source charts.
                let v = match visit.root.unique.generator {
                    End(0) => std::f64::consts::FRAC_PI_6,
                    Start(1) => -std::f64::consts::FRAC_PI_6,
                    _ => panic!("wrong cap"),
                };
                let [l, h] = visit.root.within[1];
                assert!(l <= v && v <= h);
            }
            for link in x.neighbors {
                let to = link.unwrap();
                let Ok(RegionOrder::Exchange(y)) = &cells[to.region].order else {
                    panic!()
                };
                if i >= to.region {
                    continue;
                }
                let p = pair(x)[0];
                let q = pair(y)[usize::from(to.swapped)];
                assert_eq!(p.root.unique.generator, q.root.unique.generator);
                if (iv(p.root.within[0]).mid() - iv(q.root.within[0]).mid()).abs()
                    > std::f64::consts::PI
                {
                    wrapped += 1;
                }
            }
        }
        let cycle = ArrangedRegion::exchange_cycle(&cells, first.unwrap()).unwrap();
        eprintln!(
            "periodic exchange {} work {work:?} pending {pending} arcs {arcs} wrapped {wrapped}",
            cells.len()
        );
        assert_eq!(cycle.len(), arcs);
        assert_eq!(wrapped, 1);
    }

    #[test]
    fn tilted_velocity_changes_meridian_and_preserves_closure() {
        let b = build::sphere([0.; 3], [1., 0., 0.], 1.).unwrap();
        let motion = path(0.087);
        let env = Envelope::new(&b, &motion, [0., 1.], 3).unwrap();
        let c = env.cap_cycle(Start(0), [-0.15, 0.15], 9, 3500000).unwrap();
        check(&c, 0., 0.087);
    }

    #[test]
    fn chart_requires_a_true_seam_and_complete_coverage() {
        let b = build::sphere([0.; 3], [1., 0., 0.], 1.).unwrap();
        let mut f = b.faces()[0].clone();
        let band = Band::read(&f, 0.).unwrap();
        // A physical edge at an otherwise identical cut cannot be dropped.
        let other = f.loops[0]
            .iter()
            .find(|c| c.edge != band.seam)
            .unwrap()
            .edge;
        f.loops[0]
            .iter_mut()
            .find(|c| c.edge == band.seam)
            .unwrap()
            .edge = other;
        assert!(Band::read(&f, 0.).is_none());
        let mut hole = b.faces()[0].clone();
        hole.loops.push(hole.loops[0].clone());
        assert!(Band::read(&hole, 0.).is_none());
        let motion = path(0.);
        let env = Envelope::new(&b, &motion, [0., 1.], 3).unwrap();
        for n in [0, 100, 10000] {
            let c = env.cap_cycle(Start(0), [-0.15, 0.15], 9, n).unwrap();
            assert!(!c.closed() && c.tested <= n);
            assert!(c
                .pending
                .iter()
                .any(|(_, e)| matches!(e, CapCycleIssue::Budget)));
            let mut pieces: Vec<_> = c
                .arcs
                .iter()
                .map(|a| a.u)
                .chain(c.pending.iter().map(|p| p.0))
                .collect();
            pieces.sort_by(|a, b| a[0].total_cmp(&b[0]));
            assert_eq!(pieces[0][0], 0.);
            assert!(pieces.last().unwrap()[1] >= turn().hi());
            assert!(pieces.windows(2).all(|w| w[0][1] == w[1][0]));
        }
        assert!(env.cap_cycle(Face(0), [-0.15, 0.15], 9, 1).is_err());
        assert!(env.cap_cycle(End(0), [-2., 2.], 9, 1).is_err());
    }
}
