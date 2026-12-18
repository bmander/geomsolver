//! Prove exposure on an entire regular graph in (u,time). Test
//! against moving *source faces*, including non-contact preimages.
//! See lean/WallVisibility.lean.
use super::*;

#[derive(Debug)]
pub struct WallTile {
    pub u: Span,
    pub time: Span,
    pub v: Span,
    pub point: Box3,
    /// True when (u,time) already gives the outward orientation.
    pub forward: bool,
}

#[derive(Debug)]
pub enum WallIssue {
    Budget,
    Graph,
    Orientation,
    /// A moving source box could not be separated. This alone
    /// does not tell us whether it covers or touches the graph.
    Preimage(SearchBox),
}

#[derive(Debug)]
pub struct WallGap {
    pub u: Span,
    pub time: Span,
    pub issue: WallIssue,
}

/// The outward boundary use on the wall. Its cap uses the same
/// fiber of the contact graph in the opposite direction.
#[derive(Debug)]
pub struct WallRim {
    pub cap: Generator,
    pub increasing: bool,
    /// Tiles touching this time limit in increasing u order.
    pub tiles: Vec<usize>,
}

#[derive(Debug)]
pub struct ContactWall {
    pub face: usize,
    pub band: Span,
    pub span: Span,
    pub tested: usize,
    pub tiles: Vec<WallTile>,
    pub pending: Vec<WallGap>,
}

impl ContactWall {
    /// Both rims are indexed by the original face, band and the
    /// exact time limit. Only a fully covered annulus can supply them.
    pub fn rims(&self) -> Option<[WallRim; 2]> {
        if !self.pending.is_empty() {
            return None;
        }
        let forward = self.tiles.first()?.forward;
        if self.tiles.iter().any(|t| t.forward != forward) {
            return None;
        }
        // Mixed differences of half-open rectangle indicators.
        // Their two-dimensional prefix sum is the tile multiplicity.
        // Compare with the parent including every interior time slab.
        let mut corners = std::collections::BTreeMap::new();
        let mut add = |u: Span, t: Span, sign: i64| {
            for (i, x) in u.into_iter().enumerate() {
                for (j, y) in t.into_iter().enumerate() {
                    *corners
                        .entry((limit_bits(x), limit_bits(y)))
                        .or_insert(0i64) += if i == j { sign } else { -sign };
                }
            }
        };
        add([0., (Iv::point(0.) + turn()).hi()], self.span, -1);
        for t in &self.tiles {
            if !(t.u[0] < t.u[1] && t.time[0] < t.time[1]) {
                return None;
            }
            add(t.u, t.time, 1);
        }
        if corners.values().any(|&v| v != 0) {
            return None;
        }
        let rim = |end: bool| {
            let k = usize::from(end);
            let mut tiles: Vec<_> = (0..self.tiles.len())
                .filter(|&i| self.tiles[i].time[k] == self.span[k])
                .collect();
            tiles.sort_unstable_by(|&a, &b| self.tiles[a].u[0].total_cmp(&self.tiles[b].u[0]));
            let mut u = 0.;
            for &i in &tiles {
                let [l, h] = self.tiles[i].u;
                if l != u || l >= h || l >= turn().lo() {
                    return None;
                }
                u = h;
            }
            (u >= turn().hi()).then_some(WallRim {
                cap: if end {
                    End(self.face)
                } else {
                    Start(self.face)
                },
                increasing: forward ^ end,
                tiles,
            })
        };
        Some([rim(false)?, rim(true)?])
    }
}

struct Target {
    tile: WallTile,
    i: usize,
    n: I3,
    collar: I3,
}

// The same dyadic time intervals recur on many source rectangles.
// Keep only a bounded per-search cache, always keyed by both limits.
#[derive(Default)]
struct Poses(std::collections::HashMap<[u64; 2], Pose>);
impl Poses {
    fn get(&mut self, index: &SectionIndex, t: Span) -> Option<&Pose> {
        if self.0.len() >= 1024 {
            self.0.clear();
        }
        Some(match self.0.entry(t.map(f64::to_bits)) {
            std::collections::hash_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::hash_map::Entry::Vacant(e) => e.insert(index.wall_pose(t)?),
        })
    }
}

fn det(a: I3, b: I3, c: I3) -> Iv {
    dot3(a, cross3(b, c))
}

impl SectionIndex<'_, '_> {
    fn target(&self, i: usize, u: Span, t: Span, band: Span, h: f64) -> Result<Target, WallIssue> {
        use WallIssue::*;
        let (v, [gu, gv, gt]) = self.contact_band(i, u, band, t).ok_or(Graph)?;
        let p = source(self.env, Face(i), [u, v, t]).ok_or(Graph)?;
        let m = self.wall_pose(t).ok_or(Graph)?;
        let rev = self.env.tool.faces()[i].reversed;
        let normal = matrix(m.r, cross3(p.d[0], p.d[1]));
        let n = if rev { normal.map(|x| -x) } else { normal };
        let [a, b] = p.d.map(|q| matrix(m.r, q));
        let wu = sub3(a, scale3(b, gu / gv));
        let wt = sub3(m.velocity(p.at), scale3(b, gt / gv));
        let forward = positive(det(wu, wt, n)).ok_or(Orientation)?;
        // Opposing boundary uses at both caps. A local fold in
        // the wrong direction cannot certify an exposed wall.
        if forward != positive(gv).ok_or(Graph)? {
            return Err(Orientation);
        }
        let pt = m.point(p.at);
        let [x, y, z] = pt;
        let point = [
            x.bounds().ok_or(Graph)?,
            y.bounds().ok_or(Graph)?,
            z.bounds().ok_or(Graph)?,
        ];
        let tile = WallTile {
            u,
            time: t,
            v,
            point,
            forward,
        };
        Ok(Target {
            tile,
            i,
            n,
            collar: add3(pt, scale3(n, Iv::new(0., h))),
        })
    }

    fn wall_pose(&self, t: Span) -> Option<Pose> {
        Some(Pose::from(self.path.motion_jet(iv(t).0?)?))
    }

    // The candidate and another preimage are on this same smooth
    // source. All intermediate parameters lie in the hull, after
    // lifting the second angular interval by an exact period.
    fn diagonal(&self, poses: &mut Poses, w: &Target, [u, v, t]: Box3) -> Option<bool> {
        let base = iv(w.tile.u);
        let d = iv(u).mid() - base.mid();
        let other = if d > std::f64::consts::PI {
            iv(u) - turn()
        } else if d < -std::f64::consts::PI {
            iv(u) + turn()
        } else {
            iv(u)
        };
        let hull = [
            base.hull(other).bounds()?,
            iv(w.tile.v).hull(iv(v)).bounds()?,
            iv(w.tile.time).hull(iv(t)).bounds()?,
        ];
        let p = source(self.env, Face(w.i), hull)?;
        let m = poses.get(self, hull[2])?;
        let [a, b] = p.d.map(|q| matrix(m.r, q));
        let vel = m.velocity(p.at);
        let n = w.n;
        // Secant columns enclose averages along the straight
        // parameter segment. Eliminate the outward offset first.
        let d = det(a, b, n);
        if d.has_zero() {
            return None;
        }
        let x = -det(vel, b, n) / d;
        let y = -det(a, vel, n) / d;
        let second = second(&self.env.tool.faces()[w.i].surface, hull, &p)?;
        let [aa, ab, bb] = second.map(|q| dot3(n, matrix(m.r, q)));
        let [at, bt] = p.d.map(|q| dot3(n, matrix(m.dr, q)));
        let tt = dot3(n, add3(m.ddc, matrix(m.ddr, sub3(p.at, m.origin))));
        let q = aa * x.square() + bb * y.square() + (ab * x * y + at * x + bt * y).times(2.) + tt;
        Some(q.hi() < 0.)
    }

    fn clear(
        &self,
        poses: &mut Poses,
        w: &Target,
        used: &mut usize,
        limit: usize,
    ) -> Result<(), WallIssue> {
        // Use all face rectangles before speed filtering. Even a
        // transverse, untrimmed source can obstruct a collar.
        for i in 0..self.env.tool.faces().len() {
            for &domain in &self.domains[&Face(i)] {
                let mut todo = vec![(domain, 0)];
                while let Some((args, depth)) = todo.pop() {
                    if *used >= limit {
                        return Err(WallIssue::Budget);
                    }
                    *used += 1;
                    let fail = || {
                        WallIssue::Preimage(SearchBox {
                            generator: Face(i),
                            args,
                            on_sheet: false,
                        })
                    };
                    let p = source(self.env, Face(i), args).ok_or_else(fail)?;
                    let m = poses.get(self, args[2]).ok_or_else(fail)?;
                    let pt = m.point(p.at);
                    if (0..3)
                        .any(|k| pt[k].hi() < w.collar[k].lo() || pt[k].lo() > w.collar[k].hi())
                    {
                        continue;
                    }
                    let speed = [p.d[0], p.d[1], m.velocity(p.at)];
                    if i == w.i && self.diagonal(poses, w, args) == Some(true) {
                        continue;
                    }
                    if depth >= 25 {
                        return Err(fail());
                    }
                    // The diagonal test cancels the time increment.
                    // Prefer reducing UV uncertainty on that face.
                    let width = |k: usize| {
                        let weight = if i == w.i && k == 2 { 0.125 } else { 1. };
                        weight
                            * (args[k][1] - args[k][0])
                            * speed[k]
                                .iter()
                                .map(|v| v.hi().abs().max(v.lo().abs()))
                                .fold(0.0_f64, f64::max)
                    };
                    let k = (0..3)
                        .max_by(|&a, &b| width(a).total_cmp(&width(b)))
                        .unwrap();
                    let mid = iv(args[k]).mid();
                    if !(args[k][0] < mid && mid < args[k][1]) {
                        return Err(fail());
                    }
                    let (mut l, mut r) = (args, args);
                    l[k][1] = mid;
                    r[k][0] = mid;
                    todo.push((r, depth + 1));
                    todo.push((l, depth + 1));
                }
            }
        }
        Ok(())
    }
}

impl Envelope<'_> {
    /// Search a complete periodic face for one exposed regular
    /// contact graph over the supplied meridian band and full time.
    /// The tested outward segment is `X + [0,height] n`, where n is
    /// the unnormalized oriented source normal. A wider segment
    /// strengthens the check but may encounter unrelated geometry.
    /// The limit counts target attempts and candidate source boxes.
    pub fn contact_wall(
        &self,
        face: usize,
        band: Span,
        height: f64,
        limit: usize,
    ) -> Result<ContactWall, KernelError> {
        let mut index = self.index_with_cut(1, Some(0.))?;
        // Complete meridians can be enclosed at the poles or recut
        // at a different periodic seam without removing material.
        for (i, f) in self.tool.faces().iter().enumerate() {
            if let Some(v) = endcap::full_meridian(f) {
                for d in index.domains.get_mut(&Face(i)).into_iter().flatten() {
                    d[1] = v;
                }
            }
        }
        let Some(Some(rect)) = index.bands.get(face) else {
            return Err(KernelError::failed("expected a complete periodic face"));
        };
        let recut = endcap::full_meridian(&self.tool.faces()[face]).is_some_and(|v| {
            v[0].next_up().next_up() < band[0] && band[1] < v[1].next_down().next_down()
        });
        if !((recut || (rect.v[0] < band[0] && band[1] < rect.v[1]))
            && band[0] < band[1]
            && height.is_finite()
            && height > 0.)
        {
            return Err(KernelError::failed("invalid wall band or normal offset"));
        }
        let mut out = ContactWall {
            face,
            band,
            span: self.span,
            tested: 0,
            tiles: Vec::new(),
            pending: Vec::new(),
        };
        let mut poses = Poses::default();
        let mut todo = vec![([rect.u(), self.span], [0_usize; 2])];
        while let Some(([u, t], levels)) = todo.pop() {
            let result = if out.tested >= limit {
                Err(WallIssue::Budget)
            } else {
                out.tested += 1;
                index.target(face, u, t, band, height).and_then(|w| {
                    index.clear(&mut poses, &w, &mut out.tested, limit)?;
                    Ok(w.tile)
                })
            };
            let issue = match result {
                Ok(tile) => {
                    out.tiles.push(tile);
                    continue;
                }
                Err(e) => e,
            };
            let k = usize::from(levels[0] > levels[1] + 4);
            let mut a = [u, t];
            let mid = iv(a[k]).mid();
            if matches!(issue, WallIssue::Budget)
                || levels[0] + levels[1] >= 14
                || !(a[k][0] < mid && mid < a[k][1])
            {
                out.pending.push(WallGap { u, time: t, issue });
                continue;
            }
            let mut b = a;
            a[k][1] = mid;
            b[k][0] = mid;
            let mut next = levels;
            next[k] += 1;
            todo.push((b, next));
            todo.push((a, next));
        }
        Ok(out)
    }
}

/// One edge use in the common refinement of a wall rim and its
/// independently selected cap boundary. The cap use runs oppositely.
#[derive(Debug)]
pub struct WallLink {
    pub tile: usize,
    pub arc: usize,
    pub u: Span,
    pub v: Span,
    pub point: Box3,
    pub wall_increasing: bool,
}

#[derive(Debug)]
pub enum WallJoinIssue {
    OpenWall,
    OpenCap,
    Identity,
    Incidence,
}

#[derive(Debug)]
pub struct WallAssembly {
    pub wall: ContactWall,
    pub caps: [CapCycle; 2],
    /// Start and end, respectively. Never supplies a partial loop.
    pub links: [Result<Vec<WallLink>, WallJoinIssue>; 2],
}

// These computations share the exact same envelope, face and
// meridional band. The endpoints are unique roots on each fiber.
// Enclosure intersection tightens bounds after proving identity.
pub(super) fn join(
    w: &ContactWall,
    rim: &WallRim,
    c: &CapCycle,
    rev: bool,
) -> Result<Vec<WallLink>, WallJoinIssue> {
    use WallJoinIssue::*;
    if !c.closed() {
        return Err(OpenCap);
    }
    if c.generator != rim.cap || c.band != w.band {
        return Err(Identity);
    }
    let meet = |a: Span, b: Span| {
        let lo = a[0].max(b[0]);
        let hi = a[1].min(b[1]);
        (lo <= hi).then_some([lo, hi]).ok_or(Identity)
    };
    let mut links = Vec::new();
    let (mut i, mut j, mut at) = (0, 0, 0.);
    while let (Some(&tile), Some(a)) = (rim.tiles.get(i), c.arcs.get(j)) {
        let t = &w.tiles[tile];
        if a.counts != [1, 0] || (a.cap_below ^ rev) != rim.increasing {
            return Err(Incidence);
        }
        let u = meet(t.u, a.u)?;
        if u[0] != at || u[0] >= u[1] {
            return Err(Identity);
        }
        let [x, y, z] = [0, 1, 2].map(|k| meet(t.point[k], a.point[k]));
        links.push(WallLink {
            tile,
            arc: j,
            u,
            v: meet(a.v, t.v)?,
            point: [x?, y?, z?],
            wall_increasing: rim.increasing,
        });
        at = u[1];
        i += usize::from(t.u[1] == at);
        j += usize::from(a.u[1] == at);
    }
    if i != rim.tiles.len() || j != c.arcs.len() || at < turn().hi() {
        return Err(Identity);
    }
    Ok(links)
}

impl Envelope<'_> {
    /// Match two independent cap searches to a full contact wall
    /// using this same source and motion. Work limits are per wall
    /// and per cap respectively. Retain all unresolved domains.
    pub fn wall_with_caps(
        &self,
        face: usize,
        band: Span,
        height: f64,
        wall_limit: usize,
        bins: usize,
        cap_limit: usize,
    ) -> Result<WallAssembly, KernelError> {
        let wall = self.contact_wall(face, band, height, wall_limit)?;
        let caps = [
            self.cap_cycle(Start(face), band, bins, cap_limit)?,
            self.cap_cycle(End(face), band, bins, cap_limit)?,
        ];
        let rev = self.tool.faces()[face].reversed;
        let links = match wall.rims() {
            None => [Err(WallJoinIssue::OpenWall), Err(WallJoinIssue::OpenWall)],
            Some(rims) => std::array::from_fn(|k| join(&wall, &rims[k], &caps[k], rev)),
        };
        Ok(WallAssembly { wall, caps, links })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn straight(speed: f64) -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|x| [speed * x, 0., 0.]),
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn inner_torus_wall_and_reversed_motion_have_opposite_sense() {
        let sphere = build::sphere([0.; 3], [1., 0., 0.], 1.).unwrap();
        let torus = build::torus([0.; 3], [1., 0., 0.], 2., 1.).unwrap();
        for (b, rate, v) in [(&sphere, -1., 0.), (&torus, 1., std::f64::consts::PI)] {
            let path = straight(rate);
            let env = Envelope::new(b, &path, [0., 1.], 3).unwrap();
            let wall = env
                .contact_wall(0, [v - 0.14, v + 0.14], 1e-5, 250000)
                .unwrap();
            let [start, end] = wall.rims().unwrap();
            assert!(!start.increasing && end.increasing);
            for tile in wall.tiles {
                assert!(tile.v[0] <= v && v <= tile.v[1]);
                let (s, c) = iv(tile.u).mid().sin_cos();
                for (bounds, value) in
                    tile.point
                        .into_iter()
                        .zip([rate * 3. * iv(tile.time).mid(), c, s])
                {
                    assert!(bounds[0] <= value && value <= bounds[1]);
                }
            }
        }
    }

    #[test]
    fn curved_translation_and_rotation_preserve_whole_wall() {
        let ball = build::sphere([0.; 3], [1., 0., 0.], 1.).unwrap();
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
            let rates = if spin { [0.15, 0.05, -0.04] } else { [0.; 3] };
            let path = Trajectory::bezier_tumble([0.; 3], controls, rates).unwrap();
            let env = Envelope::new(&ball, &path, [0., 1.], 3).unwrap();
            let mut wall = env.contact_wall(0, [-0.15, 0.15], 1e-5, 500000).unwrap();
            assert!(wall.rims().is_some());
            assert!(wall.tiles.iter().any(|t| !iv(t.v).has_zero()));
            let idx = wall
                .tiles
                .iter()
                .position(|t| t.time[0] > 0. && t.time[1] < 1.)
                .unwrap();
            // Damage wholly away from either rim must invalidate both.
            wall.tiles.swap_remove(idx);
            assert!(wall.rims().is_none());
        }
    }

    #[test]
    fn repeated_wall_and_exhaustion_never_supply_rims() {
        let ball = |x| build::sphere([x, 0., 0.], [1., 0., 0.], 1.).unwrap();
        let b = ball(0.).joined(&ball(2.5));
        let path = straight(1.);
        let env = Envelope::new(&b, &path, [0., 1.], 3).unwrap();
        for limit in [0, 20000] {
            let w = env.contact_wall(0, [-0.15, 0.15], 1e-5, limit).unwrap();
            assert!(w.tested <= limit && w.rims().is_none());
            assert!(w
                .pending
                .iter()
                .any(|g| matches!(g.issue, WallIssue::Budget)));
            if limit > 0 {
                assert!(w.pending.iter().any(|g| matches!(
                    g.issue,
                    WallIssue::Preimage(SearchBox {
                        generator: Face(1),
                        ..
                    })
                )));
                assert!(w.tiles.iter().all(|t| t.time[1] < 2.5 / 3.));
            }
        }
        for height in [0., -1., f64::NAN] {
            assert!(env.contact_wall(0, [-0.15, 0.15], height, 10).is_err());
        }
    }
}
