//! Follow a moving contact across a smooth coedge onto the patch
//! carrying its other, fixed-time visit. The return bounds a small
//! region with three different junctions. See lean/CapReturn.lean.
use super::*;
#[path = "cap_link.rs"]
mod cap_link;
#[path = "cap_fold.rs"]
mod fold;
#[path = "overlap_cut.rs"]
mod overlap;
use Generator::{End, Face, Start};
use SeamKind::{Boundary, Cap, Crossing, Smooth};

// Use the four surface coordinates and the moving time together.
// The cap time is fixed. Projecting each lift separately can leave
// the trimmed patch even when the corrected station is interior.
impl Envelope<'_> {
    fn cap_section(&self, mut s: Seam, p: V, axis: V) -> Option<Seam> {
        use crate::util::linalg::lu_solve;
        use Generator::*;
        let [mut h, mut k] = s.sides;
        let [Face(i), End(j) | Start(j)] = s.sides.map(|h| h.generator) else {
            return None;
        };
        let n = self.pose(k.args[2])?;
        for _ in 0..24 {
            if !self.during(h.args[2]) {
                return None;
            }
            let m = self.pose(h.args[2])?;
            let (f, u, v, w, g) = self.contact(i, h.args, m)?;
            let (a, l, r) = self.tool.faces()[j].surface.d1([k.args[0], k.args[1]]);
            let nh = cross(u, v);
            h.point = m.point(f);
            k.point = n.point(a);
            let d = sub(h.point, k.point);
            let cols = [
                m.vector(u),
                m.vector(v),
                m.vector(w),
                scale(n.vector(l), -1.),
                scale(n.vector(r), -1.),
            ];
            let mut mat: [[f64; 5]; 5] = std::array::from_fn(|i| {
                std::array::from_fn(|j| match i {
                    3 => {
                        if j < 3 {
                            g[j]
                        } else {
                            0.
                        }
                    }
                    4 => {
                        if j < 3 {
                            dot(cols[j], axis)
                        } else {
                            0.
                        }
                    }
                    _ => cols[j][i],
                })
            });
            let mut b = [d[0], d[1], d[2], dot(nh, w), dot(sub(h.point, p), axis)];
            // LU overwrites the residuals with parameter corrections. Check
            // coincidence, section and contact in their original units.
            let converged =
                norm(d) + b[4].abs() < self.tol && b[3].abs() < norm(nh) * norm(w) * 1e-11;
            if !lu_solve(5, mat.as_flattened_mut(), &mut b) {
                return None;
            }
            // Near the fold the same-patch equations also have a trivial
            // root at cap time. Resolve the gap before accepting a station.
            if converged && b[2].abs() < 0.01 * lag(k.args[2], h.args[2]).abs() {
                h.normal = scale(
                    normalised(m.vector(nh))?,
                    if self.tool.faces()[i].reversed {
                        -1.
                    } else {
                        1.
                    },
                );
                k.normal = scale(
                    normalised(n.vector(cross(l, r)))?,
                    if self.tool.faces()[j].reversed {
                        -1.
                    } else {
                        1.
                    },
                );
                if !self.domains[i].contains(self.tool, i, [h.args[0], h.args[1]])
                    || !self.domains[j].contains(self.tool, j, [k.args[0], k.args[1]])
                    || self.contact_theta(h)? <= 0.
                {
                    return None;
                }
                s.sides = [h, k];
                s.point = h.point;
                s.tangent = normalised(cross(h.normal, k.normal))?;
                return Some(s);
            }
            h.args = sub(h.args, [b[0], b[1], b[2]]);
            k.args = sub(k.args, [b[3], b[4], 0.]);
        }
        None
    }
}

// A pair of short cap arms proposes a corner. The crossing arm
// need not reach that corner. Follow the generator cycle instead.
struct Return {
    corner: Junction,
    cut: Junction,
    fold: Junction,
    arms: [Vec<Seam>; 3],
    added: [Vec<Seam>; 3],
}

fn cap_face(g: Generator) -> Option<Generator> {
    match g {
        Start(i) | End(i) => Some(Face(i)),
        _ => None,
    }
}

/// An arm without its first station, which is the tip it starts from.
fn from_tip(mut arm: Vec<Seam>) -> Vec<Seam> {
    arm.remove(0);
    arm
}

fn ordered(arm: &mut [Seam], tol: f64) -> Option<()> {
    let chord = sub(arm.last()?.point, arm[0].point);
    let len = norm(chord);
    if !len.is_finite() || len < tol {
        return None;
    }
    for w in arm.windows(2) {
        let step = sub(w[1].point, w[0].point);
        if dot(step, chord) < 0.95 * norm(step) * len
            || norm(step) > 2. * len / (arm.len() - 1) as f64
            || w[0]
                .sides
                .iter()
                .zip(w[1].sides)
                .any(|(a, b)| a.generator != b.generator || dot(a.normal, b.normal) < 0.999)
        {
            return None;
        }
    }
    order::direct(arm)
}

impl Envelope<'_> {
    fn cap_region(&self, [a, b, c]: [Seam; 3], dirs: [V; 3], reach: f64) -> Option<Return> {
        let [left, right] = a.sides;
        let Face(i) = cap_face(right.generator)? else {
            return None;
        };
        let Face(j) = cap_face(left.generator)? else {
            return None;
        };
        let [moving, fixed] = c.sides;
        let span = self.span[1] - self.span[0];
        let gap = lag(fixed.args[2], moving.args[2]);
        if !(1e-8 * span..0.002 * span).contains(&gap.abs()) || self.contact_theta(moving)? <= 0. {
            return None;
        }
        let mut corner = self.junction(&[a, b, c], self.size * 0.005)?;
        let [l, _, r] = corner.sectors[..] else {
            return None;
        };
        let t = l.args[2];
        let other = Hit {
            generator: Face(j),
            ..l
        };
        let edge = Seam::between(r, other, Smooth);
        let (id, finish) = self.transition_edge(edge)?;
        let e = self.tool.edge(id);
        let m = self.pose(t)?;
        let vel = m.velocity(m.inverse().point(l.point));
        if dot(l.normal, vel).abs() > 1e-6 * norm(vel)
            || norm(sub(l.normal, r.normal)) > 1e-6
            || self.contact_theta(other)? <= 0.
            || self.contact_theta(r)? <= 0.
        {
            return None;
        }
        corner.sectors.push(other);
        // Independently solve the handoff at the material trim.
        let source = self.pose(moving.args[2])?.inverse().point(moving.point);
        let (u, dist) = boundary::nearest(e, source)?;
        if dist > reach {
            return None;
        }
        let h = self
            .coedge_contact(id.index(), u, moving.args[2], i, Some(j), None)
            .ok()??
            .sides[1];
        let cut = self.junction(
            &[
                c,
                Seam::between(fixed, h, Crossing),
                Seam::between(h, moving, Smooth),
            ],
            reach,
        )?;
        let [f, g, h] = cut.sectors[..] else {
            return None;
        };
        let separation = lag(t, h.args[2]);
        if !(0.8..1.2).contains(&(separation / gap))
            || self.contact_theta(f)? <= 0.
            || self.contact_theta(h)? <= 0.
        {
            return None;
        }
        let start = boundary::nearest(e, self.pose(f.args[2])?.inverse().point(f.point))?.0;
        let d = norm(sub(corner.point, cut.point));
        if !(reach..self.size * 0.005).contains(&d) {
            return None;
        }
        let crossing = Seam::between(h, g, Crossing);
        let fold = self.junction(&[crossing, Seam::between(g, h, Cap)], d)?;
        let [y, z] = fold.sectors[..] else {
            return None;
        };
        if self.contact_theta(y)?.abs() > self.contact_theta(h)? * 1e-5
            || lag(y.args[2], t).abs() > span * 1e-10
        {
            return None;
        }
        let mut arms = [vec![a], vec![b], vec![c]];
        for (n, last) in [
            Seam::between(l, corner.sectors[1], Boundary),
            Seam::between(corner.sectors[1], r, Cap),
            Seam::between(f, g, Crossing),
        ]
        .into_iter()
        .enumerate()
        {
            let s = arms[n][0];
            let delta = sub(last.point, s.point);
            if norm(delta) > reach || dot(delta, dirs[n]) < 0.98 * norm(delta) {
                return None;
            }
            let axis = normalised(delta)?;
            for k in 1..4 {
                let p = add(s.point, scale(delta, k as f64 / 4.));
                let prev = *arms[n].last()?;
                let mut q = match n {
                    0 => self.untrimmed_boundary(prev.sides, p).ok()??,
                    1 => self.cap_station(prev.sides[0], p).ok()??,
                    _ => self.cap_section(prev, p, axis)?,
                };
                if q.sides[0].generator != s.sides[0].generator {
                    q.sides.swap(0, 1)
                }
                arms[n].push(q);
            }
            arms[n].push(last);
            ordered(&mut arms[n], self.source_threshold())?;
        }
        let mut smooth = vec![Seam::between(h, f, Smooth)];
        let mut cap = vec![Seam::between(z, y, Cap)];
        let mut returning = vec![crossing];
        let axis = normalised(sub(y.point, h.point))?;
        for n in 1..32 {
            let ratio = n as f64 / 32.;
            let mut s = self
                .coedge_contact(
                    id.index(),
                    start + (finish - start) * ratio,
                    h.args[2] + separation * ratio,
                    i,
                    Some(j),
                    None,
                )
                .ok()??;
            s.sides.swap(0, 1);
            if self.contact_theta(s.sides[0])? <= 0. || self.contact_theta(s.sides[1])? <= 0. {
                return None;
            }
            smooth.push(s);
            let p = add(z.point, scale(sub(l.point, z.point), ratio));
            let q = self.cap_station(cap.last()?.sides[0], p).ok()??;
            if self.contact_theta(q.sides[1])? <= 0. {
                return None;
            }
            cap.push(q);
            let p = add(h.point, scale(sub(y.point, h.point), ratio));
            let prev = *returning.last()?;
            let q = self.cap_section(prev, p, axis)?;
            let [a, b] = q.sides;
            let velocity = m.velocity(m.inverse().point(b.point));
            if !(0.0..1.).contains(&(lag(t, a.args[2]) / lag(t, prev.sides[0].args[2])))
                || lag(t, a.args[2]) * dot(velocity, b.normal) <= 0.
            {
                return None;
            }
            returning.push(q);
        }
        smooth.push(Seam::between(other, r, Smooth));
        cap.push(Seam::between(l, other, Cap));
        returning.push(Seam::between(y, z, Crossing));
        let mut added = [smooth, cap, returning];
        for arm in &mut added {
            ordered(arm, 8. * self.source_threshold())?;
        }
        Some(Return {
            corner,
            cut,
            fold,
            arms,
            added,
        })
    }
}

impl Envelope<'_> {
    // The two local roots coalesce at the fold. Measure occupancy
    // on opposite sides instead of relying on a pair of distinct
    // line hits at the station itself.
    fn cap_exposed(&self, s: Seam) -> bool {
        let e = self.source_threshold();
        let Some(n) = normalised(add(s.sides[0].normal, s.sides[1].normal)) else {
            return false;
        };
        let source = self.located();
        let Some(m) = self.pose(s.sides[0].args[2]) else {
            return false;
        };
        let inward = m.inverse().point(sub(s.point, scale(n, 4. * e)));
        source.signed_near(inward, 8. * e).is_some_and(|v| v < -e)
            && source.solid_place(inward) == crate::query::Place::In
            && matches!(self.contains(add(s.point, scale(n, 4. * e))), Ok(false))
    }

    /// Whether the four ends about one corner, a rim of two caps, a cut of
    /// each and the smooth join of their faces, are parted by the caps' fold or
    /// overlap there.
    pub(super) fn caps_part(&self, paths: &[Vec<Seam>], fan: &[EndUse], reach: f64) -> bool {
        let &[a, b, c, d] = fan else { return false };
        let round = [[a, b, c, d], [b, c, d, a], [c, d, a, b], [d, a, b, c]];
        round.into_iter().any(|uses| {
            let ends = uses.map(|u| end_seam(paths, u));
            let [l, r] = ends[0].sides.map(|h| h.generator);
            ends.map(|s| s.kind) == [Boundary, Cap, Smooth, Cap]
                && matches!((l, r), (Start(_), Start(_)) | (End(_), End(_)))
                && (self.sunk_at_cap(ends, reach) == Some(true)
                    || self.cap_overlap(paths, uses, reach).is_some())
        })
    }

    pub(super) fn cap_regions(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let free = net.open_uses();
        let mut proposals = vec![];
        let mut folds = vec![];
        let mut overlaps = vec![];
        let mut degree = vec![0; net.ends.len() * 2];
        let paths_ref = &*paths;
        for &u in &free {
            let a = end_seam(paths, u);
            let [l, r] = a.sides.map(|h| h.generator);
            if a.kind != Boundary
                || !matches!((l, r), (Start(_), Start(_)) | (End(_), End(_)))
                || l == r
            {
                continue;
            }
            let Some(f) = cap_face(r) else { continue };
            let find = |kind, g, distance| {
                free.iter().copied().filter(move |&z| {
                    let s = end_seam(paths_ref, z);
                    s.kind == kind
                        && s.sides.map(|h| h.generator) == g
                        && norm(sub(s.point, a.point)) < distance
                })
            };
            for v in find(Cap, [r, f], reach) {
                let Some(other) = cap_face(l) else { continue };
                let radius = self.size * 0.02;
                for w in find(Smooth, [f, other], radius) {
                    for x in find(Cap, [other, l], self.size * 0.005) {
                        let uses = [u, v, w, x];
                        if norm(sub(end_seam(paths, w).point, a.point)) < self.size * 0.005 {
                            if let Some(q) = self.cap_fold(paths, uses, reach) {
                                for z in uses {
                                    degree[z.end()] += 1
                                }
                                folds.push((uses, q));
                                continue;
                            }
                        }
                        if norm(sub(end_seam(paths, x).point, a.point)) < reach {
                            if let Some(q) = self.cap_overlap(paths, uses, reach) {
                                for z in uses {
                                    degree[z.end()] += 1
                                }
                                overlaps.push((uses, q));
                            }
                        }
                    }
                }
                for w in find(Crossing, [f, l], self.size * 0.005) {
                    let uses = [u, v, w];
                    let fan = uses.map(|z| end_seam(paths, z));
                    let dirs = std::array::from_fn(|i| outward(fan[i], uses[i]));
                    if let Some(q) = self.cap_region(fan, dirs, reach) {
                        for z in uses {
                            degree[z.end()] += 1;
                        }
                        proposals.push((uses, q));
                    }
                }
            }
        }
        for (uses, q) in proposals {
            if uses.iter().any(|z| degree[z.end()] != 1) {
                continue;
            }
            let samples: Vec<_> = q
                .arms
                .iter()
                .chain(&q.added)
                .flat_map(|p| p.iter().skip(1))
                .copied()
                .collect();
            if !crate::util::par::all_in_order(&samples, |&s| self.cap_exposed(s)) {
                continue;
            }
            let [a, b, c] = uses;
            let old = paths.len();
            let [smooth, cap, crossing] = [0, 1, 2].map(|i| EndUse::at(2 * (old + i), 0));
            let corners = [
                (
                    q.corner,
                    vec![a, b, smooth.opposite().other(), cap.opposite().other()],
                ),
                (q.cut, vec![c, crossing.other(), smooth]),
                (q.fold, vec![crossing.opposite(), cap]),
            ];
            net.graft(
                paths,
                corners,
                q.added,
                uses.into_iter().zip(q.arms.map(from_tip)),
            );
        }
        for (uses, q) in folds {
            if uses.iter().all(|z| degree[z.end()] == 1) {
                q.attach(self, paths, &mut net, uses);
            }
        }
        for (uses, q) in overlaps {
            if uses.iter().all(|z| degree[z.end()] == 1) {
                q.attach(self, paths, &mut net, uses);
            }
        }
        self.link_caps(paths, net, reach)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nurbs::Net;

    // Translate the graph z = uv - u³ along x. Its moving contact
    // v=3u² also lies on the terminal cap at material coordinate
    // -2u, with remaining translation 3u. See CapReturn.cubicGraph.
    fn tool() -> crate::Brep {
        let poles = [-1., -1. / 3., 1. / 3., 1.]
            .into_iter()
            .zip([1., -1., 1., -1.])
            .map(|(u, z)| [-1., 1.].map(|v| [u, v, u * v + z]).to_vec())
            .collect();
        let roof = Net::of(
            3,
            1,
            vec![-1., -1., -1., -1., 1., 1., 1., 1.],
            vec![-1., -1., 1., 1.],
            poles,
            None,
        );
        let floor = |u| vec![[u, -1., -3.], [u, 1., -3.]];
        let wall = |a, b| {
            Net::of(
                1,
                1,
                vec![-1., -1., 1., 1.],
                vec![-1., -1., 1., 1.],
                vec![a, b],
                None,
            )
        };
        let right = wall(roof.poles[3].clone(), floor(1.));
        let left = wall(floor(-1.), roof.poles[0].clone());
        let base = wall(floor(1.), floor(-1.));
        crate::build::lofted(
            [0.; 3],
            [0., 1., 0.],
            [-1., 1.],
            vec![vec![roof, right, base, left]],
        )
        .unwrap()
    }

    #[test]
    fn cubic_return_in_both_time_directions() {
        let tool = tool();
        for reverse in [false, true] {
            let time = |t: f64| if reverse { 1. - t } else { t };
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [0., 1. / 3., 2. / 3., 1.].map(|t| [time(t), 0., 0.]),
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
            for u in [0.25, 0.08, 0.0125] {
                let v = 3. * u * u;
                let point = [1. - 2. * u, v, 2. * u * u * u];
                let a = Hit {
                    generator: Face(0),
                    args: [u * 1.01, v, time(1. - 3. * u)],
                    normal: [0., 0., 1.],
                    point,
                    distance: 0.,
                };
                let b = Hit {
                    generator: if reverse { Start(0) } else { End(0) },
                    args: [-2. * u, v, time(1.)],
                    ..a
                };
                let s = env
                    .cap_section(Seam::between(a, b, Crossing), point, [1., 0., 0.])
                    .unwrap();
                assert!(norm(sub(s.point, point)) < 1e-8);
                assert!((s.sides[0].args[2] - time(1. - 3. * u)).abs() < 1e-8);
                assert_eq!(s.sides[1].args[2], time(1.));
                // A tangential displacement preserves world position to
                // first order but violates the normal-speed equation.
                let eps = 1e-7;
                let off = Hit {
                    args: [u + eps, v, time(1. - 3. * u - eps)],
                    ..a
                };
                let corrected = env
                    .cap_section(Seam::between(off, b, Crossing), point, [1., 0., 0.])
                    .unwrap();
                let [x, y, _] = corrected.sides[0].args;
                assert!((y - 3. * x * x).abs() < 1e-11);
                assert!(env.cap_section(s, [1.5, v, 0.], [1., 0., 0.]).is_none());
            }
        }
    }
}
