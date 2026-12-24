//! A swept edge X can return to a neighbouring cap Q and then meet
//! another cap F at its material boundary with Q. Follow both crossings
//! from regular sections, stopping at the switch and the vertex orbit.
//! See lean/CapChain.lean.
use super::corner_fan::Proposal;
use super::*;
use Generator::{Edge, End, Face, Start};
use SeamKind::{Boundary, Crossing};

fn link(a: Hit, b: Hit) -> Seam {
    Seam {
        point: a.point,
        sides: [a, b],
        kind: Crossing,
        tangent: cross(a.normal, b.normal),
    }
}

fn same_cap(a: Generator, b: Generator) -> bool {
    a != b && matches!((a, b), (Start(_), Start(_)) | (End(_), End(_)))
}

// Check that a complete transverse section crosses the two known
// visits and no others at the seam. A buried pair is a veto, while
// an unbalanced or incomplete section cannot establish visibility.
fn exits(env: &Envelope<'_>, q: Seam, dir: V, hits: &[Hit]) -> Option<bool> {
    let mut seen = [false; 2];
    let mut depth = 0;
    let mut outside = None;
    for h in hits {
        let slope = dot(h.normal, dir);
        if slope.abs() < 1e-7 {
            return None;
        }
        depth += if slope < 0. { 1 } else { -1 };
        if depth < 0 {
            return None;
        }
        if h.distance.abs() <= 64. * env.tol {
            let k = env.witness(&q, h, 1e-8)?;
            if slope < 0. || seen[k] {
                return None;
            }
            seen[k] = true;
            outside = Some(depth == 0);
        }
    }
    if depth != 0 || seen != [true, true] {
        return None;
    }
    outside
}

impl Envelope<'_> {
    fn chain_exposed(&self, q: Seam) -> bool {
        if q.kind != Crossing {
            return self.wall_exposed(q);
        }
        let [a, b] = q.sides;
        let (Some(n), Some(t)) = (
            normalised(add(a.normal, b.normal)),
            normalised(cross(a.normal, b.normal)),
        ) else {
            return false;
        };
        let mut votes = 0;
        for tilt in [1., -1., 2., -2., 0., 0.4, -0.4] {
            let dir = unit(add(n, scale(t, tilt)));
            let Ok(hits) = self.events(q.point, dir) else {
                return false;
            };
            match exits(self, q, dir, &hits) {
                Some(false) => return false,
                Some(true) => {
                    votes += 1;
                    if votes == 2 {
                        return true;
                    }
                }
                None => (),
            }
        }
        false
    }

    // The nontrivial return has rate -(2*g_t+theta)/(2*g_u).
    // Check its limiting direction without normalizing the vanishing
    // cross product of the two normals at the cap.
    fn cap_departure(&self, x: Hit, q: Hit) -> Option<V> {
        let Edge(i) = x.generator else {
            return None;
        };
        let (j, sign) = match q.generator {
            Start(j) => (j, 1.),
            End(j) => (j, -1.),
            _ => return None,
        };
        let id = self.edges[i];
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let face = &self.tool.faces()[j];
        let u = x.args[0];
        let co = self.material_coedge(id, j)?;
        let [du, dv] = co
            .pcurve
            .derivative(u, e, &face.surface, self.tool.vertices());
        let m = self.pose(q.args[2])?;
        let (_, a, b, w, g) = self.contact(j, q.args, m)?;
        let theta = theta::scaled_theta(a, b, cross(a, b), w, g, 1.);
        let gu = g[0] * du + g[1] * dv;
        if gu == 0.
            || self.contact_theta(Hit {
                generator: Face(j),
                ..q
            })? >= 0.
            || dot(x.normal, q.normal) < 0.99999
        {
            return None;
        }
        let (_, s) = c.d1(u);
        let d = sub(scale(w, 2. * gu), scale(s, 2. * g[2] + theta));
        normalised(scale(m.vector(d), sign * gu.signum()))
    }

    fn cap_chain(&self, paths: &[Vec<Seam>], uses: [EndUse; 5], reach: f64) -> Option<Proposal> {
        let [a, b, c, d, e] = uses.map(|u| end_seam(paths, u));
        let left = self.junction(&[a, b, link(b.sides[1], a.sides[0])], reach)?;
        let right = self.junction(&[e, d, link(d.sides[1], e.sides[0])], reach)?;
        let [x, p, q] = left.sectors[..] else {
            return None;
        };
        let [f, y, z] = right.sectors[..] else {
            return None;
        };
        // Use the cap pair for the section location and the orbit
        // cut for the independent visit time, away from equal time.
        let [g, h] = c.sides;
        let seed = Hit {
            args: [x.args[0], 0., z.args[2]],
            ..x
        };
        let mid = self.junction(&[c, link(h, seed), link(seed, g)], 16. * reach)?;
        let [i, j, k] = mid.sectors[..] else {
            return None;
        };
        let out = |s: Seam, u: EndUse| scale(s.tangent, if u.last { -1. } else { 1. });
        for (l, r, third, dir) in [
            (i, j, k, out(c, uses[2])),
            (j, k, i, normalised(sub(left.point, mid.point))?),
            (k, i, j, normalised(sub(right.point, mid.point))?),
        ] {
            if dot(coupled::exterior(coupled::pair(l, r)?, third)?, dir) < 0.9 {
                return None;
            }
        }
        if dot(out(d, uses[3]), f.normal) <= 1e-6 || dot(out(a, uses[0]), out(b, uses[1])) > -0.99 {
            return None;
        }
        self.enters_wall(y, f, out(e, uses[4]))?;
        self.enters_wall(z, f, sub(mid.point, right.point))?;
        let departure = self.cap_departure(x, q)?;
        let mut arc = self.pinch_wall([j, k], [q, x])?;
        let axis = normalised(sub(mid.point, left.point))?;
        if dot(departure, axis) < 0.99
            || arc.windows(2).any(|w| {
                let step = sub(w[0].point, w[1].point);
                dot(step, axis) < 0.98 * norm(step)
                    || w[0]
                        .sides
                        .into_iter()
                        .zip(w[1].sides)
                        .any(|(l, r)| dot(l.normal, r.normal) < 0.97)
            })
        {
            return None;
        }
        arc.reverse();
        order::direct(&mut arc)?;
        let mut prop = Proposal::new(paths);
        let qx = prop.add(arc);
        let xf = prop.add(self.corner_arc([k, i], [z, f], 32)?);
        for (u, root, l, r) in [
            (uses[0], &left, x, p),
            (uses[1], &left, p, q),
            (uses[2], &mid, i, j),
            (uses[3], &right, y, z),
            (uses[4], &right, f, y),
        ] {
            let last = Seam {
                point: root.point,
                kind: end_seam(paths, u).kind,
                ..link(l, r)
            };
            prop.extend(self, paths, u, last, reach)?;
        }
        prop.stars.extend([
            (left, vec![uses[0], uses[1], qx]),
            (mid, vec![uses[2], qx.opposite(), xf]),
            (right, vec![uses[4], uses[3], xf.opposite()]),
        ]);
        Some(prop)
    }

    pub(super) fn cap_chains(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut free = vec![];
        for (k, v) in net.ends.iter().flatten().enumerate() {
            if v.is_none() {
                for side in 0..2 {
                    free.push(EndUse::at(k, side));
                }
            }
        }
        let s = |u| end_seam(paths, u);
        let gen = |u| s(u).sides.map(|h| h.generator);
        let mut options = vec![];
        let base = paths.len();
        let mut counts = vec![0; 2 * base];
        for &e in &free {
            let [f @ (Start(_) | End(_)), y @ Edge(_)] = gen(e) else {
                continue;
            };
            if s(e).kind != Crossing {
                continue;
            }
            let near = |u, v, r| s(u).kind == Boundary && norm(sub(s(u).point, s(v).point)) <= r;
            for &d in &free {
                let [yy, x @ Edge(_)] = gen(d) else {
                    continue;
                };
                if y != yy || x == y || !near(d, e, reach) {
                    continue;
                }
                for &a in &free {
                    let [xx, p] = gen(a);
                    if x != xx || !same_cap(p, f) || !near(a, e, 16. * reach) {
                        continue;
                    }
                    for &b in &free {
                        let [pp, q] = gen(b);
                        if p != pp || !same_cap(p, q) || q == f || !near(b, a, reach) {
                            continue;
                        }
                        for &c in &free {
                            if gen(c) != [f, q]
                                || !near(c, a, 16. * reach)
                                || !near(c, e, 16. * reach)
                            {
                                continue;
                            }
                            let uses = [a, b, c, d, e];
                            // Both tips of a short cap trim may be nearby.
                            // Count only geometrically admissible chains.
                            let Some(prop) = self.cap_chain(paths, uses, reach) else {
                                continue;
                            };
                            for u in uses {
                                counts[u.end()] += 1;
                            }
                            options.push((uses, prop));
                        }
                    }
                }
            }
        }
        for (uses, mut prop) in options {
            if uses.iter().any(|u| counts[u.end()] != 1) {
                continue;
            }
            // A previous edit changes arc indices and possibly the
            // other end of an inherited trim. Rebuild against it.
            if paths.len() != base {
                let Some(fresh) = self.cap_chain(paths, uses, reach) else {
                    continue;
                };
                prop = fresh;
            }
            prop.apply_with(self, paths, &mut net, |q| self.chain_exposed(q));
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn balanced_sections_require_two_distinct_exits_and_no_cover() {
        let tool = crate::build::block([0.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1. / 3., 2. / 3., 1.].map(|t| [0., t, t]),
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
        let dir = [1., 0., 0.];
        let a = Hit {
            generator: Start(0),
            normal: dir,
            args: [0.; 3],
            point: [0.; 3],
            distance: 0.,
        };
        let b = Hit {
            generator: Edge(0),
            args: [0., 0., 0.1],
            ..a
        };
        let enter = Hit {
            distance: -1.,
            normal: scale(dir, -1.),
            ..a
        };
        let leave = Hit { distance: 1., ..a };
        let check = |hits: &[Hit]| exits(&env, link(a, b), dir, hits);
        assert_eq!(check(&[enter, enter, a, b]), Some(true));
        assert_eq!(check(&[enter, enter, b, a]), Some(true));
        assert_eq!(check(&[enter, enter, enter, a, b, leave]), Some(false));
        assert_eq!(check(&[enter, enter, a, a]), None);
        assert_eq!(check(&[enter, a, b]), None);
        assert_eq!(check(&[enter, enter, a, b, enter]), None);
        assert_eq!(
            check(&[
                enter,
                enter,
                a,
                Hit {
                    args: [0., 0., 0.2],
                    ..b
                }
            ]),
            None
        );
    }
}
