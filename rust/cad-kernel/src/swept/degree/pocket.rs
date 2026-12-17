//! An edge returning to its own cap can bound a whole missing loop.
//! Identify the common neighbouring cap from the material coedge.
//! Solve its three junctions independently before adding any trim.
use super::*;
use repair::Star;
use Generator::*;
use SeamKind::*;

fn link(a: Hit, b: Hit, kind: SeamKind) -> Seam {
    Seam {
        sides: [a, b],
        tangent: cross(a.normal, b.normal),
        kind,
        point: a.point,
    }
}

impl Envelope<'_> {
    // Follow planes perpendicular to the chord, starting at the regular
    // end. At the return to the cap the two normals coincide. Use the
    // independent speed zero there instead of a singular last section.
    fn cap_path(&self, left: [Hit; 2], right: [Hit; 2], kind: SeamKind) -> Option<Vec<Seam>> {
        let d = sub(right[0].point, left[0].point);
        let axis = normalised(d)?;
        let mut path = vec![link(left[0], left[1], kind)];
        let mut sides = left;
        let n = if dot(right[0].normal, right[1].normal) > 1. - 1e-8 {
            192
        } else {
            32
        };
        for k in 1..n {
            let p = add(left[0].point, scale(d, k as f64 / n as f64));
            let s = if kind == Boundary {
                self.untrimmed_boundary(sides, p).ok()??
            } else {
                let sign = dot(axis, cross(sides[0].normal, sides[1].normal)).signum();
                self.untrimmed_crossing(sides, p, scale(axis, sign))?
            };
            if ![1e-4, 1e-5, 1e-6, 1e-7, 1e-8]
                .iter()
                .any(|&w| self.visible_join_in(s, w).ok().flatten().is_some())
            {
                return None;
            }
            sides = s.sides;
            path.push(s);
        }
        path.push(link(right[0], right[1], kind));
        // Reject jumps to remote inverse visits and returns that run
        // backwards through the section planes.
        for w in path.windows(2) {
            let step = sub(w[1].point, w[0].point);
            if dot(step, axis) < 0.25 * norm(step)
                || norm(step) > norm(d) * 0.08
                || w[0].sides.iter().zip(w[1].sides).any(|(a, b)| {
                    a.generator != b.generator
                        || dot(a.normal, b.normal) < 0.8
                        || (a.args[2] - b.args[2]).abs() > 0.002 * (self.span[1] - self.span[0])
                })
            {
                return None;
            }
        }
        order::direct(&mut path)?;
        Some(path)
    }

    pub(super) fn cap_loop(
        &self,
        paths: &[Vec<Seam>],
        tips: &[EndUse],
        u: EndUse,
    ) -> Option<(Vec<Vec<Seam>>, Vec<Star>)> {
        let s = end_seam(paths, u);
        let [e, top] = s.sides;
        let Edge(i) = e.generator else { return None };
        let is_end = matches!(top.generator, End(_));
        if s.kind != Boundary || !matches!(top.generator, Start(_) | End(_)) {
            return None;
        }
        let reach = self.size * 5e-5;
        let find = |kind, g, near: V, limit: f64| {
            let mut candidates = tips.iter().copied().filter_map(|v| {
                let q = end_seam(paths, v);
                if q.kind != kind
                    || norm(sub(q.point, near)) > limit
                    || q.sides[0].generator == q.sides[1].generator
                {
                    return None;
                }
                if q.sides[0].generator == g {
                    Some(v)
                } else if q.sides[1].generator == g {
                    Some(v.other())
                } else {
                    None
                }
            });
            let v = candidates.next()?;
            candidates.next().is_none().then_some(v)
        };
        let mut v = tips
            .iter()
            .copied()
            .filter(|v| v.arc != u.arc)
            .filter_map(|v| {
                let q = end_seam(paths, v);
                if q.kind != Boundary || norm(sub(q.point, s.point)) > reach {
                    return None;
                }
                if q.sides[1].generator == top.generator {
                    Some(v)
                } else if q.sides[0].generator == top.generator {
                    Some(v.other())
                } else {
                    None
                }
            });
        let r = v.next()?;
        if v.next().is_some() {
            return None;
        }
        let wall = end_seam(paths, r).sides[0];
        let (Start(j) | End(j)) = wall.generator else {
            return None;
        };
        if is_end != matches!(wall.generator, End(_)) {
            return None;
        }
        self.material_coedge(self.edges[i], j)?;
        let (q, _) = self.speed_zero(wall, e, 0.001)?;
        if norm(sub(q, s.point)) > reach || norm(sub(q, wall.point)) > reach {
            return None;
        }
        let [ee, tt] = self.untrimmed_boundary([e, top], q).ok()??.sides;
        let [ww, lid] = self.untrimmed_boundary([wall, top], q).ok()??.sides;
        let gap = [ee, tt, ww, lid]
            .map(|h| norm(sub(h.point, q)))
            .into_iter()
            .fold(0., f64::max);
        if gap > self.source_threshold() || dot(ee.normal, ww.normal) < 1. - 1e-8 {
            return None;
        }
        let rim = Junction {
            point: q,
            sectors: vec![tt, ee, ww],
            gap,
        };

        let limit = self.size * 0.05;
        let a0 = find(Crossing, wall.generator, q, limit)?.other();
        let b0 = find(Crossing, e.generator, q, limit)?;
        let [f, w] = end_seam(paths, a0).sides;
        let [g, h] = end_seam(paths, b0).sides;
        if !matches!(f.generator, Face(_)) || f.generator != h.generator || a0.arc == b0.arc {
            return None;
        }
        let m = self.path.at(w.args[2]).ok()?;
        let local = m.inverse().point(w.point);
        let mut adjacent = self.tool.faces()[j].loops.iter().flatten().filter_map(|c| {
            let (_, dist) = boundary::nearest(self.tool.edge(c.edge), local)?;
            if dist > reach {
                return None;
            }
            self.tool
                .edge_uses(c.edge)
                .iter()
                .map(|u| u.face.index())
                .find(|&k| k != j)
        });
        let k = adjacent.next()?;
        if adjacent.next().is_some() {
            return None;
        }
        let face = &self.tool.faces()[k];
        let floor = |point: V| -> Option<Hit> {
            let uv = face.surface.inverse(m.inverse().point(point));
            let normal = scale(
                m.vector(face.surface.normal(uv)?),
                if face.reversed { -1. } else { 1. },
            );
            let x = m.point(face.surface.point(uv));
            if norm(sub(x, point)) > reach {
                return None;
            }
            Some(Hit {
                generator: if is_end { End(k) } else { Start(k) },
                point: x,
                args: [uv[0], uv[1], w.args[2]],
                normal,
                distance: 0.,
            })
        };
        let z = floor(w.point)?;
        let a = self.junction(
            &[
                link(f, w, Crossing),
                link(w, z, Boundary),
                link(z, f, Crossing),
            ],
            reach,
        )?;
        let t = floor(g.point)?;
        let b = self.junction(
            &[
                link(g, h, Crossing),
                link(h, t, Crossing),
                link(t, g, Crossing),
            ],
            reach,
        )?;
        let c = self.junction(
            &[
                link(g, w, Crossing),
                link(w, z, Boundary),
                link(z, g, Crossing),
            ],
            norm(sub(w.point, g.point)) * 2.,
        )?;
        let (x, y, z) = (&a.sectors, &b.sectors, &c.sectors);
        let paths_new = vec![
            self.cap_path([z[0], z[1]], [ee, ww], Crossing)?,
            self.cap_path([x[1], x[2]], [z[1], z[2]], Boundary)?,
            self.cap_path([x[2], x[0]], [y[2], y[1]], Crossing)?,
            self.cap_path([y[2], y[0]], [z[2], z[0]], Crossing)?,
        ];
        let [ew, wz, zf, ze] = [0, 1, 2, 3].map(|i| EndUse::at(2 * (paths.len() + i), 0));
        Some((
            paths_new,
            vec![
                (rim, vec![u.other(), ew.opposite(), r]),
                (a, vec![a0, wz, zf]),
                (b, vec![b0, zf.other().opposite(), ze]),
                (c, vec![ew, wz.opposite(), ze.opposite()]),
            ],
        ))
    }
}
