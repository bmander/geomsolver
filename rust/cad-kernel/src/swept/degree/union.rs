use super::*;
type Star = (Junction, Vec<EndUse>);
fn match_star(
    a: &Star,
    b: &Star,
    left: &[Vec<Seam>],
    right: &[Vec<Seam>],
    tol: f64,
) -> Option<Vec<(EndUse, EndUse)>> {
    let n = a.1.len();
    if n != b.1.len() || norm(sub(a.0.point, b.0.point)) > tol {
        return None;
    }
    // Check the entire cyclic word in either orientation. Reverse both the
    // order of the sectors and the material side on each incident trace.
    let mut found = None;
    for reverse in [false, true] {
        for offset in 0..n {
            let mut joins = vec![];
            for (k, &u) in a.1.iter().enumerate() {
                let v = if reverse {
                    b.1[(offset + n - k) % n].other()
                } else {
                    b.1[(offset + k) % n]
                };
                let x = end_seam(left, u);
                let y = end_seam(right, v);
                if x.kind != y.kind
                    || x.sides.iter().zip(y.sides).any(|(h, q)| {
                        h.generator != q.generator
                            || lag(h.args[2], q.args[2]).abs() > 1e-6
                            || dot(h.normal, q.normal) < 0.95
                    })
                {
                    break;
                }
                let away = |p: &[Vec<Seam>], u: EndUse| {
                    let r = &p[u.arc];
                    normalised(if u.last {
                        sub(r[r.len() - 2].point, r.last().unwrap().point)
                    } else {
                        sub(r[1].point, r[0].point)
                    })
                };
                if dot(away(left, u)?, away(right, v)?) < 0.5 {
                    break;
                }
                joins.push((u, v));
            }
            if joins.len() == n {
                if found.is_some() {
                    return None;
                }
                found = Some(joins);
            }
        }
    }
    found
}
impl Envelope<'_> {
    /// Reconcile two clipped tracings of the same envelope. Identify
    /// complete compatible stars, never individual nearest endpoints.
    /// Between those stars switch whole connected components only when
    /// the number of unresolved ends strictly decreases (TrimExchange).
    pub fn reconcile(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        a: Network,
        right: &[Vec<Seam>],
        b: &Network,
    ) -> Result<Network, KernelError> {
        a.check_tracing(paths)?;
        b.check_tracing(right)?;
        let base = paths.len();
        let mut graph = vec![vec![]; base + right.len()];
        let mut paired = vec![None; 2 * base];
        let mut used = vec![false; b.vertices.len()];
        let mut ia: Vec<_> = (0..b.vertices.len()).collect();
        ia.sort_by(|&i, &j| b.vertices[i].0.point[0].total_cmp(&b.vertices[j].0.point[0]));
        let tol = self.source_threshold();

        for star in &a.vertices {
            let x = star.0.point[0];
            let lo = ia.partition_point(|&j| b.vertices[j].0.point[0] < x - tol);
            let hi = ia.partition_point(|&j| b.vertices[j].0.point[0] <= x + tol);
            let mut choices = ia[lo..hi]
                .iter()
                .filter_map(|&i| Some((i, match_star(star, &b.vertices[i], paths, right, tol)?)));
            if let Some((i, links)) = choices.next() {
                if choices.next().is_none() && !used[i] {
                    used[i] = true;

                    for (u, v) in links {
                        paired[u.end()] = Some(v);
                        graph[u.arc].push(base + v.arc);
                        graph[base + v.arc].push(u.arc);
                    }
                    continue;
                }
            }
            for u in &star.1 {
                let k = star.1[0].arc;
                graph[k].push(u.arc);
                graph[u.arc].push(k)
            }
        }
        for (i, (_, fan)) in b.vertices.iter().enumerate() {
            if used[i] {
                continue;
            }
            for u in fan {
                let k = base + fan[0].arc;
                graph[k].push(base + u.arc);
                graph[base + u.arc].push(k)
            }
        }
        // One graph node per path. At an unmatched vertex all its
        // arcs stay together. At an anchor, link each old port to its
        // alternative. No mixed cut can leave an anchor port unfilled.
        let mut visited = vec![false; graph.len()];
        let mut swap = vec![false; graph.len()];
        let mut gain = 0;
        for root in 0..base {
            if visited[root] || a.ends[root].iter().all(Option::is_some) {
                continue;
            }
            let mut component = vec![root];
            visited[root] = true;
            let mut i = 0;
            let mut missing = [0, 0];
            let mut mixed = false;
            while i < component.len() {
                let k = component[i];
                i += 1;
                let side = usize::from(k >= base);
                mixed |= side == 1;
                let ends = if k < base {
                    a.ends[k]
                } else {
                    b.ends[k - base]
                };
                missing[side] += ends.iter().filter(|e| e.is_none()).count();
                for &j in &graph[k] {
                    if !visited[j] {
                        visited[j] = true;
                        component.push(j);
                    }
                }
            }
            if mixed && missing[0] > missing[1] {
                gain += missing[0] - missing[1];
                for k in component {
                    swap[k] = true;
                }
            }
        }

        if gain == 0 {
            return Ok(a);
        }
        let mut v = vec![];
        let mut remap = vec![0; graph.len()];
        for (k, p) in paths.iter().chain(right).enumerate() {
            if swap[k] == (k >= base) {
                remap[k] = v.len();
                v.push(p.clone());
            }
        }
        let mut vertices = Vec::new();
        for (j, fan) in &a.vertices {
            if swap[fan[0].arc] && paired[fan[0].end()].is_none() {
                continue;
            }
            let next = fan
                .iter()
                .map(|&u| {
                    if swap[u.arc] {
                        let w = paired[u.end()].unwrap();
                        EndUse {
                            arc: remap[w.arc + base],
                            ..w
                        }
                    } else {
                        EndUse {
                            arc: remap[u.arc],
                            ..u
                        }
                    }
                })
                .collect();
            vertices.push((j.clone(), next));
        }
        for (i, (j, fan)) in b.vertices.iter().enumerate() {
            if used[i] || !swap[base + fan[0].arc] {
                continue;
            }
            vertices.push((
                j.clone(),
                fan.iter()
                    .map(|&u| EndUse {
                        arc: remap[base + u.arc],
                        ..u
                    })
                    .collect(),
            ));
        }
        let Ok(result) = Network::assemble(&v, vertices) else {
            return Ok(a);
        };
        result.clipped(&v)?;
        *paths = v;
        Ok(result)
    }
}
