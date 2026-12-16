//! Regular charts of the moving surfaces and transverse intersections.
//! Parameterise by orthogonal projection to a fixed tangent plane.
//! Solving back on the original generator keeps its (u,v,t) witness.
use super::*;

/// A local analytical chart. May end at a fold, trim or projection singularity.
pub struct Patch<'e, 'a> {
    env: &'e Envelope<'a>,
    base: Hit,
    frame: [V; 2],
}

/// Value and exact first partials of a regular chart.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub hit: Hit,
    pub du: V,
    pub dv: V,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SeamKind {
    /// Two regular generators intersect at different times.
    Crossing,
    /// Smooth contact reaches the trim of its source face.
    Tangent,
    /// Two contacts agree along a smooth source edge.
    Smooth,
    /// A contact reaches the initial or final pose.
    Cap,
    /// An original edge at an endpoint, or a moving source vertex.
    Boundary,
}

/// Both parameter-space witnesses of one transverse intersection.
#[derive(Clone, Copy, Debug)]
pub struct Seam {
    pub kind: SeamKind,
    pub sides: [Hit; 2],
    pub point: V,
    pub tangent: V,
}

impl Patch<'_, '_> {
    /// Local coordinates in model units. Returns None outside the
    /// source domain, where the branch is hidden or if the lift fails.
    pub fn eval(&self, [u, v]: [f64; 2]) -> Result<Option<Sample>, KernelError> {
        let [x, y] = self.frame;
        let p = add(self.base.point, add(scale(x, u), scale(y, v)));
        let d = self.base.normal;
        let Some(hit) = self.env.lift(self.base, p, d) else {
            return Ok(None);
        };
        // Global clipping must also distinguish multiple contacts of
        // the same face at different times.
        if !self.env.section(p, d)?.iter().any(|q| {
            q.generator == hit.generator
                && norm(sub(q.point, hit.point)) < self.env.tol * 1000.
                && (q.args[2] - hit.args[2]).abs() < 1e-7
        }) {
            return Ok(None);
        }
        let partial = |axis| sub(axis, scale(d, dot(axis, hit.normal) / dot(d, hit.normal)));
        Ok(Some(Sample {
            hit,
            du: partial(x),
            dv: partial(y),
        }))
    }
}

impl<'a> Envelope<'a> {
    /// Make a surface chart around a regular boundary point of this sweep.
    pub fn patch(&self, base: Hit) -> Patch<'_, 'a> {
        let (x, y) = across(base.normal);
        Patch {
            env: self,
            base,
            frame: [x, y],
        }
    }

    fn lift(&self, base: Hit, p: V, d: V) -> Option<Hit> {
        let seed = index::Seed::local(self, base.generator)?;
        if !(0..3)
            .all(|k| base.args[k].is_finite() && (seed.lo[k]..=seed.hi[k]).contains(&base.args[k]))
        {
            return None;
        }
        let q = self.solve(&seed, Line::new(p, d)?, base.args)?;
        (dot(q.normal, d) > 1e-6 && dot(q.normal, base.normal) > 0.).then_some(q)
    }

    /// Find the visible intersection of two nearby regular sheets in
    /// the plane through 'p' perpendicular to their initial tangent.
    /// A failed correction, tangency or hidden intersection yields None.
    pub fn intersect(&self, mut sides: [Hit; 2], p: V) -> Result<Option<Seam>, KernelError> {
        use Generator::{Edge, End, Start};
        // Two faces at one endpoint can only meet along their
        // inherited source boundary. They have no independent visit.
        let pair = sides.map(|q| q.generator);
        if matches!(pair, [Start(_), Start(_)] | [End(_), End(_)]) {
            return Ok(None);
        }
        let [a, b] = sides.map(|s| s.normal);
        let Some(axis) = normalised(cross(a, b)) else {
            return Ok(None);
        };
        let mut x = p;
        for _ in 0..14 {
            // Intersect the two tangent planes and the fixed section
            // plane. A new lift updates each of the two normals.
            let [a, b] = sides.map(|s| s.normal);
            let t = cross(a, b);
            let det = dot(t, axis);
            if det < 1e-6 {
                return Ok(None);
            }
            let delta = scale(
                add(
                    scale(cross(b, axis), dot(a, sub(sides[0].point, x))),
                    scale(cross(axis, a), dot(b, sub(sides[1].point, x))),
                ),
                1. / det,
            );
            x = add(x, delta);
            for side in &mut sides {
                let Some(q) = self.lift(*side, x, side.normal) else {
                    return Ok(None);
                };
                *side = q;
            }
            if sides.iter().all(|s| norm(sub(s.point, x)) < self.tol * 8.) {
                // At equal time the inverse motion is injective. A
                // coedge on its own cap, or the vertex common to two
                // edge charts, already has an inherited boundary.
                // Keep independent returns of the same pair.
                if (sides[0].args[2] - sides[1].args[2]).abs()
                    <= 1e-11 * (self.span[1] - self.span[0])
                {
                    match pair {
                        [Start(f) | End(f), Edge(e)] | [Edge(e), Start(f) | End(f)]
                            if self
                                .tool
                                .edge_uses(self.edges[e])
                                .iter()
                                .any(|s| s.face.index() == f) =>
                        {
                            return Ok(None);
                        }
                        [Edge(i), Edge(j)] if i != j => {
                            let edges = [i, j].map(|k| self.tool.edge(self.edges[k]));
                            if edges[0].v.iter().any(|v| {
                                edges.iter().zip(sides).all(|(edge, h)| {
                                    edge.v.iter().zip(edge.t).any(|(w, u)| {
                                        w == v
                                            && (h.args[0] - u).abs()
                                                <= 1e-10 * (edge.t[1] - edge.t[0])
                                    })
                                })
                            }) {
                                return Ok(None);
                            }
                        }
                        _ => {}
                    }
                }
                let [l, r] = sides.map(|s| s.normal);
                let d = add(l, r);
                if !self
                    .probe(x, d, axis)?
                    .iter()
                    .any(|h| h.distance.abs() < self.tol * 1000. && dot(h.normal, d) > 0.)
                {
                    return Ok(None);
                }
                let tangent = cross(l, r);
                if dot(tangent, axis) < 1e-6 {
                    return Ok(None);
                }
                return Ok(Some(Seam {
                    kind: SeamKind::Crossing,
                    sides,
                    point: x,
                    tangent: unit(tangent),
                }));
            }
        }
        Ok(None)
    }

    /// Continue by a signed distance along the current tangent, then
    /// correct in its normal plane. Reject an apparent branch jump.
    pub fn advance(&self, s: Seam, step: f64) -> Result<Option<Seam>, KernelError> {
        let p = add(s.point, scale(s.tangent, step));
        let [a, b] = s.sides;
        let next = match s.kind {
            SeamKind::Cap => self.cap_contact(a, p)?,
            SeamKind::Smooth => self.smooth([a, b], p)?,
            SeamKind::Tangent => self.join(a, b, p)?,
            SeamKind::Boundary => self.boundary([a, b], p)?,
            SeamKind::Crossing => self.intersect([a, b], p)?,
        };
        Ok(next.filter(|q| {
            dot(q.tangent, s.tangent) > 0.8
                && norm(sub(q.point, p)) <= step.abs() * 0.5 + self.tol * 16.
        }))
    }
}
