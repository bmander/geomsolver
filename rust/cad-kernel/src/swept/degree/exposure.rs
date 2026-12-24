//! Index-independent exposure at a continued smooth edge.
//! See lean/ExposureBall.lean for the shared clearance budget.
use super::*;
use crate::query::{Located, Place};
use crate::swept::member::Depth;

impl Envelope<'_> {
    // Lift a transverse station directly from both material contacts.
    // A failure to find one lift does not establish the other's visibility.
    fn exclusive_lift(&self, s: Seam, p: V, d: V) -> Option<(usize, Hit)> {
        let line = Line::new(p, d)?;
        let mut found = None;
        for (i, h) in s.sides.into_iter().enumerate() {
            let seed = index::Seed::local(self, h.generator)?;
            let Some(q) = self.solve(&seed, line, h.args) else {
                continue;
            };
            if found.is_some()
                || q.distance.abs() > self.source_threshold()
                || dot(q.normal, h.normal) <= 0.999
                || (q.args[2] - h.args[2]).abs() >= 1e-3 * (self.span[1] - self.span[0])
                || !(self.contact_theta(q)? > 0.)
            {
                return None;
            }
            found = Some((i, q));
        }
        found
    }

    // Require a strict interior pose on the original B-rep and an
    // exterior point clear of every pose. The same ball supports the
    // three outer points, even when the nearest feature changes.
    pub(super) fn exposed_order(&self, s: Seam) -> Option<usize> {
        self.transverse_order(s, &[8., 16., 32.])
    }

    pub(super) fn transverse_order(&self, s: Seam, widths: &[f64]) -> Option<usize> {
        if s.kind != SeamKind::Smooth || s.sides[0].generator == s.sides[1].generator {
            return None;
        }
        let [a, b] = s.sides;
        let d = normalised(add(a.normal, b.normal))?;
        let w = normalised(cross(d, s.tangent))?;
        let e = self.source_threshold();
        // Trim containment near a grazing coedge can be ambiguous.
        // Widen only the transverse section, never the error budget.
        // Stop at the first distinct pair, before testing clearance.
        let (i, left, right, height) = widths.iter().copied().find_map(|k| {
            let offset = scale(w, k * e);
            let (i, left) = self.exclusive_lift(s, sub(s.point, offset), d)?;
            let (j, right) = self.exclusive_lift(s, add(s.point, offset), d)?;
            (i != j).then_some((i, left, right, k * k * e))
        })?;
        let source = self
            .theta_source
            .get_or_init(|| Located::new(self.tool, e * 0.001));
        let centre = add(s.point, scale(d, height));
        let step = scale(d, 4. * e);
        let radius = height - 2. * e;
        for (p, t) in [
            (s.point, a.args[2]),
            (left.point, left.args[2]),
            (right.point, right.args[2]),
        ] {
            if !(norm(sub(add(p, step), centre)) + e <= radius) {
                return None;
            }
            let inside = self.pose(t)?.inverse().point(sub(p, step));
            if !(source.signed_near(inside, 8. * e)? < -e
                && source.solid_place(inside) == Place::In)
            {
                return None;
            }
        }
        Depth::default()
            .clears(source, self.path, self.span, centre, radius, a.args[2])
            .then_some(i)
    }
}
