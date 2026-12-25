//! A regular contact graph along an isoparametric edge. See
//! lean/SmoothSpan.lean. All sign checks include both ends of a piece.
use super::*;
use crate::nurbs::{span, Net};

struct Strip<'a> {
    path: &'a dyn Path,
    net: &'a Net,
    free: usize,
    fixed: f64,
    direction: V,
}

impl Strip<'_> {
    // G, dG/ds, dG/dt, dH/ds along G=0. Differentiate on a
    // specified polynomial piece even at an internal knot.
    fn jet(&self, s: Span, t: Span) -> Option<[Iv; 4]> {
        let k = self.free;
        let mut x = [[self.fixed; 2]; 2];
        x[k] = s;
        let n = self.net;
        let spans = [
            (n.du, &n.uknots, n.poles.len()),
            (n.dv, &n.vknots, n.poles[0].len()),
        ];
        let pieces = std::array::from_fn(|i| {
            let (p, knots, count) = spans[i];
            Some(span(p, knots, count, x[i][0]))
        });
        let [at, a, b, aa, ab, bb] = n.chart_jet(x, k, pieces)?;
        let source = Source {
            at,
            d: [a, b],
            proved: true,
        };
        let m = Pose::from(self.path.motion_jet(iv(t).0?)?);
        let vel = m.velocity(at);
        let g = dot3(matrix(m.r, cross3(a, b)), vel);
        let d = m.contact_gradient(&source, [aa, ab, bb]);
        let tangent = add3(matrix(m.r, source.d[k]), scale3(vel, -d[k] / d[2]));
        Some([g, d[k], d[2], dot3(c3(self.direction), tangent)])
    }

    fn cover(&self, s: Span, t: Span, signs: [f64; 2], fuel: &mut usize, depth: u8) -> Option<()> {
        *fuel = fuel.checked_sub(1)?;
        let [_, gs, gt, dh] = self.jet(s, t)?;
        let oriented = [gs, gt, dh]
            .into_iter()
            .zip([signs[0], signs[1], 1.])
            .map(|(v, d)| v * Iv::point(d));
        if oriented.clone().all(|v| v.lo() > 0.) {
            return Some(());
        }
        if depth == 0 || oriented.into_iter().any(|v| v.hi() <= 0.) {
            return None;
        }
        let [a, b] = s;
        let c = a + (b - a) * 0.5;
        (a < c && c < b).then_some(())?;
        self.cover([a, c], t, signs, fuel, depth - 1)?;
        self.cover([c, b], t, signs, fuel, depth - 1)
    }

    fn graph(&self, cuts: &[f64], t: Span, rising: bool) -> Option<()> {
        let [l, h] = t;
        let (a, b) = (*cuts.first()?, *cuts.last()?);
        let [start, end] = if rising { [a, b] } else { [b, a] };
        let low = self.jet([start; 2], [l; 2])?[0];
        let high = self.jet([end; 2], [h; 2])?[0];
        let dt = if low.hi() < 0. && high.lo() > 0. {
            1.
        } else if low.lo() > 0. && high.hi() < 0. {
            -1.
        } else {
            return None;
        };
        let mut fuel = 16384;
        for x in cuts.windows(2) {
            self.cover(
                [x[0], x[1]],
                t,
                [if rising { -dt } else { dt }, dt],
                &mut fuel,
                24,
            )?;
        }
        Some(())
    }
}

impl Envelope<'_> {
    pub(in crate::swept::degree) fn smooth_graph(
        &self,
        net: &Net,
        free: usize,
        fixed: f64,
        cuts: &[f64],
        time: Span,
        direction: V,
    ) -> Option<Span> {
        let Trajectory::General(path) = self.path else {
            return None;
        };
        let [a, b] = time;
        let margin = (a - b).abs() * 0.125;
        let t = [a.min(b) - margin, a.max(b) + margin];
        (self.span[0] <= t[0] && t[0] < t[1] && t[1] <= self.span[1]).then_some(())?;
        Strip {
            path: path.as_ref(),
            net,
            free,
            fixed,
            direction,
        }
        .graph(cuts, t, a < b)?;
        Some(t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // (s,v,s²/2) with one knot inserted, translated by
    // (t,0,t²/2). The contact equation is G=t-s.
    fn parabola() -> Net {
        let row = |x, z| vec![[x, 0., z], [x, 1., z]];
        Net::of(
            2,
            1,
            vec![0., 0., 0., 0.5, 1., 1., 1.],
            vec![0., 0., 1., 1.],
            vec![row(0., 0.), row(0.25, 0.), row(0.75, 0.25), row(1., 0.5)],
            None,
        )
    }

    #[test]
    fn follows_only_a_bracketed_forward_graph_across_a_knot() {
        let net = parabola();
        let Trajectory::General(path) = Trajectory::bezier_tumble(
            [0.; 3],
            [
                [0.; 3],
                [1. / 3., 0., 0.],
                [2. / 3., 0., 1. / 6.],
                [1., 0., 0.5],
            ],
            [0.; 3],
        )
        .unwrap() else {
            panic!()
        };
        let mut strip = Strip {
            path: path.as_ref(),
            net: &net,
            free: 0,
            fixed: 1.,
            direction: [1., 0., 0.],
        };
        let cuts = [0.25, 0.5, 0.75];
        assert!(strip.graph(&cuts, [0.2, 0.8], true).is_some());
        assert!(strip.graph(&cuts, [0.3, 0.8], true).is_none());
        assert!(strip.graph(&cuts, [0.2, 0.8], false).is_none());
        assert!(strip.graph(&[0.25, 0.75], [0.2, 0.8], true).is_none());
        strip.direction = [-1., 0., 0.];
        assert!(strip.graph(&cuts, [0.2, 0.8], true).is_none());
    }
}
