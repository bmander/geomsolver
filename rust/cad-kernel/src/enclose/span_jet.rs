//! One smooth tensor span. Differentiate before blending across the
//! other parameter, so a narrow span doesn't amplify its uncertainty.
use super::*;

type H = [Iv; 4];

fn row(p: usize, knots: &[f64], s: usize, c: &[H], t: Iv) -> [H; 3] {
    let d = differences(p, knots, s, c);
    let dd = if p == 1 {
        [Iv::point(0.); 4]
    } else {
        let dd = differences(p - 1, &knots[1..], s - 1, &d);
        deboor(p - 2, &knots[2..], s - 2, &dd, t)
    };
    [
        deboor(p, knots, s, c, t),
        deboor(p - 1, &knots[1..], s - 1, &d, t),
        dd,
    ]
}

impl Net {
    /// Point, u, v, uu, uv, vv, with the short axis evaluated first.
    /// Only for boxes strictly interior to both polynomial pieces.
    pub(crate) fn span_jet(&self, x: [[f64; 2]; 2], first: usize) -> Option<[I3; 6]> {
        self.piece_jet(x, first, None)
    }

    /// Keep an explicit polynomial piece on the first axis, including
    /// its boundary. The evaluation parameter itself stays at the knot.
    pub(crate) fn piece_jet(
        &self,
        x: [[f64; 2]; 2],
        first: usize,
        fixed_span: Option<usize>,
    ) -> Option<[I3; 6]> {
        let mut spans = [None; 2];
        spans[first] = fixed_span;
        self.chart_jet(x, first, spans)
    }

    /// Closed pieces in both directions, including a clamped boundary.
    pub(crate) fn chart_jet(
        &self,
        x: [[f64; 2]; 2],
        first: usize,
        spans: [Option<usize>; 2],
    ) -> Option<[I3; 6]> {
        let axes = [
            (self.du, &self.uknots, self.poles.len()),
            (self.dv, &self.vknots, self.poles[0].len()),
        ];
        let piece = |k: usize| {
            let (p, knots, n) = axes[k];
            let [l, h] = x[k];
            if let Some(s) = spans[k] {
                return (p <= s
                    && s < n
                    && knots[s] < knots[s + 1]
                    && knots[s] <= l
                    && l <= h
                    && h <= knots[s + 1])
                    .then_some((p, knots, s, Iv::new(l, h)));
            }
            let s = span(p, knots, n, l);
            (knots[s] < l && l <= h && h < knots[s + 1]).then_some((p, knots, s, Iv::new(l, h)))
        };
        let (p, uk, s, u) = piece(first)?;
        let (q, vk, r, v) = piece(1 - first)?;
        let index = |i: usize, j: usize| if first == 0 { (i, j) } else { (j, i) };
        let pole = |i, j| {
            let (a, b) = index(i, j);
            (
                c3(self.poles[a][b]),
                Iv::point(self.weights.as_ref().map_or(1., |w| w[a][b])),
            )
        };
        let origin = pole(s - p, r - q).0;
        let mut rows = [[[Iv::ANY; 4]; MAX_DEGREE + 1]; 3];
        for j in 0..=q {
            // Compute (W(P-O), W) relative to the first pole of
            // *this row*. Restore its weight only for order zero.
            let (base, w0) = pole(s - p, r - q + j);
            let mut c = [[Iv::ANY; 4]; MAX_DEGREE + 1];
            for (i, h) in c[..=p].iter_mut().enumerate() {
                let (pt, w) = pole(s - p + i, r - q + j);
                let [a, b, c] = scale3(sub3(pt, base), w);
                *h = [a, b, c, w - w0];
            }
            let mut h = row(p, uk, s, &c, u);
            h[0][3] = h[0][3] + w0;
            for (dst, [a, b, c, w]) in rows.iter_mut().zip(h) {
                let [a, b, c] = add3([a, b, c], scale3(sub3(base, origin), w));
                dst[j] = [a, b, c, w];
            }
        }
        let [h, b, bb] = row(q, vk, r, &rows[0], v);
        let [a, ab, _] = row(q, vk, r, &rows[1], v);
        let aa = deboor(q, vk, r, &rows[2], v);
        if h[3].lo() <= 0. {
            return None;
        }
        let xyz = |h: H| [h[0], h[1], h[2]];
        let divide = |x: I3| x.map(|z| z / h[3]);
        let at = divide(xyz(h));
        let numerator = |d: H| sub3(xyz(d), scale3(at, d[3]));
        let (du, dv) = (divide(numerator(a)), divide(numerator(b)));
        let second = |dd: H, da: I3, db: I3, wa: Iv, wb: Iv| {
            divide(sub3(numerator(dd), add3(scale3(da, wb), scale3(db, wa))))
        };
        let uu = second(aa, du, du, a[3], a[3]);
        let uv = second(ab, du, dv, a[3], b[3]);
        let vv = second(bb, dv, dv, b[3], b[3]);
        let point = add3(origin, at);
        Some(if first == 0 {
            [point, du, dv, uu, uv, vv]
        } else {
            [point, dv, du, vv, uv, uu]
        })
    }
}
