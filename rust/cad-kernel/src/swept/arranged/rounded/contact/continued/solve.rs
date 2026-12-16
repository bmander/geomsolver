//! Four fixed-feature equations in space and two pose times.
//! See lean/RoundedContinuation.lean for the two divided systems.
//! The series below evaluate them numerically near coincidence.
//! Validate the original undivided contacts after continuation.
use super::*;
pub(super) type Five = [f64; 5];
pub(super) fn solve<const N: usize>(mut m: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for j in 0..N {
        let p = (j..N).max_by(|&a, &b| m[a][j].abs().total_cmp(&m[b][j].abs()))?;
        m.swap(j, p);
        b.swap(j, p);
        if m[j][j].abs() < 1e-16 {
            return None;
        }
        for i in j + 1..N {
            let f = m[i][j] / m[j][j];
            for k in j + 1..N {
                m[i][k] -= f * m[j][k]
            }
            b[i] -= f * b[j];
        }
    }
    for i in (0..N).rev() {
        for k in i + 1..N {
            b[i] -= m[i][k] * b[k]
        }
        b[i] /= m[i][i];
    }
    b.iter().all(|v| v.is_finite()).then_some(b)
}
impl State {
    pub(super) fn from([x, y, z, t, s]: Five) -> Self {
        Self { x: [x, y, z], t: [t, s] }
    }
    pub(super) fn vec(self) -> Five {
        let [x, y, z] = self.x;
        [x, y, z, self.t[0], self.t[1]]
    }
}
impl Feature {
    pub(super) fn mask(self, p: V) -> V {
        [0, 1, 2].map(|i| if self.sign[i] != 0. { p[i] } else { 0. })
    }
    // On nested supports the higher-rank residual gains the square
    // of one coordinate. Choose its axis intrinsically, in tool space.
    pub(super) fn added(self, other: Self) -> Option<V> {
        let rank = |f: Self| f.sign.iter().filter(|&&x| x != 0.).count();
        let along = |f: Self| Some(f.frame.dir(AXES[f.sign.iter().position(|&x| x == 0.)?]));
        let axis = match (rank(self), rank(other)) {
            (2, 3) => along(self)?,
            (1, 2) => {
                let n = self.frame.dir(self.sign);
                let z = along(other)?;
                if dot(n, z).abs() > 1e-10 {
                    return None;
                }
                unit(cross(n, z))
            }
            _ => return None,
        };
        let origin = other.frame.at(other.anchor);
        (norm(self.mask(sub(self.frame.local(origin), self.anchor))) < 1e-10).then_some(axis)
    }
}
impl Law {
    // Inverse motion q = A^-1 B x. The derivatives are with the
    // observer point held fixed, including when the foot is stationary.
    pub(super) fn rows<const N: usize>(
        &self,
        x: V,
        t: f64,
        k: usize,
        feature: Feature,
    ) -> ([f64; 2], [[f64; N]; 2]) {
        let f = feature.frame;
        let [a, b] = self.screws;
        let pose = self.pose(t);
        let back = pose.inverse();
        let y = back.point(x);
        let q = f.local(y);
        let w = back.velocity(x);
        let v = f.dir_local(w);
        let acc = sub(
            a.at(t).unwrap().inverse().vector(cross(scale(b.axis, b.ratio), b.at(t).unwrap().velocity(x))),
            cross(scale(a.axis, a.ratio), add(scale(w, 2.), a.velocity(y))),
        );
        let d = feature.mask(sub(q, feature.anchor));
        let n = f.dir(d);
        let mut jac = [[0.; N]; 2];
        jac[0][..3].copy_from_slice(&pose.vector(n));
        jac[0][k] = dot(d, v);
        let res = match feature.cap {
            0 => {
                jac[1][..3].copy_from_slice(&add(
                    pose.vector(f.dir(feature.mask(v))),
                    sub(pose.velocity(n), pose.velocity([0.; 3])),
                ));
                jac[1][k] = dot(feature.mask(v), v) + dot(d, f.dir_local(acc));
                jac[0][k]
            }
            end => {
                jac[1][k] = 1.;
                t - self.roll[usize::from(end > 0)]
            }
        };
        ([(dot(d, d) - self.r * self.r) * 0.5, res], jac)
    }
    // Taylor expansion of the fixed-feature squared distance around
    // the midpoint. Evaluate symmetric divided differences directly,
    // including the limit where the two stationary times coincide.
    fn series(&self, x: V, mid: f64, s: Feature) -> [f64; 22] {
        let [a, b] = self.screws;

        let ia = a.at(mid).unwrap().inverse();
        let ob = b.at(mid).unwrap();
        let wa = scale(a.axis, -a.ratio);
        let wb = scale(b.axis, b.ratio);
        const N: usize = 22;
        let mut r = [[0.; 3]; N];
        r[0] = sub(ob.point(x), a.origin);
        r[1] = ob.velocity(x);
        for i in 2..N {
            r[i] = scale(cross(wb, r[i - 1]), 1. / i as f64)
        }
        let mut q = [[0.; 3]; N];
        for i in 0..N {
            let mut v = ia.vector(r[i]);
            for j in 0..N - i {
                q[i + j] = add(q[i + j], v);
                v = scale(cross(wa, v), 1. / (j + 1) as f64);
            }
        }
        for (i, y) in q.iter_mut().enumerate() {
            *y = s.mask(if i == 0 {
                sub(s.frame.local(add(a.origin, *y)), s.anchor)
            } else {
                s.frame.dir_local(*y)
            });
        }
        let mut d = [0.; N];
        d[0] = -self.r * self.r;
        for i in 0..N {
            for j in 0..N - i {
                d[i + j] += dot(q[i], q[j]);
            }
        }
        d
    }
    fn symmetric(&self, p: State, s: Feature) -> [f64; 4] {
        let mid = (p.t[0] + p.t[1]) * 0.5;
        let h = (p.t[1] - p.t[0]) * 0.5;
        let d = self.series(p.x, mid, s);
        let mut y = [0.; 4];
        for i in (0..d.len() / 2).rev() {
            y[0] = y[0] * h * h + d[2 * i];
            y[1] = y[1] * h * h + d[2 * i + 1];
            if i > 0 {
                y[2] = y[2] * h * h + d[2 * i] * i as f64;
                y[3] = y[3] * h * h + d[2 * i + 1] * i as f64;
            }
        }
        y
    }
    // On a rim the moving pose s and the endpoint e share a feature.
    // The third constraint is (D(e)-D(s)-(e-s)D'(s))/(e-s)^2.
    // Its limit at the rim is D''(s)/2.
    fn rim(&self, p: State, pair: [Feature; 2], i: usize) -> [f64; 4] {
        let j = 1 - i;
        let t = p.t[i];
        let end = self.roll[usize::from(pair[j].cap > 0)];
        let d = self.series(p.x, t, pair[i]);
        let q = d[2..].iter().rev().fold(0., |a, &b| a * (end - t) + b);
        [d[0], d[1], q, p.t[j] - end]
    }
    // The higher dimensional normal cone adds one squared
    // coordinate w². Eliminate w/h by stationarity before dividing
    // the difference of distances by h². At h=0 this picks the
    // seam where the lower feature's second derivative vanishes.
    fn birth(&self, p: State, pair: [Feature; 2], i: usize, axis: V) -> [f64; 4] {
        let t = p.t[i];
        let u = p.t[1 - i];
        let h = u - t;
        let d = self.series(p.x, t, pair[i]);
        let back = self.pose(u).inverse();
        let other = pair[1 - i];
        let w = dot(sub(back.point(p.x), other.frame.at(other.anchor)), axis);
        let speed = dot(back.velocity(p.x), axis);
        let mut a = 0.;
        let mut b = 0.;
        for k in (2..d.len()).rev() {
            a = a * h + d[k];
            b = b * h + d[k] * k as f64;
        }
        let ratio = b / (2. * speed);
        [d[0], d[1], w + h * ratio, a + ratio * ratio]
    }
    // Contacts can share a normal at a common pose or at a tube saddle.
    // The ordinary distance rows then agree. Solve for the secant
    // from the common endpoint, dividing out the zero first variation
    // before doing any floating-point subtractions.
    pub(super) fn departure(&self, pair: [Feature; 2], end: State, plane: Five, h: f64) -> Option<State> {
        let supports = pair.map(|f| Feature { cap: 0, ..f });
        if end.t[0] == end.t[1] && supports[0] == supports[1] {
            // The same support needs the higher-order rim or symmetric system.
            return None;
        }
        let rows = [0, 1].map(|i| self.rows::<4>(end.x, end.t[i], 3, supports[i]).1);
        let xyz = |v: [f64; 4]| [v[0], v[1], v[2]];
        let normal = xyz(rows[0][0]);
        if norm(sub(normal, xyz(rows[1][0]))) > 1e-10 * self.r {
            return None;
        }
        let point = |v: Five| State::from(std::array::from_fn(|i| end.vec()[i] + h * v[i]));
        let eval = |v: Five| {
            let p = point(v);
            let dx = [v[0], v[1], v[2]];
            let [[a, sa], [b, sb]] = [0, 1].map(|i| {
                let f = pair[i];
                let t = end.t[i];
                let back = self.pose(t).inverse();
                let project = |x| f.mask(f.frame.dir_local(x));
                let y = project(back.vector(dx));
                if f.cap != 0 {
                    return [dot(y, y), v[3 + i]];
                }
                // D(x+h dx,t+h s) = 2h n·dx + h² Q. The first
                // time coefficient is quadratic in the spatial point.
                let s = v[3 + i];
                let dy = project(sub(back.velocity(dx), back.velocity([0.; 3])));
                let slope = 2. * (dot(xyz(rows[i][1]), dx) + h * dot(y, dy));
                let d = self.series(p.x, t, f);
                let mut q = 0.;
                let mut r = 0.;
                for j in (2..d.len()).rev() {
                    q = q * (h * s) + d[j];
                    r = r * (h * s) + d[j] * j as f64;
                }
                [dot(y, y) + s * (slope + s * q), slope + s * r]
            });
            let section = v.iter().zip(plane).map(|(x, y)| x * y).sum::<f64>();
            [2. * dot(normal, dx) + h * a, sa, a - b, sb, section - 1.]
        };
        let mut v = plane;
        for _ in 0..12 {
            let residual = eval(v);
            if residual.iter().all(|x| x.abs() < 1e-12) {
                return Some(point(v));
            }
            let mut m = [[0.; 5]; 5];
            for j in 0..5 {
                let [a, b] = [-1e-5, 1e-5].map(|k| {
                    let mut z = v;
                    z[j] += k;
                    eval(z)
                });
                for i in 0..5 {
                    m[i][j] = (b[i] - a[i]) / 2e-5;
                }
            }
            let step = solve(m, residual)?;
            v = delta(v, step);
        }
        None
    }
    pub(super) fn correct(&self, pair: [Feature; 2], center: Five, plane: Five) -> Option<State> {
        let mut v = center;
        for _ in 0..25 {
            let p = State::from(v);
            if !p.t.iter().all(|t| self.screws.iter().all(|s| (s.ratio * t).is_finite())) {
                return None;
            }
            let mut m = [[0.; 5]; 5];
            let mut r = [0.; 5];
            let birth = if (center[3] - center[4]).abs() < 0.012 && pair.iter().all(|k| k.cap == 0) {
                (0..2).find_map(|i| Some((i, pair[i].added(pair[1 - i])?)))
            } else {
                None
            };
            let rim = (0..2).find(|&i| {
                pair[i].cap == 0
                    && pair[1 - i].cap != 0
                    && pair[i] == Feature { cap: 0, ..pair[1 - i] }
                    && (center[3] - center[4]).abs() * self.screws.iter().map(|s| s.ratio.abs()).sum::<f64>()
                        < 0.25
            });
            if pair[0] == pair[1] || birth.is_some() || rim.is_some() {
                let eval = |v| {
                    if let Some(i) = rim {
                        self.rim(State::from(v), pair, i)
                    } else {
                        match birth {
                            None => self.symmetric(State::from(v), pair[0]),
                            Some((i, j)) => self.birth(State::from(v), pair, i, j),
                        }
                    }
                };
                r[..4].copy_from_slice(&eval(v));
                for j in 0..5 {
                    let k = 1e-5;
                    let [a, b] = [-k, k].map(|d| {
                        let mut z = v;
                        z[j] += d;
                        eval(z)
                    });
                    for i in 0..4 {
                        m[i][j] = (b[i] - a[i]) / (2. * k)
                    }
                }
            } else {
                for i in 0..2 {
                    let (a, b) = self.rows(p.x, p.t[i], 3 + i, pair[i]);
                    r[2 * i..2 * i + 2].copy_from_slice(&a);
                    m[2 * i..2 * i + 2].copy_from_slice(&b);
                }
            }
            m[4] = plane;
            for i in 0..5 {
                r[4] += (v[i] - center[i]) * plane[i]
            }
            if r.iter().all(|x| x.abs() < 2e-15) {
                return Some(p);
            }
            let d = solve(m, r)?;
            for i in 0..5 {
                v[i] -= d[i]
            }
            if d.iter().all(|z| z.abs() < 1e-10) {
                return Some(State::from(v));
            }
        }
        None
    }
}
pub(super) fn delta(a: Five, b: Five) -> Five {
    std::array::from_fn(|i| a[i] - b[i])
}
pub(super) fn len(x: Five) -> f64 {
    x.iter().map(|v| v * v).sum::<f64>().sqrt()
}
impl Law {
    pub(super) fn tangent(&self, pair: [Feature; 2], p: State, dir: Five) -> Option<Five> {
        let mut m = [[0.; 5]; 5];
        for i in 0..2 {
            let (_, b) = self.rows(p.x, p.t[i], 3 + i, pair[i]);
            m[2 * i..2 * i + 2].copy_from_slice(&b);
        }
        // Both ends of a trim can occur where the moving contact coincides
        // with its own cap. The two distance rows then agree. Use the
        // derivative of the divided rim equation for the predictor too.
        if p.t[0] == p.t[1] {
            let t = p.t[0];
            for i in 0..2 {
                let j = 1 - i;
                let f = pair[i];
                if f.cap == 0 && pair[j].cap != 0 && f == (Feature { cap: 0, ..pair[j] }) {
                    // Q = D₂(t) + (e-t)D₃(t) + ... . D₂ is quadratic
                    // in space, so a centred unit difference is exact.
                    let mut row = [0.; 5];
                    for (k, axis) in AXES.into_iter().enumerate() {
                        let [a, b] = [add(p.x, axis), sub(p.x, axis)].map(|x| self.series(x, t, f)[2]);
                        row[k] = (a - b) * 0.5;
                    }
                    row[3 + i] = 2. * self.series(p.x, t, f)[3];
                    m[2 * j] = row;
                }
            }
        }
        m[4] = dir;
        let d = solve(m, [0., 0., 0., 0., 1.])?;
        Some(d.map(|x| x / len(d)))
    }
    pub(super) fn step(&self, pair: [Feature; 2], p: State, dir: Five, h: f64) -> Option<(State, Five)> {
        let tangent = self.tangent(pair, p, dir)?;
        let v = p.vec();
        let q = self.correct(pair, std::array::from_fn(|i| v[i] + h * tangent[i]), tangent)?;
        (len(delta(q.vec(), v)) < 1.1 * h).then_some((q, tangent))
    }
}
