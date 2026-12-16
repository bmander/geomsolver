//! Constant-rate turns in world X,Y,Z order, with a cubic Bézier pivot.
//! Keep the product of rotations. A spline through sampled poses changes
//! both the instantaneous contact and its folds.
use super::{Interval as I,IntervalError as Error,Motion,Path,Stretch,Trajectory,V3};
use crate::util::interval::Iv;
use crate::KernelError;
use std::sync::Arc;

#[derive(Debug)]
struct Tumble { pivot: V3, controls: [V3;4], rates: V3 }

impl Trajectory {
    /// Carry `pivot` along a cubic Bézier curve, rotating about it by
    /// `rates * t` radians around the fixed X, Y and Z directions, in
    /// that order. The curve's parameter is t (normally 0 to 1).
    pub fn bezier_tumble(pivot: V3,controls: [V3;4],rates: V3) -> Result<Self,KernelError> {
        if !pivot.iter().chain(controls.iter().flatten()).chain(&rates).all(|x| x.is_finite()) {
            return Err(KernelError::failed("nonfinite tumble parameters"))
        }
        Ok(Self::General(Arc::new(Tumble {pivot,controls,rates})))
    }
}

fn length(v: [I;3]) -> Result<I,Error> {
    let s = v[0].square()?.add(v[1].square()?)?.add(v[2].square()?)?;
    I::new(0.,s.bounds()[1])?.sqrt()
}

impl Tumble {
    // Restricted Bézier control hulls of c, c', c'' and c'''.
    // The j-th control is the blossom at (a,...,a,b,...,b) with j b's.
    fn hulls(&self,[a,b]: [f64;2]) -> Result<[[I;3];4],Error> {
        let mut hull = [[I::ZERO;3];4];
        for k in 0..3 {
            let [x,y,z,w] = self.controls.map(|p| I::point(p[k]));
            let mut net = [x?,y?,z?,w?];
            for (order,row) in hull.iter_mut().enumerate() {
                let n = 3-order;
                let (mut lo,mut hi) = (f64::INFINITY,f64::NEG_INFINITY);
                for j in 0..=n {
                    let mut q = net;
                    for d in 0..n {
                        let t = I::point(if d < j { b } else { a })?;
                        for i in 0..n-d {
                            q[i] = q[i].add(t.mul(q[i+1].sub(q[i])?)?)?;
                        }
                    }
                    let [l,h] = q[0].bounds();
                    lo = lo.min(l);
                    hi = hi.max(h);
                }
                row[k] = I::new(lo,hi)?;
                for i in 0..n {
                    net[i] = I::point(n as f64)?.mul(net[i+1].sub(net[i])?)?;
                }
            }
        }
        Ok(hull)
    }

    fn spin(&self) -> Result<I,Error> {
        self.rates.iter().try_fold(I::ZERO,|s,r| s.add(I::point(r.abs())?))
    }
}

// Coordinate rotations have just two nonzero entries in each
// moving row. Apply the same two products as Motion::then, including
// the diagonal entry of the fixed axis and the product rule.
#[derive(Clone, Copy)]
struct Turn {
    s: f64,
    c: f64,
    axis: f64,
}
impl Turn {
    #[inline]
    fn new(angle: f64) -> Self {
        let (s, c) = crate::util::fmath::sin_cos(angle);
        Self {
            s,
            c,
            axis: c + (1. - c),
        }
    }
    #[inline]
    fn apply(self, i: usize, v: V3) -> V3 {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        let mut result = v;
        result[i] = self.axis * v[i];
        result[j] = self.c * v[j] - self.s * v[k];
        result[k] = self.s * v[j] + self.c * v[k];
        result
    }
    #[inline]
    fn advance(self, i: usize, rate: f64, v: V3, d: V3) -> (V3, V3) {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        let (s, c) = (rate * self.s, rate * self.c);
        let mut dd = self.apply(i, d);
        dd[j] += -s * v[j] - c * v[k];
        dd[k] += c * v[j] - s * v[k];
        (self.apply(i, v), dd)
    }
}

impl Path for Tumble {
    fn at(&self, t: f64) -> Result<Motion, KernelError> {
        let s = 1. - t;
        let combine = |w: [f64; 4]| -> V3 {
            std::array::from_fn(|k| (0..4).map(|i| w[i] * self.controls[i][k]).sum())
        };
        let c = combine([s * s * s, 3. * s * s * t, 3. * s * t * t, t * t * t]);
        let dc = combine([
            -3. * s * s,
            3. * s * (s - 2. * t),
            3. * t * (2. * s - t),
            3. * t * t,
        ]);
        let mut cols = [
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            self.pivot.map(|x| -x),
        ];
        let mut rates = [[0.; 3]; 4];
        for (i, rate) in self.rates.into_iter().enumerate() {
            let angle = rate * t;
            if !angle.is_finite() {
                return Err(super::read(super::Error::NonFinite, t));
            }
            let turn = Turn::new(angle);
            for j in 0..4 {
                (cols[j], rates[j]) = turn.advance(i, rate, cols[j], rates[j]);
            }
        }
        let matrix = |a: [V3; 4]| std::array::from_fn(|i| [a[0][i], a[1][i], a[2][i]]);
        Ok(
            Motion::of_parts(matrix(cols), matrix(rates), cols[3], rates[3])
                .then(Motion::translation(c, dc).map_err(|e| super::read(e, t))?),
        )
    }

    fn body_velocity_rate(&self, t: f64, p: V3) -> Option<V3> {
        use crate::util::space::{add, cross, scale, sub};
        let mut x = sub(p, self.pivot);
        let mut v = [0.; 3];
        let mut a = [0.; 3];
        // Carry position, velocity and acceleration through each
        // fixed-axis turn. The two mixed terms are equal.
        let mut turns = [None; 3];
        for (i, rate) in self.rates.into_iter().enumerate() {
            let mut axis = [0.; 3];
            axis[i] = 1.;
            if !(rate * t).is_finite() {
                return None;
            }
            let r = Turn::new(rate * t);
            turns[i] = Some(r);
            let w = scale(axis, rate);
            x = r.apply(i, x);
            v = r.apply(i, v);
            let spin = cross(w, x);
            a = add(r.apply(i, a), cross(w, add(scale(v, 2.), spin)));
            v = add(v, spin);
        }
        let [l, m, r, h] = self.controls;
        let d = sub(m, l);
        let e = sub(r, m);
        let f = sub(h, r);
        v = add(
            v,
            scale(
                add(
                    add(scale(d, (1. - t) * (1. - t)), scale(e, 2. * t * (1. - t))),
                    scale(f, t * t),
                ),
                3.,
            ),
        );
        a = add(
            a,
            scale(add(scale(sub(e, d), 1. - t), scale(sub(f, e), t)), 6.),
        );
        // Differentiate the inverse rotations in reverse order.
        for (i, turn) in turns.into_iter().enumerate().rev() {
            let mut w = [0.; 3];
            w[i] = self.rates[i];
            let f = turn?;
            let r = Turn { s: -f.s, ..f };
            a = r.apply(i, sub(a, cross(w, v)));
            v = r.apply(i, v);
        }
        Some(a)
    }

    fn stretch(&self,a: f64,b: f64) -> Option<Stretch> {
        let domain = I::new(a,b).ok()?;
        let [point,v,..] = self.hulls([a,b]).ok()?;
        let trig = |rate| {
            let (s,c) = domain.mul(I::point(rate).ok()?).ok()?.sin_cos_periodic().ok()?;
            Some((Iv(Some(s)),Iv(Some(c))))
        };
        let [x,y,z] = self.rates.map(trig);
        let ((sx,cx),(sy,cy),(sz,cz)) = (x?,y?,z?);
        let r = [[cz*cy,cz*sy*sx-sz*cx,cz*sy*cx+sz*sx],
                 [sz*cy,sz*sy*sx+cz*cx,sz*sy*cx-cz*sx],
                 [-sy,cy*sx,cy*cx]];
        let mut turn = [[I::ZERO;3];3];
        for i in 0..3 { for j in 0..3 { turn[i][j] = r[i][j].meet(Iv::new(-1.,1.)).0?; } }
        Some(Stretch {point,turn,speed:length(v).ok()?.bounds()[1],spin:self.spin().ok()?.bounds()[1],origin:self.pivot})
    }

    fn point_rates(&self,p: [I;3],domain: I,forward: bool) -> Result<[I;4],Error> {
        let [c,v,a,j] = self.hulls(domain.bounds())?;
        let origin = if forward {
            let [x,y,z] = self.pivot.map(I::point);
            [x?,y?,z?]
        } else { c };
        let radius = length([p[0].sub(origin[0])?,p[1].sub(origin[1])?,p[2].sub(origin[2])?])?;
        let w = self.spin()?;
        // ||R^(k)|| and ||(Rᵀ)^(k)|| ≤ (Σ|rate|)^k by Leibniz.
        // Forward: R(t)(p-o)+c(t). Inverse: o+R(t)ᵀ(p-c(t)),
        // with all cross terms from the moving centre.
        let mut d = [radius,length(v)?,length(a)?,length(j)?,I::ZERO];
        if forward {
            let mut r = radius;
            for x in &mut d[1..] { r = r.mul(w)?; *x = x.add(r)?; }
        } else {
            for i in 1..=4 {
                for k in (i..=4).rev() { d[k] = d[k].add(w.mul(d[k-1])?)?; }
            }
        }
        Ok([d[1],d[2],d[3],d[4]])
    }
}
