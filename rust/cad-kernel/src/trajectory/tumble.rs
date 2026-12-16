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

impl Path for Tumble {
    fn at(&self,t: f64) -> Result<Motion,KernelError> {
        let s = 1.-t;
        let combine = |w: [f64;4]| -> V3 {
            std::array::from_fn(|k| (0..4).map(|i| w[i]*self.controls[i][k]).sum())
        };
        let c = combine([s*s*s,3.*s*s*t,3.*s*t*t,t*t*t]);
        let dc = combine([-3.*s*s,3.*s*(s-2.*t),3.*t*(2.*s-t),3.*t*t]);
        let mut m = Motion::translation(self.pivot.map(|x| -x),[0.;3]).map_err(|e| super::read(e,t))?;
        for (i,rate) in self.rates.into_iter().enumerate() {
            let mut axis = [0.;3];
            axis[i] = 1.;
            m = m.then(Motion::rotation(axis,rate*t,rate).map_err(|e| super::read(e,t))?);
        }
        Ok(m.then(Motion::translation(c,dc).map_err(|e| super::read(e,t))?))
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
            let r = Motion::rotation(axis, rate*t, rate).ok()?;
            turns[i] = Some(r);
            let w = scale(axis, rate);
            x = r.vector(x);
            v = r.vector(v);
            let spin = cross(w, x);
            a = add(r.vector(a), cross(w, add(scale(v, 2.), spin)));
            v = add(v, spin);
        }
        let [l, m, r, h] = self.controls;
        let d = sub(m, l);
        let e = sub(r, m);
        let f = sub(h, r);
        v = add(v, scale(add(add(scale(d, (1.-t)*(1.-t)), scale(e, 2.*t*(1.-t))), scale(f, t*t)), 3.));
        a = add(a, scale(add(scale(sub(e, d), 1.-t), scale(sub(f, e), t)), 6.));
        // Differentiate the inverse rotations in reverse order.
        for (i, turn) in turns.into_iter().enumerate().rev() {
            let mut w = [0.; 3];
            w[i] = self.rates[i];
            let r = turn?.inverse();
            a = r.vector(sub(a, cross(w, v)));
            v = r.vector(v);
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
