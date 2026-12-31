//! **A ball whose contact stands across a tangent seam where a face cuts its run off** (#1873): a
//! rib whose sloping top is rounded into its side stands on a floor, and toward its low end its
//! foot's ball touches the top's round and not the side, on to the rib's end and past it. The round
//! is the envelope of balls touching the floor and the side or the round's cylinder, each in its
//! closed form.
use crate::common::rounds::{composite,gauss_legendre};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,kept};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;

/// The foot's ball, and the rib's length along `x`, from nought.
const R: f64 = 1.;
const LONG: f64 = 10.;

/// A rib `0 ≤ x ≤ LONG`, `y ≤ 0`, `z ≥ 0`, its side `y = 0` going on tangent into its top's round of
/// radius `rim` across the line `z = high − slope·x`; and which side of the side the foot's ball is
/// on: outside it, over a floor `z ≤ 0` (`1`), or within it, at its bottom's edge (`-1`).
#[derive(Clone,Copy)]
struct Rib { high: f64,slope: f64,rim: f64,out: f64 }

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

impl Rib {
    fn cos(&self) -> f64 { 1./self.slope.hypot(1.) }

    /// How far a point over `x` at height `z` stands past the seam, up the slope's normal.
    fn past(&self,x: f64,z: f64) -> f64 { (z-self.high+self.slope*x)*self.cos() }

    fn body(&self) -> Brep {
        // (the top stands the round's radius past the seam)
        let top = self.high+self.rim/self.cos();
        let raw = block([0.,-8.,0.],[LONG,0.,top+1.]).unwrap();
        let n = [self.slope*self.cos(),0.,self.cos()];
        let rib = named(kept(&raw,[0.,0.,top],n.map(|x| -x),0.).unwrap());
        let round = roll(&rib,[0.5*LONG,0.,top-0.5*LONG*self.slope],self.rim,tolerance(rib.size())).unwrap();
        assert!(!round.concave);
        let rib = named(combined(&rib,&round.piece,Op::Cut,0.).unwrap());
        if self.out < 0. { return rib }
        let floor = block([-4.,-12.,-3.],[LONG+4.,6.,0.]).unwrap();
        named(combined(&rib,&floor,Op::Union,0.).unwrap())
    }

    /// The ball's centre's `y` over `x`: `R` off the side, or past the seam `R` off the round.
    fn centre(&self,x: f64) -> f64 {
        let h = self.past(x,R);
        if h <= 0. { self.out*R } else { -self.rim+((self.rim+self.out*R).powi(2)-h*h).sqrt() }
    }

    /// Where the ball over `x` touches the rib.
    fn touch(&self,x: f64) -> V {
        let h = self.past(x,R);
        if h <= 0. { return [x,0.,R] }
        let c = [x,self.centre(x),R];
        // the round's axis's point nearest the centre
        let foot = [x-h*self.slope*self.cos(),-self.rim,R-h*self.cos()];
        std::array::from_fn(|i| foot[i]+self.rim*(c[i]-foot[i])/(self.rim+self.out*R))
    }

    /// The rib's side at `(x, z)`.
    fn wall(&self,x: f64,z: f64) -> f64 {
        let h = self.past(x,z);
        if h <= 0. { 0. } else { -self.rim+(self.rim*self.rim-h*h).max(0.).sqrt() }
    }

    /// The round at `(x, z)`: the nearest to the side of the balls over it, each over its own `x'`.
    fn envelope(&self,x: f64,z: f64) -> f64 {
        let h = R*R-(z-R).powi(2);
        let w = h.max(0.).sqrt();
        let f = |t: f64| self.out*self.centre(t)-(h-(x-t).powi(2)).max(0.).sqrt();
        const N: usize = 24;
        let scan: Vec<f64> = (0..=N).map(|i| x-w+2.*w*i as f64/N as f64).collect();
        let i = (0..=N).min_by(|&a,&b| f(scan[a]).total_cmp(&f(scan[b]))).unwrap();
        let (mut lo,mut hi) = (scan[i.saturating_sub(1)],scan[(i+1).min(N)]);
        for _ in 0..60 {
            let (a,b) = (hi-0.618034*(hi-lo),lo+0.618034*(hi-lo));
            if f(a) < f(b) { hi = b } else { lo = a }
        }
        self.out*f(0.5*(lo+hi))
    }

    /// The volume between the side, the round and the floor, over the rib's length.
    fn between(&self) -> f64 {
        let rule = gauss_legendre(16);
        let column = |x: f64| -> f64 {
            let (mut lo,mut hi) = (x-2.*R,x+2.*R);
            for _ in 0..80 { let m = 0.5*(lo+hi); if self.touch(m)[0] < x { lo = m } else { hi = m } }
            let top = self.touch(0.5*(lo+hi))[2];
            let f = |z: f64| self.out*(self.envelope(x,z)-self.wall(x,z));
            // (the round leaves the floor with a square root)
            let g = |s: f64| 2.*s*f(s*s);
            let seam = (self.high-self.slope*x).min(top);
            composite(&rule,0.,seam.sqrt(),2,&g)+if seam < top { composite(&rule,seam,top,1,&f) } else { 0. }
        };
        let at = if self.slope > 0. { ((self.high-R)/self.slope).clamp(0.,LONG) } else { 0. };
        [[0.,at],[at,LONG]].iter().filter(|s| s[1] > s[0]).map(|s| composite(&rule,s[0],s[1],4,&column)).sum()
    }

    fn rounds(&self) {
        let body = self.body();
        let tol = tolerance(body.size());
        let round = roll(&body,[0.5*LONG,0.,0.],R,tol).unwrap();
        assert_eq!(round.concave,self.out > 0.);
        let after = combined(&body,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).unwrap();
        after.check(10.*tol).unwrap();
        // the ball's centre, on past each end
        let [a,z] = round.spine.domain();
        for i in 0..=200 {
            let c = round.spine.point(a+(z-a)*i as f64/200.);
            let off = (c[1]-self.centre(c[0])).abs().max((c[2]-R).abs());
            assert!(off < 1e-6,"the ball stands {off:e} off where it touches the rib at {c:?}");
        }
        let (took,want) = (self.out*(volume(&after)-volume(&body)),self.between());
        assert!((took-want).abs() < 1e-6*want,"{took} between the round and the rib, {want} by the balls' envelope");
    }
}

/// The ball's touch crosses the seam partway along the rib, and stays across it to the end.
#[test]
fn a_foot_whose_ball_stands_on_a_ribs_round_at_its_low_end_is_rounded() {
    Rib {high:1.5,slope:0.1,rim:1.,out:1.}.rounds();
}

/// The same shape's bottom edge, the ball within it.
#[test]
fn a_rim_whose_ball_stands_on_a_ribs_round_at_its_low_end_is_rounded() {
    Rib {high:1.5,slope:0.1,rim:3.,out:-1.}.rounds();
}

/// The ball touches the round all along the rib: its touch crosses the seam a hair past the rib's
/// high end, where the ball still rolls on for the end to cut its section off, farther past, and
/// nowhere, the top level.
#[test]
fn a_foot_whose_ball_stands_on_a_ribs_round_from_end_to_end_is_rounded() {
    for (high,slope) in [(0.995,0.06),(0.9,0.04),(0.7,0.)] {
        Rib {high,slope,rim:1.,out:1.}.rounds();
        Rib {high,slope,rim:3.,out:-1.}.rounds();
    }
}

/// The ball touches the side all along the rib, and the round only past its low end, where the balls
/// still reach back over the rib: built before as now.
#[test]
fn a_foot_whose_ball_crosses_a_ribs_seam_past_its_low_end_is_rounded() {
    Rib {high:1.5,slope:0.049,rim:1.,out:1.}.rounds();
    Rib {high:1.5,slope:0.049,rim:3.,out:-1.}.rounds();
}
