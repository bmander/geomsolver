//! The proved `orient2`, `orient3`, `in_circle` and `power` against the kernel's own
//! (`util::predicates`'s `orient2`, `orient`, `in_circle` and `power`, a filter and then
//! Shewchuk's expansions), on families of points made to reach the exact path: `check [COUNT]`.
//! The proved ones are the oracle: where the two differ, the kernel's is wrong.  `power` is given
//! a tenth of the count: one call of the proved one adds forty thousand doubles.
use cad_kernel::util::predicates::{exact_calls,in_circle as kernel_circle,orient as kernel3,
    orient2 as kernel2,power as kernel_power,Weighted};
use cad_kernel::util::rng::Rng;
use predicates::{in_circle as proved_circle,orient2 as proved2,orient3 as proved3,
    power as proved_power};

type Q = [f64;2];
type P = [f64;3];
/// A point and its weight.
type W = [f64;4];

#[derive(Default)]
struct Tally { same: u64,differ: u64,refused: u64,signs: [u64;3] }

impl Tally {
    /// One case: the kernel's sign, the proved one, and the points for a difference's report.
    fn compare(&mut self,k: i8,p: Option<i8>,points: &[&[f64]]) {
        let Some(p) = p else { self.refused += 1; return };
        if p == k { self.same += 1 } else {
            self.differ += 1;
            if self.differ <= 5 {
                let bits = |q: &&[f64]| {
                    let each: Vec<String> = q.iter().map(|x| format!("{:016x}",x.to_bits()))
                        .collect();
                    format!("[{}]",each.join(","))
                };
                let all: Vec<String> = points.iter().map(bits).collect();
                println!("  differ at {}: kernel {k}, proved {p}",all.join(" "));
            }
        }
        self.signs[if p < 0 { 0 } else if p == 0 { 1 } else { 2 }] += 1;
    }
    fn two(&mut self,a: Q,b: Q,c: Q) {
        self.compare(kernel2(a,b,c),proved2(a,b,c),&[&a,&b,&c]);
    }
    fn three(&mut self,a: P,b: P,c: P,d: P) {
        self.compare(kernel3(a,b,c,d),proved3(a,b,c,d),&[&a,&b,&c,&d]);
    }
    fn circle(&mut self,a: Q,b: Q,c: Q,d: Q) {
        self.compare(kernel_circle(a,b,c,d),proved_circle(a,b,c,d),&[&a,&b,&c,&d]);
    }
    fn power(&mut self,p: [W;5]) {
        let k = |q: W| Weighted { p: [q[0],q[1],q[2]],w: q[3] };
        self.compare(kernel_power(k(p[0]),k(p[1]),k(p[2]),k(p[3]),k(p[4])),
            proved_power(p[0],p[1],p[2],p[3],p[4]),&[&p[0],&p[1],&p[2],&p[3],&p[4]]);
    }
    fn report(&self,name: &str,exact_before: u64) {
        println!("{name}: same {} differ {} refused {} | negative {} zero {} positive {} | kernel \
            went exact {}",self.same,self.differ,self.refused,self.signs[0],self.signs[1],
            self.signs[2],exact_calls()-exact_before);
    }
}

/// `x` moved by up to two doubles either way.
fn nudged(x: f64,by: usize) -> f64 {
    match by {
        0 => x,
        1 => x.next_up(),
        2 => x.next_down(),
        3 => x.next_up().next_up(),
        _ => x.next_down().next_down(),
    }
}

/// A double of either sign with a random significand and the exponent `e`.
fn scaled(rng: &mut Rng,e: i64) -> f64 {
    let fraction = (rng.next()*4503599627370496.) as u64 % (1 << 52);
    let x = f64::from_bits((((1023+e) as u64) << 52) | fraction);
    if rng.int(2) == 0 { x } else { -x }
}

/// Two to the `e`.
fn power(e: i64) -> f64 { f64::from_bits(((1023+e) as u64) << 52) }

/// The point of the line through `a` and `b` at `t`, as doubles round it, moved by a few doubles.
fn on_line(rng: &mut Rng,a: Q,b: Q,t: f64) -> Q {
    [nudged(a[0]+t*(b[0]-a[0]),rng.int(5)),nudged(a[1]+t*(b[1]-a[1]),rng.int(5))]
}

/// The point of the plane through `a`, `b` and `c` at `(s, t)`, as doubles round it, moved by a
/// few doubles.
fn on_plane(rng: &mut Rng,a: P,b: P,c: P,s: f64,t: f64) -> P {
    let mut at = [0.;3];
    for k in 0..3 {
        let by = rng.int(5);
        at[k] = nudged(a[k]+s*(b[k]-a[k])+t*(c[k]-a[k]),by);
    }
    at
}

fn plane(count: usize,rng: &mut Rng) {
    let point = |rng: &mut Rng| [rng.uniform(-100.,100.),rng.uniform(-100.,100.)];
    let grid = |rng: &mut Rng| [rng.int(17) as f64-8.,rng.int(17) as f64-8.];

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c) = (point(rng),point(rng),point(rng));
        t.two(a,b,c);
    }
    t.report("any three points",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b) = (point(rng),point(rng));
        let at = rng.uniform(-2.,3.);
        let c = on_line(rng,a,b,at);
        t.two(a,b,c);
    }
    t.report("the third nearly on the line of two",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c) = (grid(rng),grid(rng),grid(rng));
        let e = rng.int(41) as i64-20;
        let unit = scaled(rng,e).abs();
        let at = |q: Q| [q[0]*unit+0.1,q[1]*unit+0.1];
        t.two(at(a),at(b),at(c));
    }
    t.report("a small lattice, scaled and shifted off the origin",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c) = (grid(rng),grid(rng),grid(rng));
        let unit = power(rng.int(601) as i64-300);
        let at = |q: Q| [(q[0]+3.)*unit,(q[1]-5.)*unit];
        t.two(at(a),at(b),at(c));
    }
    t.report("a small lattice, scaled by a power of two: every step exact",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let e = rng.int(601) as i64-300;
        let one = |rng: &mut Rng| { let by = rng.int(81) as i64-40; scaled(rng,e+by) };
        let wide = |rng: &mut Rng| [one(rng),one(rng)];
        let (a,b) = (wide(rng),wide(rng));
        let at = rng.uniform(-2.,3.);
        let c = if rng.int(2) == 0 { wide(rng) } else { on_line(rng,a,b,at) };
        t.two(a,b,c);
    }
    t.report("exponents from -340 to 340, half of them nearly on a line",before);
}

fn space(count: usize,rng: &mut Rng) {
    let point =
        |rng: &mut Rng| [rng.uniform(-100.,100.),rng.uniform(-100.,100.),rng.uniform(-100.,100.)];
    let grid = |rng: &mut Rng| [rng.int(9) as f64-4.,rng.int(9) as f64-4.,rng.int(9) as f64-4.];

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c,d) = (point(rng),point(rng),point(rng),point(rng));
        t.three(a,b,c,d);
    }
    t.report("any four points",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c) = (point(rng),point(rng),point(rng));
        let (s,at) = (rng.uniform(-2.,3.),rng.uniform(-2.,3.));
        let d = on_plane(rng,a,b,c,s,at);
        t.three(a,b,c,d);
    }
    t.report("the fourth nearly on the plane of three",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c,d) = (grid(rng),grid(rng),grid(rng),grid(rng));
        let e = rng.int(41) as i64-20;
        let unit = scaled(rng,e).abs();
        let at = |q: P| [q[0]*unit+0.1,q[1]*unit+0.1,q[2]*unit+0.1];
        t.three(at(a),at(b),at(c),at(d));
    }
    t.report("a small lattice in space, scaled and shifted off the origin",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c,d) = (grid(rng),grid(rng),grid(rng),grid(rng));
        let unit = power(rng.int(2*REACH as usize+1) as i64-REACH);
        let at = |q: P| [(q[0]+3.)*unit,(q[1]-5.)*unit,(q[2]+7.)*unit];
        t.three(at(a),at(b),at(c),at(d));
    }
    t.report("a small lattice in space, scaled by a power of two: every step exact",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let e = rng.int(2*REACH as usize+1) as i64-REACH;
        let one = |rng: &mut Rng| { let by = rng.int(41) as i64-20; scaled(rng,e+by) };
        let wide = |rng: &mut Rng| [one(rng),one(rng),one(rng)];
        let (a,b,c) = (wide(rng),wide(rng),wide(rng));
        let (s,at) = (rng.uniform(-2.,3.),rng.uniform(-2.,3.));
        let d = if rng.int(2) == 0 { wide(rng) } else { on_plane(rng,a,b,c,s,at) };
        t.three(a,b,c,d);
    }
    t.report("exponents from -170 to 170, half of them nearly on a plane",before);
}

/// The point of the circle about `o` of radius `r` at the angle `at`, as doubles round it, moved
/// by a few doubles.
fn on_circle(rng: &mut Rng,o: Q,r: f64,at: f64) -> Q {
    [nudged(o[0]+r*at.cos(),rng.int(5)),nudged(o[1]+r*at.sin(),rng.int(5))]
}

fn circle(count: usize,rng: &mut Rng) {
    let point = |rng: &mut Rng| [rng.uniform(-100.,100.),rng.uniform(-100.,100.)];
    let grid = |rng: &mut Rng| [rng.int(7) as f64-3.,rng.int(7) as f64-3.];
    let turn = |rng: &mut Rng| rng.uniform(0.,std::f64::consts::TAU);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c,d) = (point(rng),point(rng),point(rng),point(rng));
        t.circle(a,b,c,d);
    }
    t.report("any four points of the plane",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (o,r) = (point(rng),rng.uniform(1.,100.));
        let (ta,tb,tc,td) = (turn(rng),turn(rng),turn(rng),turn(rng));
        let (a,b,c) = (on_circle(rng,o,r,ta),on_circle(rng,o,r,tb),on_circle(rng,o,r,tc));
        let d = on_circle(rng,o,r,td);
        t.circle(a,b,c,d);
    }
    t.report("four nearly on one circle",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c,d) = (grid(rng),grid(rng),grid(rng),grid(rng));
        let e = rng.int(41) as i64-20;
        let unit = scaled(rng,e).abs();
        let at = |q: Q| [q[0]*unit+0.1,q[1]*unit+0.1];
        t.circle(at(a),at(b),at(c),at(d));
    }
    t.report("a smaller lattice, scaled and shifted off the origin",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c,d) = (grid(rng),grid(rng),grid(rng),grid(rng));
        let unit = power(rng.int(2*REACH as usize+1) as i64-REACH);
        let at = |q: Q| [(q[0]+3.)*unit,(q[1]-5.)*unit];
        t.circle(at(a),at(b),at(c),at(d));
    }
    t.report("a smaller lattice, scaled by a power of two: every step exact",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let e = rng.int(2*REACH as usize+1) as i64-REACH;
        let one = |rng: &mut Rng| { let by = rng.int(41) as i64-20; scaled(rng,e+by) };
        let wide = |rng: &mut Rng| [one(rng),one(rng)];
        let (o,r) = (wide(rng),one(rng).abs());
        let (ta,tb,tc,td) = (turn(rng),turn(rng),turn(rng),turn(rng));
        let (a,b,c) = (on_circle(rng,o,r,ta),on_circle(rng,o,r,tb),on_circle(rng,o,r,tc));
        let d = if rng.int(2) == 0 { wide(rng) } else { on_circle(rng,o,r,td) };
        t.circle(a,b,c,d);
    }
    t.report("exponents from -170 to 170, half of them nearly on a circle",before);
}

/// The point at `r` from `o` in a direction drawn evenly from a cube, as doubles round it, moved
/// by a few doubles.
fn on_sphere(rng: &mut Rng,o: P,r: f64) -> P {
    let u = [rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)];
    let long = (u[0]*u[0]+u[1]*u[1]+u[2]*u[2]).sqrt();
    let mut at = [0.;3];
    for k in 0..3 {
        let by = rng.int(5);
        at[k] = nudged(o[k]+r*u[k]/long,by);
    }
    at
}

/// `p` with the weight `w`.
fn weighted(p: P,w: f64) -> W { [p[0],p[1],p[2],w] }

fn spheres(count: usize,rng: &mut Rng) {
    let point =
        |rng: &mut Rng| [rng.uniform(-100.,100.),rng.uniform(-100.,100.),rng.uniform(-100.,100.)];
    let grid = |rng: &mut Rng| [rng.int(5) as f64-2.,rng.int(5) as f64-2.,rng.int(5) as f64-2.,
        rng.int(5) as f64-2.];
    let five = |rng: &mut Rng,one: &mut dyn FnMut(&mut Rng) -> W| {
        let mut p = [[0.;4];5];
        for q in p.iter_mut() { *q = one(rng); }
        p
    };

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let p = five(rng,&mut |rng| { let w = rng.uniform(-100.,100.); weighted(point(rng),w) });
        t.power(p);
    }
    t.report("any five weighted points",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (o,r) = (point(rng),rng.uniform(1.,100.));
        let p = five(rng,&mut |rng| weighted(on_sphere(rng,o,r),0.));
        t.power(p);
    }
    t.report("five nearly on one sphere, no weights",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (o,r2) = (point(rng),rng.uniform(-1000.,1000.));
        let p = five(rng,&mut |rng| {
            let q = point(rng);
            let apart = (q[0]-o[0])*(q[0]-o[0])+(q[1]-o[1])*(q[1]-o[1])+(q[2]-o[2])*(q[2]-o[2]);
            let by = rng.int(5);
            weighted(q,nudged(apart-r2,by))
        });
        t.power(p);
    }
    t.report("five weighted to be nearly orthogonal to one sphere",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let e = rng.int(41) as i64-20;
        let unit = scaled(rng,e).abs();
        let p = five(rng,&mut |rng| {
            let q = grid(rng);
            [q[0]*unit+0.1,q[1]*unit+0.1,q[2]*unit+0.1,q[3]*unit*unit]
        });
        t.power(p);
    }
    t.report("a weighted lattice, scaled and shifted off the origin",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let unit = power(rng.int(101) as i64-50);
        let p = five(rng,&mut |rng| {
            let q = grid(rng);
            [(q[0]+3.)*unit,(q[1]-5.)*unit,(q[2]+7.)*unit,q[3]*unit*unit]
        });
        t.power(p);
    }
    t.report("a weighted lattice, scaled by a power of two: every step exact",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let e = rng.int(81) as i64-40;
        let one = |rng: &mut Rng| { let by = rng.int(41) as i64-20; scaled(rng,e+by) };
        let wide = |rng: &mut Rng| [one(rng),one(rng),one(rng)];
        let (o,r) = (wide(rng),one(rng).abs());
        let near = rng.int(2) == 0;
        let p = five(rng,&mut |rng| {
            if near { weighted(on_sphere(rng,o,r),0.) } else {
                let by = rng.int(41) as i64-20;
                let w = scaled(rng,2*e+by);
                weighted(wide(rng),w)
            }
        });
        t.power(p);
    }
    t.report("exponents from -60 to 60, weights from -100 to 100, half nearly on a sphere",before);
}

/// The exponent the wide families of `space` and `circle` are centred within: they spread by
/// twenty more, and a point of a plane or a circle gains a few, which stays inside the 190
/// `orient3` and `in_circle` promise an answer to.
const REACH: i64 = 150;

fn main() {
    let count: usize = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(200_000);
    let mut rng = Rng::new(20261219);
    plane(count,&mut rng);
    space(count,&mut rng);
    circle(count,&mut rng);
    spheres(count/10,&mut rng);
}
