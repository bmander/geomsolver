//! The proved `orient2` against the kernel's own (`util::predicates::orient2`, a filter and then
//! Shewchuk's expansions), on families of points made to reach the exact path: `check [COUNT]`.
//! The proved one is the oracle: where the two differ, the kernel's is wrong.
use cad_kernel::util::predicates::{exact_calls,orient2 as kernel};
use cad_kernel::util::rng::Rng;
use predicates::orient2 as proved;

type Q = [f64;2];

#[derive(Default)]
struct Tally { same: u64,differ: u64,refused: u64,signs: [u64;3] }

impl Tally {
    fn compare(&mut self,a: Q,b: Q,c: Q) {
        let k = kernel(a,b,c);
        match proved(a,b,c) {
            None => self.refused += 1,
            Some(p) => {
                if p == k { self.same += 1 } else {
                    self.differ += 1;
                    if self.differ <= 5 {
                        let bits =
                            |q: Q| format!("[{:016x},{:016x}]",q[0].to_bits(),q[1].to_bits());
                        println!("  differ at {} {} {}: kernel {k}, proved {p}",bits(a),bits(b),
                            bits(c));
                    }
                }
                self.signs[if p < 0 { 0 } else if p == 0 { 1 } else { 2 }] += 1;
            }
        }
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

/// The point of the line through `a` and `b` at `t`, as doubles round it, moved by a few doubles.
fn on_line(rng: &mut Rng,a: Q,b: Q,t: f64) -> Q {
    [nudged(a[0]+t*(b[0]-a[0]),rng.int(5)),nudged(a[1]+t*(b[1]-a[1]),rng.int(5))]
}

fn main() {
    let count: usize = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(200_000);
    let mut rng = Rng::new(20261219);
    let point = |rng: &mut Rng| [rng.uniform(-100.,100.),rng.uniform(-100.,100.)];

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b,c) = (point(&mut rng),point(&mut rng),point(&mut rng));
        t.compare(a,b,c);
    }
    t.report("any three points",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let (a,b) = (point(&mut rng),point(&mut rng));
        let at = rng.uniform(-2.,3.);
        let c = on_line(&mut rng,a,b,at);
        t.compare(a,b,c);
    }
    t.report("the third nearly on the line of two",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let grid = |rng: &mut Rng| [rng.int(17) as f64-8.,rng.int(17) as f64-8.];
        let (a,b,c) = (grid(&mut rng),grid(&mut rng),grid(&mut rng));
        let e = rng.int(41) as i64-20;
        let unit = scaled(&mut rng,e).abs();
        let at = |q: Q| [q[0]*unit+0.1,q[1]*unit+0.1];
        t.compare(at(a),at(b),at(c));
    }
    t.report("a small lattice, scaled and shifted off the origin",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let grid = |rng: &mut Rng| [rng.int(17) as f64-8.,rng.int(17) as f64-8.];
        let (a,b,c) = (grid(&mut rng),grid(&mut rng),grid(&mut rng));
        let e = rng.int(601) as i64-300;
        let unit = f64::from_bits(((1023+e) as u64) << 52);
        let at = |q: Q| [(q[0]+3.)*unit,(q[1]-5.)*unit];
        t.compare(at(a),at(b),at(c));
    }
    t.report("a small lattice, scaled by a power of two: every step exact",before);

    let (mut t,before) = (Tally::default(),exact_calls());
    for _ in 0..count {
        let e = rng.int(601) as i64-300;
        let one = |rng: &mut Rng| { let by = rng.int(81) as i64-40; scaled(rng,e+by) };
        let wide = |rng: &mut Rng| [one(rng),one(rng)];
        let (a,b) = (wide(&mut rng),wide(&mut rng));
        let at = rng.uniform(-2.,3.);
        let c = if rng.int(2) == 0 { wide(&mut rng) } else { on_line(&mut rng,a,b,at) };
        t.compare(a,b,c);
    }
    t.report("exponents from -340 to 340, half of them nearly on a line",before);
}
