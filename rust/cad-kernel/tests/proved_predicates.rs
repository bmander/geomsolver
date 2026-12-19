//! The proved predicates (`util::proved`) and the kernel's own (`util::predicates`).  The proved
//! ones are Rattle's source compiled here by rustc, so first they are held to a reference that
//! shares none of their arithmetic: `i128` on integer input, where every sum and product is exact
//! by construction.  Then the kernel's filters and its expansions are held to them on doubles, at
//! and beside degeneracy, where no integer reference reaches.
use cad_kernel::util::predicates::{exact_calls,in_circle,in_circle_exact,orient,orient2,
    orient2_exact,orient_exact,power,power_exact,Weighted};
use cad_kernel::util::proved;
use cad_kernel::util::rng::Rng;

type Q = [f64;2];
type P = [f64;3];

/// An integer in `[-bound, bound]`.
fn int(rng: &mut Rng,bound: i64) -> i64 { rng.int((2*bound+1) as usize) as i64-bound }
fn sign(v: i128) -> i8 { v.signum() as i8 }

fn det3(r: [[i128;3];3]) -> i128 {
    r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])+r[0][1]*(r[1][2]*r[2][0]-r[1][0]*r[2][2])
        +r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0])
}

/// `power` in integers: the lifted determinant with rows `(p − e, |p − e|² − (w − w_e))`,
/// negative for a point in conflict, so the predicate is its sign turned.
fn power_ref(q: [[i64;4];5]) -> i8 {
    let e = q[4];
    let rows: Vec<([i128;3],i128)> = q[..4].iter().map(|p| {
        let x = [0,1,2].map(|k| (p[k]-e[k]) as i128);
        (x,x[0]*x[0]+x[1]*x[1]+x[2]*x[2]-(p[3]-e[3]) as i128)
    }).collect();
    let mut det = 0i128;
    for i in 0..4 {
        let r: Vec<[i128;3]> = (0..4).filter(|&j| j != i).map(|j| rows[j].0).collect();
        let term = rows[i].1*det3([r[0],r[1],r[2]]);
        det += if i % 2 == 0 { -term } else { term };
    }
    -sign(det)
}

/// Integer points of norm 25, up to sign.
const SPHERE: [[i64;3];12] = [[25,0,0],[0,25,0],[0,0,25],[15,20,0],[20,0,15],[0,7,24],[24,7,0],
    [9,12,20],[12,20,9],[20,9,12],[16,12,15],[12,15,16]];
/// Integer points of norm 65 in the plane, up to sign.
const CIRCLE: [[i64;2];6] = [[65,0],[0,65],[16,63],[25,60],[33,56],[39,52]];

fn turned(rng: &mut Rng) -> i64 { [-1,1][rng.int(2)] }

#[test]
fn the_proved_signs_are_the_integer_determinants_signs() {
    let mut rng = Rng::new(20261219);
    let (mut zeros,mut decided) = ([0;4],[0;4]);
    let mut count = |k: usize,truth: i8| if truth == 0 { zeros[k] += 1 } else { decided[k] += 1 };
    for n in 0..6000 {
        // In the plane, coordinates to 2^24: a third of the triples on one line, and a third a
        // unit off it.
        let (a,u) = ([0;2].map(|_| int(&mut rng,1 << 24)),[0;2].map(|_| int(&mut rng,1 << 10)));
        let at = |s: i64| [a[0]+s*u[0],a[1]+s*u[1]];
        let (b,mut c) = (at(1),at(int(&mut rng,1000)));
        c[rng.int(2)] += n % 3-1;
        let truth = sign((b[0]-a[0]) as i128*(c[1]-a[1]) as i128
            -(b[1]-a[1]) as i128*(c[0]-a[0]) as i128);
        let f = |p: [i64;2]| p.map(|x| x as f64);
        assert_eq!(proved::orient2(f(a),f(b),f(c)),Some(truth),"{a:?} {b:?} {c:?}");
        count(0,truth);

        // In space, to 2^20: the determinant needs about 66 bits.
        let (a,u,v) = ([0;3].map(|_| int(&mut rng,1 << 20)),[0;3].map(|_| int(&mut rng,64)),
            [0;3].map(|_| int(&mut rng,64)));
        let at = |s: i64,t: i64| [0,1,2].map(|k| a[k]+s*u[k]+t*v[k]);
        let (b,c,mut d) = (at(1,0),at(0,1),at(int(&mut rng,50),int(&mut rng,50)));
        d[rng.int(3)] += n % 3-1;
        let row = |p: [i64;3]| [0,1,2].map(|k| (p[k]-a[k]) as i128);
        let truth = sign(det3([row(b),row(c),row(d)]));
        let f = |p: [i64;3]| p.map(|x| x as f64);
        assert_eq!(proved::orient3(f(a),f(b),f(c),f(d)),Some(truth),"{a:?} {b:?} {c:?} {d:?}");
        count(1,truth);

        // Four points of the circle of radius 65 about a centre to 2^20, the fourth a unit off it
        // two times in three: the determinant needs about 90 bits.
        let o = [0;2].map(|_| int(&mut rng,1 << 20));
        let mut q = [0;4].map(|_| {
            let p = CIRCLE[rng.int(CIRCLE.len())];
            [o[0]+turned(&mut rng)*p[0],o[1]+turned(&mut rng)*p[1]]
        });
        q[3][rng.int(2)] += n % 3-1;
        let off = |p: [i64;2]| [(p[0]-q[3][0]) as i128,(p[1]-q[3][1]) as i128];
        let (a,b,c) = (off(q[0]),off(q[1]),off(q[2]));
        let lift = |p: [i128;2]| p[0]*p[0]+p[1]*p[1];
        let truth = sign(lift(a)*(b[0]*c[1]-c[0]*b[1])+lift(b)*(c[0]*a[1]-a[0]*c[1])
            +lift(c)*(a[0]*b[1]-b[0]*a[1]));
        let f = |p: [i64;2]| p.map(|x| x as f64);
        assert_eq!(proved::in_circle(f(q[0]),f(q[1]),f(q[2]),f(q[3])),Some(truth),"{q:?}");
        count(2,truth);
    }
    for n in 0..1500 {
        // Five of the integer points of a sphere of radius 25 about a centre to 2^12, all with
        // one weight to 2^20, so exactly on one orthosphere; two times in three the last is moved
        // a unit or its weight is.  About 80 bits.
        let (o,w) = ([0;3].map(|_| int(&mut rng,1 << 12)),int(&mut rng,1 << 20));
        let mut q = [0;5].map(|_| {
            let p = SPHERE[rng.int(SPHERE.len())];
            [o[0]+turned(&mut rng)*p[0],o[1]+turned(&mut rng)*p[1],o[2]+turned(&mut rng)*p[2],w]
        });
        q[4][rng.int(4)] += n % 3-1;
        let truth = power_ref(q);
        let f = |p: [i64;4]| p.map(|x| x as f64);
        assert_eq!(proved::power(f(q[0]),f(q[1]),f(q[2]),f(q[3]),f(q[4])),Some(truth),"{q:?}");
        count(3,truth);
    }
    for k in 0..4 {
        assert!(zeros[k] > 300 && decided[k] > 300,
            "predicate {k}: {} exactly zero and {} decided",zeros[k],decided[k]);
    }
}

/// `x` moved by up to two doubles either way.
fn nudged(rng: &mut Rng,x: f64) -> f64 {
    match rng.int(5) {
        0 => x,
        1 => x.next_up(),
        2 => x.next_down(),
        3 => x.next_up().next_up(),
        _ => x.next_down().next_down(),
    }
}

fn weighted(q: [f64;4]) -> Weighted { Weighted { p: [q[0],q[1],q[2]],w: q[3] } }

/// Doubles no integer reference reaches: points that are on a line, a plane, a circle or a
/// sphere as nearly as doubles round, moved by a few doubles, and a small lattice shifted off the
/// origin.  The filter fails on most, so the expansions answer, and the proved predicate says what
/// the answer is.
#[test]
fn the_kernels_exact_signs_are_the_proved_ones() {
    let mut rng = Rng::new(20261220);
    let before = exact_calls();
    let coordinate = |rng: &mut Rng| rng.uniform(-100.,100.);
    let mut filtered = 0;
    for n in 0..4000 {
        let lattice = n % 2 == 1;
        let unit = rng.uniform(0.5,2.);
        let grid = |rng: &mut Rng| (rng.int(7) as f64-3.)*unit+0.1;

        let flat = |rng: &mut Rng| -> Q { if lattice { [grid(rng),grid(rng)] }
            else { [coordinate(rng),coordinate(rng)] } };
        let (a,b) = (flat(&mut rng),flat(&mut rng));
        let t = rng.uniform(-2.,3.);
        let c: Q = if lattice { flat(&mut rng) }
            else { [0,1].map(|k| nudged(&mut rng,a[k]+t*(b[k]-a[k]))) };
        let truth = proved::orient2(a,b,c).expect("in range");
        let calls = exact_calls();
        assert_eq!(orient2(a,b,c),truth,"{a:?} {b:?} {c:?}");
        if exact_calls() == calls { filtered += 1; }
        assert_eq!(orient2_exact(a,b,c),truth,"{a:?} {b:?} {c:?}");

        let point = |rng: &mut Rng| -> P { if lattice { [grid(rng),grid(rng),grid(rng)] }
            else { [coordinate(rng),coordinate(rng),coordinate(rng)] } };
        let (a,b,c) = (point(&mut rng),point(&mut rng),point(&mut rng));
        let (s,t) = (rng.uniform(-2.,3.),rng.uniform(-2.,3.));
        let d: P = if lattice { point(&mut rng) }
            else { [0,1,2].map(|k| nudged(&mut rng,a[k]+s*(b[k]-a[k])+t*(c[k]-a[k]))) };
        let truth = proved::orient3(a,b,c,d).expect("in range");
        let calls = exact_calls();
        assert_eq!(orient(a,b,c,d),truth,"{a:?} {b:?} {c:?} {d:?}");
        if exact_calls() == calls { filtered += 1; }
        assert_eq!(orient_exact(a,b,c,d),truth,"{a:?} {b:?} {c:?} {d:?}");

        let (o,r) = ([coordinate(&mut rng),coordinate(&mut rng)],rng.uniform(1.,100.));
        let q: [Q;4] = [0;4].map(|_| {
            if lattice { return [grid(&mut rng),grid(&mut rng)]; }
            let at = rng.uniform(0.,std::f64::consts::TAU);
            [nudged(&mut rng,o[0]+r*at.cos()),nudged(&mut rng,o[1]+r*at.sin())]
        });
        let truth = proved::in_circle(q[0],q[1],q[2],q[3]).expect("in range");
        let calls = exact_calls();
        assert_eq!(in_circle(q[0],q[1],q[2],q[3]),truth,"{q:?}");
        if exact_calls() == calls { filtered += 1; }
        assert_eq!(in_circle_exact(q[0],q[1],q[2],q[3]),truth,"{q:?}");
    }
    for n in 0..1000 {
        // Five points weighted to be orthogonal to one sphere as nearly as doubles round, or five
        // of a lattice with whole weights.
        let lattice = n % 2 == 1;
        let (o,r2) = ([0;3].map(|_| coordinate(&mut rng)),rng.uniform(-1000.,1000.));
        let q: [[f64;4];5] = [0;5].map(|_| {
            if lattice { return [0;4].map(|_| rng.int(5) as f64-2.); }
            let p = [0;3].map(|_| coordinate(&mut rng));
            let apart = (0..3).map(|k| (p[k]-o[k])*(p[k]-o[k])).sum::<f64>();
            [p[0],p[1],p[2],nudged(&mut rng,apart-r2)]
        });
        let truth = proved::power(q[0],q[1],q[2],q[3],q[4]).expect("in range");
        let w = q.map(weighted);
        let calls = exact_calls();
        assert_eq!(power(w[0],w[1],w[2],w[3],w[4]),truth,"{q:?}");
        if exact_calls() == calls { filtered += 1; }
        assert_eq!(power_exact(w[0],w[1],w[2],w[3],w[4]),truth,"{q:?}");
    }
    let exact = exact_calls()-before;
    assert!(filtered > 1000,"the filters decided {filtered} of the 13000");
    assert!(exact > 13_000+5000,"the filters sent {} of the 13000 to the expansions",exact-13_000);
}

/// The proved predicates promise an answer in a range, and say so when they have none; the kernel
/// answers everywhere its expansions do.
#[test]
fn outside_its_range_a_proved_predicate_has_no_answer_and_the_kernel_has() {
    let (o,x,y,z) = ([0.;3],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]);
    assert_eq!(proved::orient3(o,x,y,z),Some(1));
    for far in [1e300,f64::INFINITY,f64::NAN] {
        assert_eq!(proved::orient3(o,x,y,[0.,0.,far]),None);
        assert_eq!(proved::orient2([0.;2],[1.,0.],[0.,far]),None);
        assert_eq!(proved::in_circle([far,0.],[1.,0.],[0.,1.],[0.;2]),None);
        assert_eq!(proved::power([0.;4],[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,1.,far],[0.5;4]),None);
    }
    // A product of two coordinates of 2^-300 is too small to be a factor of an exact product, so
    // the proved predicate declines; the determinant, 2^-900, is still a double, and the
    // expansions answer.
    let tiny = 2f64.powi(-300);
    let (a,b,c,d) = (o,[tiny,0.,0.],[0.,tiny,0.],[0.,0.,tiny]);
    assert_eq!(proved::orient3(a,b,c,d),None);
    assert_eq!(orient_exact(a,b,c,d),1);
    assert_eq!(orient_exact(a,c,b,d),-1);
    // The ends of the promised ranges answer.
    let (low,high) = (2f64.powi(-190),2f64.powi(190));
    assert!(proved::orient3([low,0.,0.],[high,low,0.],[0.,-high,high],[-high,-low,low]).is_some());
    assert!(proved::in_circle([high,low],[-low,high],[-high,-high],[low,-high]).is_some());
    let (low,high) = (2f64.powi(-109),2f64.powi(109));
    assert!(proved::power([high,low,0.,low],[low,high,0.,-high],[0.,low,high,0.],
        [-high,-high,-high,high],[low,low,low,low]).is_some());
    let (low,high) = (2f64.powi(-400),2f64.powi(400));
    assert_eq!(proved::orient2([-high,-high],[high,high],[0.,low]),Some(1));
}

/// `flat` on pieces of whole numbers and tolerances a whole number of eighths: whether
/// `|3P1 − 2P0 − P3|²` and `|3P2 − P0 − 2P3|²` are at most `16 tol²` is a comparison of integers,
/// and it is what `flat` answers, at equality too.  And a piece it passes is within the tolerance
/// of its chord at every one of 257 places along it, the piece's point less the chord's.
#[test]
fn a_cubic_the_proved_bound_passes_is_within_its_tolerance_of_its_chord() {
    let mut rng = Rng::new(0x5a6);
    let (mut passed,mut failed,mut edge) = (0,0,0);
    for round in 0..40_000 {
        let bound = [3,40,100_000][round%3];
        let p: [[i64;3];4] = std::array::from_fn(|_| std::array::from_fn(|_| int(&mut rng,bound)));
        let f = |a: usize,b: usize,c: usize| (0..3).map(|k| {
            let x = (3*p[b][k]-2*p[a][k]-p[c][k]) as i128;
            x*x
        }).sum::<i128>();
        let (f1,f2) = (f(0,1,3),f(3,2,0));
        // a tolerance near the bound, and every fourth round on it where it is a whole number of
        // eighths: 16 tol² = (eighths / 2)², so 4 · |F|² against eighths²
        let near = ((4*f1.max(f2)) as f64).sqrt();
        let eighths = (near as i128+[-1,0,1,2][rng.int(4)]).max(0);
        let tol = eighths as f64/8.;
        let within = 4*f1 <= eighths*eighths && 4*f2 <= eighths*eighths;
        if 4*f1.max(f2) == eighths*eighths { edge += 1 }
        let q = p.map(|x| x.map(|v| v as f64));
        assert_eq!(proved::flat(q[0],q[1],q[2],q[3],tol),Some(within),"{p:?} at {tol}");
        if !within { failed += 1; continue }
        passed += 1;
        for k in 0..=256 {
            let u = k as f64/256.;
            let (s,w) = (1.-u,[(1.-u)*(1.-u)*(1.-u),3.*(1.-u)*(1.-u)*u,3.*(1.-u)*u*u,u*u*u]);
            let stray = (0..3).map(|c| {
                let on = (0..4).map(|i| w[i]*q[i][c]).sum::<f64>();
                let d = on-(s*q[0][c]+u*q[3][c]);
                d*d
            }).sum::<f64>().sqrt();
            assert!(stray <= tol*(1.+1e-12)+1e-9*bound as f64,"{p:?}: {stray} past {tol} at {u}");
        }
    }
    assert!(passed > 5_000 && failed > 5_000 && edge > 100,"{passed} {failed} {edge}");
    // no answer where it has none to give, and none wrong
    let (o,x) = ([0.;3],[1.,0.,0.]);
    assert_eq!(proved::flat(o,o,x,x,-1.),None);
    assert_eq!(proved::flat(o,o,x,x,f64::NAN),None);
    assert_eq!(proved::flat([f64::INFINITY,0.,0.],o,x,x,1.),None);
    assert_eq!(proved::flat(o,[1e-200,0.,0.],x,x,1.),None);
    assert_eq!(proved::flat(o,o,o,o,0.),Some(true));
}
