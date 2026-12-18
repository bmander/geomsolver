//! The differential driver: one source, built twice — by `cargo` against `rust/cad-kernel` and by
//! Rattle against the port beside it — printing the bits of what each module computes over seeded
//! inputs.  The two outputs are compared byte for byte (`../compare.sh`): the port computes what
//! the kernel computes, or a line says where it does not.
use cad_kernel::util::expansion::Expansion;
use cad_kernel::util::fmath::Det;
use cad_kernel::util::interval::{minimum,Interval,Iv,Jet,Num};
use cad_kernel::util::linalg::{self,Mat};
use cad_kernel::util::model::Model;
use cad_kernel::util::predicates::{self,Weighted};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::roots;
use cad_kernel::util::space;
use cad_kernel::util::taylor::Tay;
use cad_kernel::util::union_find::UnionFind;

/// A running digest of the bits printed under one label (FNV-1a over the words), so a section of
/// thousands of values is one line, and a few samples of it are printed whole.
struct Digest { h: u64,n: u64 }

impl Digest {
    fn new() -> Digest { Digest {h:0xcbf2_9ce4_8422_2325,n:0} }
    fn word(&mut self,w: u64) {
        let mut w = w;
        for _ in 0..8 {
            self.h = (self.h ^ (w & 0xff)).wrapping_mul(0x0000_0100_0000_01b3);
            w >>= 8;
        }
        self.n += 1;
    }
    fn f(&mut self,x: f64) { self.word(x.to_bits()); }
    fn v(&mut self,x: &[f64]) { for &c in x { self.f(c); } }
    fn done(&self,label: &str) { println!("{label} n={} {}",self.n,hex(self.h)); }
}

fn hex(w: u64) -> String {
    let digits = b"0123456789abcdef";
    let mut s = String::new();
    for k in 0..16 { s.push(digits[((w >> (60-4*k)) & 0xf) as usize] as char); }
    s
}

fn show(label: &str,x: f64) { println!("{label} {}",hex(x.to_bits())); }

fn fmath() {
    let mut rng = Rng::new(0xf00d);
    let mut d = Digest::new();
    for i in 0..20000 {
        // angles of every size a drawing meets, and a few it does not
        let scale = [1e-9,1e-3,1.,10.,1e3,1e6][i % 6];
        let x = rng.uniform(-scale,scale);
        let (s,c) = x.dsin_cos();
        d.f(x.dsin()); d.f(x.dcos()); d.f(x.dtan()); d.f(s); d.f(c);
        d.f(x.datan()); d.f(x.dexp().min(1e300)); d.f(x.abs().dln()); d.f(x.abs().dlog10()); d.f(x.abs().dlog2());
        let y = rng.uniform(-scale,scale);
        d.f(y.datan2(x)); d.f(x.dhypot(y)); d.f(x.abs().dpowf(y.max(-50.).min(50.))); d.f(x.dpowi((i % 7) as i32-3));
        let u = rng.uniform(-1.,1.);
        d.f(u.dasin()); d.f(u.dacos());
    }
    d.done("fmath");
    show("fmath.sin(1)",1f64.dsin());
    show("fmath.cos(1e22)",1e22f64.dcos());
    show("fmath.atan2(1,-1)",1f64.datan2(-1.));
    show("fmath.exp(-745.2)",(-745.2f64).dexp());
    show("fmath.pow(2,0.5)",2f64.dpowf(0.5));
    show("fmath.hypot(3e200,4e200)",3e200f64.dhypot(4e200));
    show("fmath.f32.sin(0.5)",0.5f32.dsin() as f64);
}

fn point(rng: &mut Rng,r: f64) -> [f64;3] { [rng.uniform(-r,r),rng.uniform(-r,r),rng.uniform(-r,r)] }

fn space() {
    let mut rng = Rng::new(0x5ace);
    let mut d = Digest::new();
    let mut grid = space::Grid::new(0.5);
    for i in 0..5000 {
        let (a,b,c,p) = (point(&mut rng,10.),point(&mut rng,10.),point(&mut rng,10.),point(&mut rng,10.));
        d.v(&space::cross(a,b)); d.f(space::dot(a,b)); d.f(space::norm(a)); d.f(space::length(a));
        d.v(&space::unit(a)); d.v(&space::lerp(a,b,rng.next()));
        let (u,v) = space::across(a); d.v(&u); d.v(&v);
        d.v(&space::closest_on_segment(p,a,b)); d.v(&space::nearest_on_lines(a,b,c,p));
        d.f(space::segment_distance(p,a,b)); d.f(space::altitude(a,b,c));
        if let Some((o,n)) = space::orthocentre(a,b,c,[rng.next(),rng.next(),rng.next()]) { d.v(&o); d.v(&n); }
        if let Some(n) = space::triangle_normal(a,b,c) { d.v(&n); }
        let (q,region) = space::closest_on_triangle(p,a,b,c);
        d.v(&q);
        d.word(match region { space::Region::Vertex(k) => k as u64,space::Region::Edge(k) => 8+k as u64,space::Region::Face => 16 });
        d.word(space::degenerate(a,b,c) as u64);
        grid.insert(a,i as u32);
    }
    let packed = grid.pack();
    for _ in 0..500 {
        let p = point(&mut rng,10.);
        let (mut near,mut dense) = (Vec::new(),Vec::new());
        grid.around(p,|id| near.push(id));
        let k = packed.key(p);
        packed.in_keys([k[0]-1,k[1]-1,k[2]-1],[k[0]+1,k[1]+1,k[2]+1],|id| dense.push(id));
        near.sort(); dense.sort();
        d.word(near.len() as u64);
        for id in near { d.word(id as u64); }
        for id in dense { d.word(id as u64); }
    }
    let (eye,up) = space::eye(0.7,0.3);
    d.v(&eye); d.v(&up);
    d.done("space");
}

fn iv(d: &mut Digest,r: Result<Interval,cad_kernel::util::interval::Error>) {
    match r {
        Ok(i) => d.v(&i.bounds()),
        Err(e) => d.word(0xe000+e as u64),
    }
}

fn interval() {
    let mut rng = Rng::new(0x1a7e);
    let mut d = Digest::new();
    for i in 0..5000 {
        let scale = [1e-6,1.,1e3][i % 3];
        let (p,q,r,s) = (rng.uniform(-scale,scale),rng.uniform(-scale,scale),rng.uniform(-scale,scale),rng.uniform(-scale,scale));
        let (a,b) = (Interval::new(p.min(q),p.max(q)).unwrap(),Interval::new(r.min(s),r.max(s)).unwrap());
        iv(&mut d,a.add(b)); iv(&mut d,a.sub(b)); iv(&mut d,a.mul(b)); iv(&mut d,a.div(b));
        iv(&mut d,a.square()); iv(&mut d,a.sqrt()); d.f(a.mid()); d.v(&a.neg().bounds());
        match a.sin_cos_periodic() { Ok((s,c)) => { d.v(&s.bounds()); d.v(&c.bounds()); } Err(e) => d.word(0xe000+e as u64) }
        match a.sin_cos() { Ok((s,c)) => { d.v(&s.bounds()); d.v(&c.bounds()); } Err(e) => d.word(0xe000+e as u64) }
        // the same arithmetic through `Num`, over intervals and over jets of them
        let (x,y) = (Iv::new(p,q),Iv::new(r,s));
        let z = (x*y+x/y-y).scaled(0.25)+Iv::point(p).hull(y).meet(x);
        d.f(z.lo()); d.f(z.hi());
        let j = Jet::at(x)*Jet::at(x)+Jet::<Iv>::of(r)*Jet::at(x);
        let (js,jc) = j.sin_cos();
        for part in [j.v,j.d,j.dd,js.v,js.d,jc.dd] { d.f(part.lo()); d.f(part.hi()); }
    }
    d.done("interval");
    // a global minimum enclosed: x⁴ − 3x² + x over [−2, 2]
    let f = |x: Interval| -> Result<Interval,cad_kernel::util::interval::Error> {
        let x2 = x.square()?;
        x2.square()?.sub(x2.mul(Interval::point(3.)?)?)?.add(x)
    };
    let options = minimum::Options {value_tolerance:1e-9,max_evaluations:4000};
    match minimum::enclose(Interval::new(-2.,2.).unwrap(),f,options) {
        Ok(m) => {
            let [lo,hi] = m.value.bounds();
            show("minimum.lo",lo); show("minimum.hi",hi); show("minimum.witness",m.witness);
            println!("minimum.evaluations {} converged {}",m.evaluations,m.status == minimum::Status::Converged);
        }
        Err(_) => println!("minimum failed"),
    }
}

fn predicates() {
    let mut rng = Rng::new(0xbeef);
    let mut d = Digest::new();
    let before = predicates::exact_calls();
    for i in 0..4000 {
        let (a,b,c) = (point(&mut rng,1.),point(&mut rng,1.),point(&mut rng,1.));
        // a fourth point in the plane of the three to the last bit or near it: the filter fails
        let (s,t) = (rng.next(),rng.next());
        let mut e = [0.;3];
        for k in 0..3 { e[k] = a[k]+s*(b[k]-a[k])+t*(c[k]-a[k]); }
        if i % 4 == 0 { e = point(&mut rng,1.); }
        d.word(predicates::orient(a,b,c,e) as u8 as u64);
        d.word(predicates::orient_exact(a,b,c,e) as u8 as u64);
        let w = |p: [f64;3],w: f64| Weighted {p,w};
        let f = point(&mut rng,1.);
        d.word(predicates::power(w(a,0.),w(b,0.1*s),w(c,0.),w(e,0.1*t),w(f,0.)) as u8 as u64);
        let (p,q) = ([a[0],a[1]],[b[0],b[1]]);
        let on = [p[0]+s*(q[0]-p[0]),p[1]+s*(q[1]-p[1])];
        d.word(predicates::orient2(p,q,on) as u8 as u64);
        d.word(predicates::orient2(p,q,[c[0],c[1]]) as u8 as u64);
        d.word(predicates::in_circle(p,q,[c[0],c[1]],on) as u8 as u64);
    }
    // a lattice: every test degenerate, every answer exact
    for i in 0..5 { for j in 0..5 { for k in 0..5 {
        let p = [i as f64*0.1,j as f64*0.1,k as f64*0.1];
        d.word(predicates::orient([0.,0.,0.],[0.1,0.,0.],[0.,0.1,0.],p) as u8 as u64);
        d.word(predicates::orient2([0.,0.],[0.3,0.3],[p[0],p[1]]) as u8 as u64);
        d.word(predicates::in_circle([0.,0.],[0.4,0.],[0.4,0.4],[p[0],p[1]]) as u8 as u64);
    } } }
    d.word(predicates::exact_calls()-before);
    d.done("predicates");
    let mut d = Digest::new();
    for _ in 0..2000 {
        let (a,b,c,e) = (rng.uniform(-1.,1.),rng.uniform(-1e-8,1e-8),rng.uniform(-1e8,1e8),rng.next());
        let x = Expansion::product(a,c).add(&Expansion::diff(b,e)).mul(&Expansion::product(e,b).sub(&Expansion::from(a)));
        d.v(x.parts()); d.f(x.estimate()); d.word(x.sign() as u8 as u64);
    }
    d.done("expansion");
}

fn roots() {
    let mut rng = Rng::new(0x2007);
    let mut d = Digest::new();
    for _ in 0..2000 {
        let (a,b,c) = (rng.uniform(-2.,2.),rng.uniform(-5.,5.),rng.uniform(-2.,2.));
        let q = roots::quadratic(a,b,c);
        d.word(q.len() as u64); d.v(&q);
        // a cubic with a root in [0, 3]
        let f = |x: f64| x*x*x-a*x-2.-c;
        let (fa,fb) = (f(-1.),f(4.));
        if fa*fb < 0. { d.f(roots::bracketed_root(|x| Some(f(x)),-1.,fa,4.,fb,1e-12)); }
        let least = roots::brent(&|x: f64| (x-a).dcos()+0.1*x*x,-3.,3.,1e-10,100,|_,_| false);
        d.f(least.at); d.f(least.value);
        let ts: Vec<f64> = (0..33).map(|i| -4.+0.25*i as f64).collect();
        let g = |t: f64| (t-b).dsin()*(t*t-c*c);
        let dg = |t: f64| (t-b).dcos()*(t*t-c*c)+(t-b).dsin()*2.*t;
        let fs: Vec<f64> = ts.iter().map(|&t| g(t)).collect();
        for r in roots::sampled_roots(g,dg,&ts,&fs,1e-9,1e-12) { d.f(r.at); d.word(r.touch as u64); }
        let rows = [point(&mut rng,1.),point(&mut rng,1.)];
        if let Some(step) = roots::least_norm_step(&rows,&[a,c]) { d.v(&step); }
    }
    let (lo,hi) = roots::bisect(0.,2.,|a: f64,b: f64| 0.5*(a+b),|a: f64,b: f64| b-a > 1e-13,|x: f64| x*x < 2.);
    d.f(lo); d.f(hi);
    d.done("roots");
}

fn matrix(rng: &mut Rng,rows: usize,cols: usize) -> Mat {
    let mut m = Mat::zeros(rows,cols);
    for i in 0..rows { for j in 0..cols { m.set(i,j,rng.uniform(-1.,1.)); } }
    m
}

fn mat(d: &mut Digest,m: &Mat,rows: usize,cols: usize) { for i in 0..rows { for j in 0..cols { d.f(m.at(i,j)); } } }

fn linalg() {
    let mut rng = Rng::new(0x11a1);
    let mut d = Digest::new();
    for round in 0..60 {
        let (m,n) = (3+round % 7,2+round % 5);
        let mut a = matrix(&mut rng,m,n);
        // a dependent row now and then, so rank is not always full
        if round % 3 == 0 { for j in 0..n { let v = a.at(0,j)+2.*a.at(1,j); a.set(m-1,j,v); } }
        let (rank,perm) = linalg::rrqr(&a,1e-12);
        d.word(rank as u64); for p in perm { d.word(p as u32 as u64); }
        d.word(linalg::rank_rrqr(&a.transpose(),1e-12) as u64);
        let b: Vec<f64> = (0..m).map(|_| rng.uniform(-1.,1.)).collect();
        let (x,r) = linalg::min_norm_solve(&a,&b,1e-12);
        d.v(&x); d.word(r as u64);
        let s = linalg::svd(&a,true);
        d.v(&s.s);
        let rn = linalg::rank_and_nullspace(&a,1e-10);
        d.word(rn.rank as u64);
        // a symmetric matrix: AᵀA
        let mut g = Mat::zeros(n,n);
        for i in 0..n { for j in 0..n { let (ci,cj) = (a.col(i),a.col(j)); g.set(i,j,linalg::dot(&ci,&cj)); } }
        d.v(&linalg::sym_eigenvalues(&g));
        let (values,vectors) = linalg::sym_eigen(&g);
        d.v(&values); mat(&mut d,&vectors,n,n);
        // a square system by LU
        let k = n+1;
        let sq = matrix(&mut rng,k,k);
        let mut lu: Vec<f64> = Vec::new();
        for i in 0..k { for j in 0..k { lu.push(sq.at(i,j)); } }
        let mut rhs: Vec<f64> = (0..k).map(|_| rng.uniform(-1.,1.)).collect();
        let mut piv = Vec::new();
        let mut copy = lu.clone();
        d.word(linalg::lu_factor(k,&mut copy,&mut piv) as u64);
        d.word(linalg::lu_det_sign(k,&copy,&piv) as u8 as u64);
        d.word(linalg::lu_solve(k,&mut lu,&mut rhs) as u64);
        d.v(&rhs);
        let cols: Vec<Vec<f64>> = (0..n).map(|j| a.col(j)).collect();
        for q in linalg::orthonormalize(&cols,1e-10) { d.v(&q); }
        d.v(&a.mul_vec(&x)); d.v(&a.mul_t_vec(&b)); d.f(linalg::norm(&b)); d.f(linalg::absmax(&b));
    }
    d.done("linalg");
}

fn series() {
    let mut rng = Rng::new(0x7a71);
    let mut d = Digest::new();
    for _ in 0..300 {
        let p = point(&mut rng,1.);
        let x: [Tay<f64>;3] = [Tay::var(0,p[0]),Tay::var(1,p[1]),Tay::var(2,p[2])];
        let f = (x[0]*x[1]+x[2]).sin_cos().0/(Tay::constant(2.)+x[2]*x[2]).sqrt()+x[1].scaled(0.5);
        d.v(&f.c);
        let m: [Model;3] = [Model::var(0,p[0],0.1),Model::var(1,p[1],0.1),Model::var(2,p[2],0.1)];
        let g = (m[0]*m[1]+m[2]).sin_cos().0*(Model::constant(2.)+m[2]*m[2]).sqrt()-m[1].times(0.5);
        d.v(&g.c); d.f(g.r);
        let range = g.range();
        d.f(range.lo()); d.f(range.hi());
        let at = g.at([0.3,-0.2,0.9]);
        d.f(at.lo()); d.f(at.hi());
    }
    d.done("series");
}

fn sets() {
    let mut rng = Rng::new(0x0f1d);
    let mut d = Digest::new();
    let n = 2000;
    let mut u = UnionFind::new(n);
    for _ in 0..1500 { let (a,b) = (rng.int(n),rng.int(n)); u.union(a,b); }
    let (labels,k) = u.labels();
    d.word(k as u64);
    for l in labels { d.word(l as u64); }
    for i in 0..n { d.word(u.find(i) as u64); }
    for s in rng.sample(100,20) { d.word(s as u64); }
    for _ in 0..200 { d.f(rng.normal(1.,2.)); d.word(rng.choice(&[3u64,5,8,13])); }
    d.done("sets");
}

fn main() {
    fmath();
    space();
    interval();
    predicates();
    roots();
    linalg();
    series();
    sets();
}
