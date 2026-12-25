//! NOT FOR MERGING: every nearest-point query of the solids the suite builds, against brute force
//! (`CENSUS=dir`; `census/README.md`).
use crate::geom::{Curve,Surface,V};
use crate::query::{Feature,Located,Place};
use crate::topo::{Brep,EdgeCurve};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};
use std::collections::{BTreeMap,BTreeSet};
use std::io::Write;
use std::sync::Mutex;
type Uv = [f64;2];
/// The stated bars, in parts of the patch's diagonal: the census's, and the kernel's own `NEAR`.
const BAR: f64 = 1e-9;
const SIX: f64 = 1e-6;
const NEAR: f64 = 1e-3;
const N: usize = 40;
const GROUPS: [&str;4] = ["on","near","mid","far"];

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 { self.0 = self.0.wrapping_add(0x9E3779B97F4A7C15); let mut z = self.0;
        z = (z^(z>>30)).wrapping_mul(0xBF58476D1CE4E5B9); z = (z^(z>>27)).wrapping_mul(0x94D049BB133111EB); z ^= z>>31;
        (z>>11) as f64/(1u64<<53) as f64 }
    fn in_(&mut self,a: f64,b: f64) -> f64 { a+(b-a)*self.next() }
}
fn hash(s: &str) -> u64 { s.bytes().fold(0xcbf29ce484222325,|h,b| (h^b as u64).wrapping_mul(0x100000001b3)) }

/// Its kind, told apart by what its search meets: rational, a row collapsed to a point, a seam, a crease.
fn curve_kind(c: &Curve) -> String {
    match c { Curve::BSpline(b) => format!("bspline{}{}",if b.weights.is_some() {",rational"} else {""},if b.periodic {",periodic"} else {""}),
        Curve::Affine(m) => format!("affine({})",curve_kind(&m.of)),Curve::Defined(d) => format!("defined:{}",d.kind()),
        Curve::Traced(t) => format!("traced{}",if t.closed {",closed"} else {""}),_ => c.kind().to_string() }
}
fn net_kind(n: &crate::nurbs::Net) -> String {
    let [[u0,u1],[v0,v1]] = n.domain();
    let l = n.poles.iter().flatten().fold(0f64,|m,p| m.max(distance(*p,n.poles[0][0]))).max(1e-300);
    let at = |k: usize,x: f64,y: f64| if k == 0 { n.point(x,y) } else { n.point(y,x) };
    let (mut pole,mut seam) = (false,false);
    for (k,[a,z],[c,d]) in [(0,[u0,u1],[v0,v1]),(1,[v0,v1],[u0,u1])] {
        let run: Vec<f64> = (0..=8).map(|i| c+(d-c)*i as f64/8.).collect();
        for e in [a,z] { pole |= run.iter().all(|&y| distance(at(k,e,y),at(k,e,c)) <= 1e-9*l) }
        seam |= run.iter().all(|&y| distance(at(k,a,y),at(k,z,y)) <= 1e-9*l) && !run.iter().all(|&y| distance(at(k,a,y),at(k,0.5*(a+z),y)) <= 1e-9*l);
    }
    format!("net{}{}{}{}",if n.weights.is_some() {",rational"} else {",plain"},if pole {",pole"} else {""},if seam {",seam"} else {""},
        if n.kinks(0).is_empty() && n.kinks(1).is_empty() {""} else {",kinked"})
}
fn kind(s: &Surface) -> String {
    match s { Surface::BSpline(_,n) => net_kind(n),Surface::Offset(_,n,_) => format!("offset({})",net_kind(n)),
        Surface::Defined(_,d) => format!("defined:{}",d.kind()),Surface::Affine(m) => format!("affine({})",kind(&m.of)),
        Surface::Extrusion(_,c) => format!("extrusion({})",curve_kind(c)),Surface::Revolution(_,c) => format!("revolution({})",curve_kind(c)),
        Surface::Tube(_,c,_) => format!("tube({})",curve_kind(c)),_ => s.kind().to_string() }
}
/// Straight and unbounded along `v`.
fn straight(s: &Surface) -> bool { match s { Surface::Cylinder(..) | Surface::Cone(..) | Surface::Extrusion(..) => true,Surface::Affine(m) => straight(&m.of),_ => false } }
fn period(c: &Curve) -> Option<[f64;2]> { match c { Curve::BSpline(b) => Some(b.domain()),Curve::Affine(m) => { let [a,b] = period(&m.of)?; let g = |t: f64| m.at[0]*t+m.at[1]; let (a,b) = (g(a),g(b)); Some([a.min(b),a.max(b)]) },_ => c.period().map(|p| [0.,p]) } }
fn domain(s: &Surface,face: [Uv;2]) -> [[f64;2];2] {
    let f = [[face[0][0],face[1][0]],[face[0][1],face[1][1]]];
    match s { Surface::Plane(_) => f,Surface::Cylinder(..) | Surface::Cone(..) => [[0.,std::f64::consts::TAU],f[1]],
        Surface::Extrusion(_,c) => [period(c).unwrap_or(f[0]),f[1]],Surface::Affine(m) => domain(&m.of,face),
        _ => crate::query::domain(s).unwrap_or(f) }
}
fn cuts([a,z]: [f64;2],breaks: Vec<f64>,n: usize) -> Vec<f64> {
    let mut at = vec![a,z];
    at.extend(breaks.into_iter().filter(|&x| x > a && x < z));
    at.sort_by(f64::total_cmp); at.dedup();
    let spans = at.len()-1;
    let each = (n/spans).clamp(3,n);
    let mut out: Vec<f64> = at.windows(2).flat_map(|w| (0..each).map(move |i| w[0]+(w[1]-w[0])*i as f64/each as f64)).collect();
    out.push(z);
    if out.len() > 260 { let k = out.len().div_ceil(260); let l = out.len(); out = out.into_iter().enumerate().filter(|(i,_)| i%k == 0 || i+1 == l).map(|x| x.1).collect() }
    out
}

/// A thing sampled: its points on a grid, and its point at any parameters inside.
struct Brute<'a> { u: Vec<f64>,v: Vec<f64>,x: Vec<V>,point: &'a (dyn Fn(Uv) -> V+'a),straight: bool,rates: Vec<(V,V)>,far: Vec<V> }
impl<'a> Brute<'a> {
    fn new(u: Vec<f64>,v: Vec<f64>,point: &'a (dyn Fn(Uv) -> V+'a),straight: bool) -> Self {
        // (a line in `v`: its foot in closed form, one column of points and their rate)
        if straight {
            let (a,b) = (v[0],*v.last().unwrap());
            let rates: Vec<(V,V)> = u.iter().map(|&u| { let (p,q) = (point([u,a]),point([u,b])); (p,scale(sub(q,p),1./(b-a))) }).collect();
            return Brute {x:rates.iter().map(|r| r.0).collect(),far:u.iter().map(|&u| point([u,b])).collect(),u,v:vec![a],point,straight,rates}
        }
        let x = u.iter().flat_map(|&u| v.iter().map(move |&v| [u,v])).map(point).collect();
        Brute {u,v,x,point,straight,rates:vec![],far:vec![]}
    }
    fn size(&self) -> f64 {
        let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
        for p in self.x.iter().chain(&self.far) { for k in 0..3 { if p[k].is_finite() { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]) } } }
        distance(lo,hi)
    }
    /// Compass search from `at`, steps `h`: the distance and the parameters it comes to rest at.
    fn descend(&self,p: V,mut at: Uv,mut h: Uv) -> (f64,Uv) {
        let (ul,uh,vl,vh) = (self.u[0],*self.u.last().unwrap(),self.v[0],*self.v.last().unwrap());
        let fix = |uv: Uv| if self.straight { let (a,b) = ((self.point)([uv[0],0.]),(self.point)([uv[0],1.])); let r = sub(b,a); [uv[0],dot(sub(p,a),r)/dot(r,r)] } else { uv };
        let far = |uv: Uv| { let d = distance((self.point)(uv),p); if d.is_finite() { d } else { f64::INFINITY } };
        at = fix(at);
        let mut d = far(at);
        let ways: &[[f64;2]] = if self.straight || self.v.len() == 1 { &[[1.,0.],[-1.,0.]] } else { &[[1.,0.],[-1.,0.],[0.,1.],[0.,-1.],[1.,1.],[-1.,-1.],[1.,-1.],[-1.,1.]] };
        for _ in 0..34 {
            for _ in 0..40 {
                let mut to = (d,at);
                for w in ways {
                    let mut q = [(at[0]+w[0]*h[0]).clamp(ul,uh),if self.straight { at[1] } else { (at[1]+w[1]*h[1]).clamp(vl,vh) }];
                    q = fix(q);
                    let e = far(q);
                    if e < to.0 { to = (e,q) }
                }
                if !(to.0 < d) { break }
                (d,at) = to;
            }
            h = h.map(|x| x/2.);
        }
        (d,at)
    }
    fn nearest(&self,p: V,seeds: usize) -> (f64,Uv) {
        let (nu,nv) = (self.u.len(),self.v.len());
        let d: Vec<f64> = if self.straight { self.rates.iter().map(|(a,r)| { let t = dot(sub(p,*a),*r)/dot(*r,*r); distance(p,add(*a,scale(*r,t))) }).collect() }
            else { self.x.iter().map(|x| { let d = distance(*x,p); if d.is_finite() { d } else { f64::INFINITY } }).collect() };
        let mut low: Vec<(f64,usize,usize)> = Vec::new();
        for i in 0..nu { for j in 0..nv {
            let here = d[i*nv+j];
            let mut least = true;
            for a in i.saturating_sub(1)..=(i+1).min(nu-1) { for b in j.saturating_sub(1)..=(j+1).min(nv-1) { least &= d[a*nv+b] >= here } }
            if least { low.push((here,i,j)) }
        } }
        low.sort_by(|a,b| a.0.total_cmp(&b.0));
        let mut best = (f64::INFINITY,[self.u[0],self.v[0]]);
        for &(g,i,j) in low.iter().take(seeds) {
            // (a seed farther than the found foot by more than it could come nearer over its cell is passed)
            let gap = |a: usize,b: usize| distance(self.x[a],self.x[b]);
            let cell = (if i+1 < nu { gap((i+1)*nv+j,i*nv+j) } else if i > 0 { gap((i-1)*nv+j,i*nv+j) } else { 0. })+(if j+1 < nv { gap(i*nv+j+1,i*nv+j) } else if j > 0 { gap(i*nv+j-1,i*nv+j) } else { 0. });
            if g-3.*cell > best.0 { continue }
            let step = |t: &[f64],i: usize| if t.len() < 2 { 0. } else if i+1 < t.len() { t[i+1]-t[i] } else { t[i]-t[i-1] };
            let r = self.descend(p,[self.u[i],self.v[j]],[step(&self.u,i),step(&self.v,j)]);
            if r.0 < best.0 { best = r }
        }
        best
    }
}

#[derive(Default)]
struct Tally { n: usize,miss: usize,six: usize,past: usize,worst: f64,frac: f64,short: usize,blind: usize,none: usize,at: String }
impl Tally {
    /// `got` the query's distance, `want` brute force's, `l` the size; `rest` where the query's own answer runs on to.
    fn put(&mut self,got: f64,want: f64,l: f64,rest: impl FnOnce() -> f64,at: impl FnOnce() -> String) -> bool {
        self.n += 1;
        if !got.is_finite() { self.none += 1; return false }
        if got < want-BAR*l { self.blind += 1 }
        let by = got-want;
        if !(by > BAR*l) { return false }
        self.miss += 1;
        if by > SIX*l { self.six += 1 }
        if by > NEAR*l { self.past += 1 }
        if rest() < got-BAR*l { self.short += 1 }
        if by > self.worst { self.worst = by; self.frac = by/l; self.at = at() }
        true
    }
}

static SEEN: Mutex<BTreeMap<String,usize>> = Mutex::new(BTreeMap::new());
static KEYS: Mutex<BTreeSet<u64>> = Mutex::new(BTreeSet::new());
static OUT: Mutex<()> = Mutex::new(());
thread_local! { static BUSY: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }

fn env(k: &str,d: usize) -> usize { std::env::var(k).ok().and_then(|x| x.parse().ok()).unwrap_or(d) }
fn write(dir: &str,file: &str,text: &str) {
    let _g = OUT.lock().unwrap_or_else(|e| e.into_inner());
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(format!("{dir}/{file}")) { let _ = f.write_all(text.as_bytes()); }
}
/// Whether test `t` has room for another of kind `k`, and the thing `key` was not met before.
fn room(t: &str,k: &str,key: u64,cap: usize) -> bool {
    let mut seen = SEEN.lock().unwrap_or_else(|e| e.into_inner());
    let c = seen.entry(format!("{t}|{k}")).or_default();
    if *c >= cap || !KEYS.lock().unwrap_or_else(|e| e.into_inner()).insert(key) { return false }
    *c += 1;
    true
}

/// Called where a solid passes its check.
pub(crate) fn solid(b: &Brep) {
    let Ok(dir) = std::env::var("CENSUS") else { return };
    let Some(test) = std::thread::current().name().filter(|n| *n != "main" || std::env::var("CENSUS_MAIN").is_ok()).map(str::to_string) else { return };
    if BUSY.get() || b.faces().is_empty() { return }
    // (its own thread: no warm start, no work charged to the build)
    let r = std::thread::scope(|s| std::thread::Builder::new().stack_size(64<<20).spawn_scoped(s,|| { BUSY.set(true); read(b,&test,&dir) }).unwrap().join());
    if r.is_err() { write(&dir,"panics.txt",&format!("{test}\n")) }
}

fn sig(ps: &[V]) -> u64 { let l = ps.iter().flatten().fold(1e-9f64,|m,x| m.max(x.abs())); hash(&ps.iter().flatten().map(|x| format!("{:.0},",x/l*1e7)).collect::<String>()) }

fn read(b: &Brep,test: &str,dir: &str) {
    let at = Located::new(b,crate::geom::tolerance(b.size()));
    let cap = env("CENSUS_CAP",2);
    let row = |q: &str,k: &str,key: u64,g: usize,l: f64,t: &Tally| if t.n > 0 {
        write(dir,"rows.tsv",&format!("{q}\t{k}\t{key:016x}\t{}\t{l:.6e}\t{}\t{}\t{}\t{:.6e}\t{:.3e}\t{}\t{}\t{}\t{test}\t{}\t{}\n",GROUPS[g],t.n,t.miss,t.past,t.worst,t.frac,t.short,t.blind,t.none,t.at,t.six)) };
    for (fi,f) in b.faces().iter().enumerate() {
        let s = &f.surface;
        let k = kind(s);
        let bx = at.parameter_box(fi);
        let dom = domain(s,bx);
        if !dom.iter().flatten().all(|x| x.is_finite()) || dom.iter().any(|d| !(d[1] > d[0])) { continue }
        let mid = |a: f64,b: f64| s.point([dom[0][0]+(dom[0][1]-dom[0][0])*a,dom[1][0]+(dom[1][1]-dom[1][0])*b]);
        let key = sig(&[mid(0.13,0.21),mid(0.71,0.37),mid(0.42,0.83),mid(0.93,0.64)])^hash(&k);
        let closed = matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..));
        if closed && key%8 != 0 { continue }
        if !room(test,&k,key,cap) { continue }
        let n = if closed { 24 } else { 56 };
        let point = |uv: Uv| s.point(uv);
        let g = Brute::new(cuts(dom[0],s.breaks(0,dom[0]),n),cuts(dom[1],s.breaks(1,dom[1]),n),&point,straight(s));
        let l = g.size();
        if !(l > 0. && l.is_finite()) { continue }
        let points = points(&mut Rng(key),&g,l,&|uv| { let (_,a,b) = s.d1(uv); let n = cross(a,b); let m = norm(n); if m > 0. { scale(n,1./m) } else { [0.,0.,1.] } },dom);
        let mut tallies: BTreeMap<(&str,usize),Tally> = BTreeMap::new();
        for (gi,p,hint) in &points {
            let want = g.nearest(*p,10);
            let mut ask = |q: &'static str,uv: Uv| {
                let got = distance(s.point(uv),*p);
                let missed = tallies.entry((q,*gi)).or_default().put(got,want.0,l,|| g.descend(*p,[uv[0].clamp(dom[0][0],dom[0][1]),uv[1].clamp(dom[1][0],dom[1][1])],[(dom[0][1]-dom[0][0])*1e-4,(dom[1][1]-dom[1][0])*1e-4]).0,
                    || format!("p={p:?} uv={uv:?} d={got:e} nearer={:?} d={:e}",want.1,want.0));
                if missed && q == "inverse" { write(dir,"points.tsv",&format!("{k}\t{key:016x}\t{test}\t{}\t{l:e}\t{p:?}\t{uv:?}\t{got:e}\t{:?}\t{:e}\n",GROUPS[*gi],want.1,want.0)) }
                missed
            };
            let mut missed = ask("inverse",s.inverse(*p));
            missed |= ask("inverse, cold",crate::util::warm::fresh(|| s.inverse(*p)));
            missed |= ask("Located::uv",crate::util::warm::fresh(|| at.uv(fi,*p)));
            if *gi < 2 { ask("inverse_near",crate::util::warm::fresh(|| s.inverse_near(*p,*hint))); }
            if missed && matches!(s,Surface::BSpline(..) | Surface::Offset(..)) {
                let (Surface::BSpline(_,n) | Surface::Offset(_,n,_)) = s else { unreachable!() };
                let off = if let Surface::Offset(_,_,d) = s { *d } else { 0. };
                let name = format!("net-{key:016x}.txt");
                if !std::path::Path::new(&format!("{dir}/{name}")).exists() {
                    write(dir,&name,&format!("kind {k}\ntest {test}\noffset {off:?}\ndu {} dv {}\nuknots {:?}\nvknots {:?}\npoles {:?}\nweights {:?}\n",n.du,n.dv,n.uknots,n.vknots,n.poles,n.weights));
                }
            }
        }
        for ((q,gi),t) in &tallies { row(q,&k,key,*gi,l,t) }
    }
    let ends = |e: &crate::topo::Edge| e.t;
    for (ei,e) in b.edges().iter().enumerate() {
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let k = curve_kind(c);
        let t = ends(e);
        let mid = |a: f64| c.point(t[0]+(t[1]-t[0])*a);
        let key = sig(&[mid(0.),mid(0.31),mid(0.67),mid(1.)])^hash(&k);
        if matches!(c,Curve::Line {..} | Curve::Circle(..)) && key%16 != 0 { continue }
        if !room(test,&format!("curve {k}"),key,cap) { continue }
        let point = |uv: Uv| c.point(uv[0]);
        let g = Brute::new(cuts(t,c.breaks(t),250),vec![0.],&point,false);
        let l = g.size();
        if !(l > 0. && l.is_finite()) { continue }
        let mut rng = Rng(key);
        let (r0,r1) = (rng.next(),rng.next());
        let points = points(&mut rng,&g,l,&|uv| { let (_,d) = c.d1(uv[0]); let w = cross(d,[r0-0.5,r1-0.5,0.7]); let m = norm(w); if m > 0. { scale(w,1./m) } else { [0.,0.,1.] } },[t,[0.,0.]]);
        let mut tallies: BTreeMap<(&str,usize),Tally> = BTreeMap::new();
        for (gi,p,_) in &points {
            let want = g.nearest(*p,10);
            let i = c.inverse(*p);
            for (q,i,got) in [("Curve::inverse",i,distance(c.point(i),*p)),{ let (i,d) = at.nearest(ei as u32,*p); ("Located::nearest",i,d) }] {
                let missed = tallies.entry((q,*gi)).or_default().put(got,want.0,l,|| g.descend(*p,[i.clamp(t[0],t[1]),0.],[(t[1]-t[0])*1e-4,0.]).0,
                    || format!("p={p:?} t={i:?} d={got:e} nearer={:?} d={:e} span={t:?}",want.1[0],want.0));
                if missed { write(dir,"points.tsv",&format!("{q} {k}\t{key:016x}\t{test}\t{}\t{l:e}\t{p:?}\t{i:?}\t{got:e}\t{:?}\t{:e}\n",GROUPS[*gi],want.1[0],want.0)) }
            }
        }
        for ((q,gi),t) in &tallies { row(q,&k,key,*gi,l,t) }
    }
    body(b,&at,test,dir,&row);
}

fn points(rng: &mut Rng,g: &Brute,l: f64,normal: &dyn Fn(Uv) -> V,dom: [[f64;2];2]) -> Vec<(usize,V,Uv)> {
    let mut out = Vec::new();
    let mut mid = [0.;3];
    for p in &g.x { mid = add(mid,scale(*p,1./g.x.len() as f64)) }
    for gi in 0..4 { for _ in 0..N {
        let uv = [rng.in_(dom[0][0],dom[0][1]),rng.in_(dom[1][0],dom[1][1])];
        let q = (g.point)(uv);
        let hint = [(uv[0]+0.02*(dom[0][1]-dom[0][0])*rng.in_(-1.,1.)).clamp(dom[0][0],dom[0][1]),(uv[1]+0.02*(dom[1][1]-dom[1][0])*rng.in_(-1.,1.)).clamp(dom[1][0],dom[1][1])];
        let off = l*10f64.powf(rng.in_(-4.,-1.))*if rng.next() < 0.5 { -1. } else { 1. };
        let box_: V = std::array::from_fn(|k| mid[k]+l*rng.in_(-1.,1.)*if gi == 2 { 0.75 } else { 10. });
        let p = match gi { 0 => q,1 => add(q,scale(normal(uv),off)),_ => box_ };
        if p.iter().all(|x| x.is_finite()) { out.push((gi,p,hint)) }
    } }
    out
}

/// The nearest point of a whole solid, over its trimmed faces and its edges.
fn body(b: &Brep,at: &Located,test: &str,dir: &str,row: &dyn Fn(&str,&str,u64,usize,f64,&Tally)) {
    if b.faces().len() > env("CENSUS_FACES",80) { return }
    let kinds: BTreeSet<String> = b.faces().iter().map(|f| kind(&f.surface)).collect();
    let set = kinds.iter().cloned().collect::<Vec<_>>().join(" ");
    let key = sig(&b.vertices().iter().take(24).map(|v| v.p).collect::<Vec<_>>())^hash(&set)^b.faces().len() as u64;
    if !room(test,&format!("solid {set}"),key,1) || !room(test,"solid",!key,env("CENSUS_SOLIDS",4)) { return }
    let l = b.size();
    let faces: Vec<Vec<(Uv,V)>> = b.faces().iter().enumerate().map(|(fi,f)| {
        let [lo,hi] = at.parameter_box(fi);
        let n = 28;
        (0..=n).flat_map(|i| (0..=n).map(move |j| [lo[0]+(hi[0]-lo[0])*(i as f64+0.5)/(n as f64+1.),lo[1]+(hi[1]-lo[1])*(j as f64+0.5)/(n as f64+1.)]))
            .filter(|&uv| at.holds_parameters(fi,uv)).map(|uv| (uv,f.surface.point(uv))).filter(|x| x.1.iter().all(|x| x.is_finite())).collect()
    }).collect();
    let edges: Vec<Vec<(f64,V)>> = b.edges().iter().map(|e| match &e.curve {
        EdgeCurve::Curve(c) => cuts(e.t,c.breaks(e.t),120).into_iter().map(|t| (t,c.point(t))).collect(),EdgeCurve::Degenerate => vec![] }).collect();
    let mut rng = Rng(key);
    let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
    for p in faces.iter().flatten().map(|x| x.1).chain(edges.iter().flatten().map(|x| x.1)) { for k in 0..3 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]) } }
    let held: Vec<(usize,Uv)> = faces.iter().enumerate().flat_map(|(fi,f)| f.iter().map(move |x| (fi,x.0))).collect();
    if held.is_empty() { return }
    let mut tallies: BTreeMap<(String,&str,usize),Tally> = BTreeMap::new();
    let mesh: std::cell::OnceCell<Option<crate::mesh::Mesh>> = std::cell::OnceCell::new();
    for gi in 1..4 { for _ in 0..24 {
        let p: V = if gi == 1 {
            let (fi,uv) = held[((rng.next()*held.len() as f64) as usize).min(held.len()-1)];
            let Some(n) = b.faces()[fi].surface.normal(uv) else { continue };
            add(b.faces()[fi].surface.point(uv),scale(n,l*10f64.powf(rng.in_(-4.,-1.))*if rng.next() < 0.5 { -1. } else { 1. }))
        } else { let w = if gi == 2 { 0.2 } else { 5. }; std::array::from_fn(|k| rng.in_(lo[k]-w*l,hi[k]+w*l)) };
        // each face's nearest held point, refined within what the face holds; each edge's
        let mut best: (f64,Option<(usize,Uv)>,V) = (f64::INFINITY,None,p);
        let mut each: Vec<(f64,usize,bool)> = Vec::new();
        for (fi,f) in faces.iter().enumerate() {
            let s = &b.faces()[fi].surface;
            let mut near: Vec<(f64,Uv)> = f.iter().map(|(uv,x)| (distance(*x,p),*uv)).collect();
            near.sort_by(|a,b| a.0.total_cmp(&b.0));
            let [a,z] = at.parameter_box(fi);
            let mut found = near.first().copied();
            // (the nearest, and others apart from it in the grid)
            let mut seeds: Vec<Uv> = Vec::new();
            for (_,uv) in &near { if seeds.len() < 4 && seeds.iter().all(|s| (0..2).any(|k| (s[k]-uv[k]).abs() > 0.15*(z[k]-a[k]))) { seeds.push(*uv) } }
            for mut uv in seeds {
                let mut d = distance(s.point(uv),p);
                let mut h = [(z[0]-a[0])/29.,(z[1]-a[1])/29.];
                for _ in 0..26 {
                    for _ in 0..30 {
                        let mut to = (d,uv);
                        for w in [[1.,0.],[-1.,0.],[0.,1.],[0.,-1.],[1.,1.],[-1.,-1.],[1.,-1.],[-1.,1.]] {
                            let q = [uv[0]+w[0]*h[0],uv[1]+w[1]*h[1]];
                            let e = distance(s.point(q),p);
                            if e < to.0 && at.holds_parameters(fi,q) { to = (e,q) }
                        }
                        if !(to.0 < d) { break }
                        (d,uv) = to;
                    }
                    h = h.map(|x| x/2.);
                }
                if found.is_none_or(|b| d < b.0) { found = Some((d,uv)) }
            }
            if let Some((d,uv)) = found { each.push((d,fi,at.face_place(fi,s.point(uv)) != Place::Out)); if d < best.0 { best = (d,Some((fi,uv)),s.point(uv)) } }
        }
        let mut name = best.1.map_or("none".into(),|(fi,_)| format!("face {}",kind(&b.faces()[fi].surface)));
        for (ei,e) in edges.iter().enumerate() {
            let EdgeCurve::Curve(c) = &b.edges()[ei].curve else { continue };
            let mut near: Vec<usize> = (0..e.len()).filter(|&i| { let d = |j: usize| distance(e[j].1,p); (i == 0 || d(i-1) >= d(i)) && (i+1 == e.len() || d(i+1) >= d(i)) }).collect();
            near.sort_by(|&a,&b| distance(e[a].1,p).total_cmp(&distance(e[b].1,p)));
            for &i in near.iter().take(3) {
                let (mut t,mut d) = (e[i].0,distance(e[i].1,p));
                let mut h = (b.edges()[ei].t[1]-b.edges()[ei].t[0])/60.;
                for _ in 0..34 { loop { let mut moved = false; for w in [h,-h] { let q = (t+w).clamp(b.edges()[ei].t[0],b.edges()[ei].t[1]); let e = distance(c.point(q),p); if e < d { (t,d,moved) = (q,e,true) } } if !moved { break } } h /= 2.; }
                if d < best.0 { best = (d,None,c.point(t)); name = format!("edge {}",curve_kind(c)) }
            }
        }
        let n = crate::util::warm::fresh(|| at.nearest_feature(p,f64::INFINITY));
        let got = n.map_or(f64::NAN,|n| n.signed.abs());
        // a held point the kernel's own trim places outside is the outline's sag, no miss
        let sure = match best.1 { Some((fi,_)) => at.face_place(fi,best.2) != Place::Out,None => true };
        // (a large miss held to the solid's mesh, which no trim of a query is read for)
        let q = if got > best.0+NEAR*l {
            let m = mesh.get_or_init(|| std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| crate::mesh::mesh(b,1e-4*l,0.2).ok())).ok().flatten());
            match m { None => "nearest_feature, large, unmeshed",
                Some(m) => { let d = m.tris.iter().map(|t| { let [a,b,c] = [0,1,2].map(|k| m.pts[t[k] as usize]); distance(p,crate::util::space::closest_on_triangle(p,a,b,c).0) }).fold(f64::INFINITY,f64::min);
                    if d <= got-0.5*(got-best.0) { "nearest_feature, large, by the mesh" } else { "nearest_feature, large, not by the mesh" } } }
        } else if sure || !(got > best.0+BAR*l) { "nearest_feature" } else { "nearest_feature, unsure" };
        let missed = tallies.entry((name.clone(),q,gi)).or_default().put(got,best.0,l,|| got,|| format!("p={p:?} answered={:?} d={got:e} nearer={:?} at {:?} d={:e}",n.map(|n| match n.feature { Feature::Face {face,uv} => format!("face {face} {} {uv:?}",kind(&b.faces()[face].surface)),Feature::Edge {edge,t} => format!("edge {edge} {t:?}") }),best.1,best.2,best.0));
        if missed { write(dir,"points.tsv",&format!("{q} {name}\t{key:016x}\t{test}\t{}\t{l:e}\t{p:?}\t{:?}\t{got:e}\t{:?}\t{:e}\n",GROUPS[gi],n.map(|n| n.at),best.2,best.0)) }
        // the bounds from below never past the face's nearest
        for (d,fi,sure) in each {
            if !sure { continue }
            let k = kind(&b.faces()[fi].surface);
            for (q,g) in [("face_gap (a lower bound)",at.face_gap(fi,p)),("patch_gap (a lower bound)",at.patch_gap(fi,p))] {
                tallies.entry((k.clone(),q,gi)).or_default().put(g.max(d),d,l,|| g,|| format!("p={p:?} bound={g:e} nearest={d:e}"));
            }
        }
    } }
    for ((name,q,gi),t) in &tallies { row(q,name,key,*gi,l,t) }
}
