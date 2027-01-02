//! **Where two surfaces of revolution a hair off one another meet** (#1973): two cylinders or cones,
//! or two toruses, of nearly one axis and nearly one size. Everywhere they are within a small distance
//! of each other, so nowhere do they cross at more than a small angle, and a march along
//! `∇a × ∇b` has nothing to follow: it was slow, or refused.
//!
//! **The meeting is the zero set of one small function on one of them.** With `a` written over its
//! own parameters, its angle round the axis and its height (a torus's second angle), `b`'s implicit
//! polynomial at `a`'s point is a polynomial of few terms in the height and the angles' harmonics
//! (`Form`). Its terms are what the two differ by: where `a` is `b` every one is nought, so they are
//! worked out once, in intervals, and the large parts cancel there and not at each point. What is left
//! is divided by its greatest term, and is a function of the order of one however near the two are
//! (`Level`).
//!
//! **Its zero set is proved, not sampled** (`lattice`): the rectangle of parameters is halved
//! until each cell is shown to hold no zero, or to hold the function monotone in one parameter and its
//! zeros along the cell's sides monotone too. In such a cell the zero set is one arc between two of its
//! sides or nothing, as the signs at its corners say, so no branch and no closed loop is missed.
//!
//! **Where the two branches of it cross** the function has a critical point of no value, and two
//! congruent surfaces do so at once: a cone leaning in its own seat meets it in two curves that cross.
//! Every critical point the function is within the tolerance at is found and proved alone by the
//! Krawczyk operator, and the function is moved by a term of its own kind that is its value there and
//! flat, so the branches cross exactly; the move is within `MOVED` tolerances all over. One where the
//! two touch and do not cross is a point, and no curve. Round each a block of cells is
//! proved by the second derivatives, which hold all but still over it: the critical point is the only
//! one there, and four arms leave it.
//!
//! What it does not prove it does not answer, and the meeting is traced as any other is.
use std::collections::{BTreeMap,BTreeSet};
use std::f64::consts::{PI,TAU};

use crate::geom::{Box3,Curve,Frame,Surface,V};
use crate::ssi::SHALLOW;
use crate::tolerant::Tol;
use crate::util::fmath::Det;
use crate::util::interval::{Iv,Num};
use crate::util::isolate::{Krawczyk,System,Test,Verdict};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};

/// How far the function is moved to have its branches cross where they all but do, in tolerances.
const MOVED: f64 = 2.;
/// The harmonics, or powers, a parameter's terms run to either way of the middle one.
const MOST: usize = 4;
const TERMS: usize = 2*MOST+1;
/// A term this small a part of the greatest is rounding: dropped, and counted with the error.
const DROPPED: f64 = 1e-15;
/// The sign of the function at a corner is not told where it is smaller than this.
const TOLD: f64 = 1e-13;
/// The part of the tolerance the error of the function's terms may come to.
const SURE: f64 = 1e-2;
/// Two critical points found this near one another, in the parameters, are one.
const ONE: f64 = 1e-7;
/// A box halved to this with no answer has none.
const NARROW: f64 = 1e-6;
/// The rank of the small system the function's move at its critical points is solved by.
const RANK: f64 = 1e-9;
/// A Newton's step this short is settled.
const SETTLED: f64 = 1e-15;
/// The step, a part of an arm's length, its slope is read over.
const AHEAD: f64 = 1e-4;
/// A point this near a critical one in the parameters is it, and takes its arm's own direction.
const AT: f64 = 1e-9;
/// The lattice's points along a parameter, its first cells' size, and its least.
const ACROSS: u32 = 1 << 24;
const FIRST: u32 = ACROSS/8;
const LEAST: u32 = ACROSS >> 18;
/// The cells a lattice, or a search for critical points, may ask.
const CELLS: usize = 100_000;
/// How much the second derivatives may change over a block round a critical point, as a part of the
/// lesser curvature there.
const STILL: f64 = 0.2;

/// A point of the first surface by its parameters: the angle round the axis, and the height or angle.
type At = [f64;2];

/// **The surface the meeting is read on**, over the stretch of its axis both faces may be on.
struct Wall { f: Frame,shape: Shape }

#[derive(Clone,Copy)]
enum Shape {
    /// A cylinder or a cone: the radius `r` at the middle height, its rate `m` along the axis, and half
    /// the height read, the parameter running over `[-1, 1]` and a margin.
    Round { r: f64,m: f64,half: f64 },
    /// A torus, its second parameter the tube's angle.
    Ring { big: f64,small: f64 },
}

impl Wall {
    fn radius(&self,v: f64) -> f64 {
        match self.shape { Shape::Round {r,m,half} => r+m*half*v,Shape::Ring {big,small} => big+small*v.dsin_cos().1 }
    }
    fn point(&self,[u,v]: At) -> V {
        let (sn,cs) = u.dsin_cos();
        let rho = self.radius(v);
        let h = match self.shape { Shape::Round {half,..} => half*v,Shape::Ring {small,..} => small*v.dsin_cos().0 };
        let f = &self.f;
        add(f.o,add(add(scale(f.x,rho*cs),scale(f.y,rho*sn)),scale(f.z,h)))
    }
    /// Its two rates.
    fn rates(&self,[u,v]: At) -> (V,V) {
        let ((sn,cs),rho,f) = (u.dsin_cos(),self.radius(v),&self.f);
        let out = add(scale(f.x,cs),scale(f.y,sn));
        let round = add(scale(f.x,-rho*sn),scale(f.y,rho*cs));
        (round,match self.shape {
            Shape::Round {m,half,..} => add(scale(out,m*half),scale(f.z,half)),
            Shape::Ring {small,..} => { let (sv,cv) = v.dsin_cos(); add(scale(out,-small*sv),scale(f.z,small*cv)) }
        })
    }
    /// How far a unit of each parameter goes in space at `v`.
    fn speeds(&self,v: f64) -> At {
        [self.radius(v),match self.shape { Shape::Round {m,half,..} => half*(1.+m*m).sqrt(),Shape::Ring {small,..} => small }]
    }
}

/// A cylinder's or a cone's axis, its radius at the frame's origin and its rate along the axis.
fn round_of(s: &Surface) -> Option<(Frame,f64,f64)> {
    match *s {
        Surface::Cylinder(f,r) => Some((f,r.abs(),0.)),
        Surface::Cone(f,r,half) => { let (sa,ca) = half.dsin_cos(); (ca > SHALLOW).then(|| (f,r,sa/ca)) }
        _ => None,
    }
}

/// `s`'s frame moved along its axis to the foot of `p`, its axis made unit, and how far it was moved.
fn moved_to(f: &Frame,p: V) -> (Frame,f64) {
    let z = unit(f.z);
    let h = dot(sub(p,f.o),z);
    (Frame {o:add(f.o,scale(z,h)),z,..*f},h)
}

/// **A polynomial in `a`'s two parameters, its coefficients enclosed**: `c[i][j]` the coefficient of
/// the product of the angle's `i`-th term and the second parameter's `j`-th. An angle's are its harmonics
/// (`MOST + k` the cosine of `k` times it, `MOST − k` the sine), a height's its powers from `MOST` on.
#[derive(Clone)]
struct Form { c: [[Iv;TERMS];TERMS],ring: bool }

/// A term that is not there: nought itself, which no rounding outward makes of anything.
fn none(x: &Iv) -> bool { x.lo() == 0. && x.hi() == 0. }

impl Form {
    fn none(ring: bool) -> Form { Form {c:[[Iv::point(0.);TERMS];TERMS],ring} }
    fn of(ring: bool,x: f64) -> Form { Form::none(ring).with(0,0,x) }
    /// With `x` of the term `i`, `j` from the middle ones.
    fn with(mut self,i: isize,j: isize,x: f64) -> Form {
        let at = |k: isize| (MOST as isize+k) as usize;
        self.c[at(i)][at(j)] = self.c[at(i)][at(j)]+Iv::point(x);
        self
    }
    fn plus(mut self,o: &Form) -> Form {
        for i in 0..TERMS { for j in 0..TERMS { if !none(&o.c[i][j]) { self.c[i][j] = self.c[i][j]+o.c[i][j]; } } }
        self
    }
    fn less(self,o: &Form) -> Form { self.plus(&o.times(-1.)) }
    fn times(&self,k: f64) -> Form { Form {c:self.c.map(|r| r.map(|x| if none(&x) { x } else { x*Iv::point(k) })),ring:self.ring} }
    /// The product: two harmonics' is two harmonics', by the sum and the difference.
    fn by(&self,o: &Form) -> Form {
        let list = |f: &Form| -> Vec<(usize,usize,Iv)> {
            (0..TERMS*TERMS).map(|k| (k/TERMS,k%TERMS,f.c[k/TERMS][k%TERMS])).filter(|t| !none(&t.2)).collect()
        };
        let mut out = Form::none(self.ring);
        let theirs = list(o);
        for (i,j,x) in list(self) { for &(k,l,y) in &theirs {
            let xy = x*y;
            for (p,a) in product(i,k,true) { for (q,b) in product(j,l,self.ring) {
                if a*b != 0. { out.c[p][q] = out.c[p][q]+xy.times(a*b); }
            } }
        } }
        out
    }
}

/// The product of an angle's `i`-th and `j`-th terms (a height's, where not `angle`), as two terms and
/// what each is taken by.
fn product(i: usize,j: usize,angle: bool) -> [(usize,f64);2] {
    if !angle { return [((i+j-MOST).min(TERMS-1),1.),(0,0.)] }
    let (a,b) = (i as isize-MOST as isize,j as isize-MOST as isize);
    let (p,q) = (a.abs(),b.abs());
    // (no product asked goes past `MOST`: the greatest is a torus's, of the fourth)
    let cosine = |k: isize| (MOST as isize+k.abs()).clamp(0,TERMS as isize-1) as usize;
    let sine = |k: isize| ((MOST as isize-k.abs()).clamp(0,TERMS as isize-1) as usize,if k < 0 { -0.5 } else if k > 0 { 0.5 } else { 0. });
    match (a < 0,b < 0) {
        (false,false) => [(cosine(p-q),0.5),(cosine(p+q),0.5)],
        (true,true) => [(cosine(p-q),0.5),(cosine(p+q),-0.5)],
        (true,false) => [sine(p+q),sine(p-q)],
        (false,true) => [sine(p+q),sine(q-p)],
    }
}

/// The terms of one parameter at `x`, each with its two rates.
fn terms<T: Num>(x: T,angle: bool,most: usize) -> [[T;3];TERMS] {
    let nought = T::of(0.);
    let mut out = [[nought;3];TERMS];
    out[MOST][0] = T::of(1.);
    for k in 1..=most {
        let n = k as f64;
        if angle {
            let (s,c) = x.scaled(n).sin_cos();
            out[MOST+k] = [c,s.scaled(-n),c.scaled(-n*n)];
            out[MOST-k] = [s,c.scaled(n),s.scaled(-n*n)];
        } else {
            let p = out[MOST+k-1];
            out[MOST+k] = [p[0]*x,p[1]*x+p[0],p[2]*x+p[1].scaled(2.)];
        }
    }
    out
}

/// A function's value, its two rates and its three second ones: `f, f_u, f_v, f_uu, f_uv, f_vv`.
type Jets<T> = [T;6];

/// **The difference of the two surfaces as a function of the order of one**: the form's coefficients,
/// each the middle of its enclosure over the greatest.
#[derive(Clone)]
struct Level { terms: Vec<(usize,usize,f64)>,ring: bool,most: [usize;2] }

impl Level {
    fn new(terms: Vec<(usize,usize,f64)>,ring: bool) -> Level {
        let reach = |k: usize| k.abs_diff(MOST);
        let most = [terms.iter().map(|t| reach(t.0)).max().unwrap_or(0),terms.iter().map(|t| reach(t.1)).max().unwrap_or(0)];
        Level {terms,ring,most}
    }
    fn read<T: Num>(&self,u: T,v: T) -> Jets<T> {
        let (a,b) = (terms(u,true,self.most[0]),terms(v,self.ring,self.most[1]));
        let mut out = [T::of(0.);6];
        for &(i,j,c) in &self.terms {
            for (k,(p,q)) in [(0,0),(1,0),(0,1),(2,0),(1,1),(0,2)].into_iter().enumerate() {
                out[k] = out[k]+(a[i][p]*b[j][q]).scaled(c);
            }
        }
        out
    }
    fn at(&self,[u,v]: At) -> Jets<f64> { self.read(u,v) }
    /// **Its jets over a box, enclosed**: its second rates as they come, and its value and its rates
    /// by their means too, about the box's middle.
    fn over(&self,bx: &[[f64;2];2]) -> Jets<Iv> {
        let mut out = self.read(Iv::new(bx[0][0],bx[0][1]),Iv::new(bx[1][0],bx[1][1]));
        let m = bx.map(|b| 0.5*(b[0]+b[1]));
        let r: [Iv;2] = std::array::from_fn(|k| Iv::new(bx[k][0],bx[k][1])-Iv::point(m[k]));
        let mid = self.read(Iv::point(m[0]),Iv::point(m[1]));
        let by = |a: Iv,b: Iv,c: Iv| a+b*r[0]+c*r[1];
        out[1] = out[1].meet(by(mid[1],out[3],out[4]));
        out[2] = out[2].meet(by(mid[2],out[4],out[5]));
        out[0] = out[0].meet(by(mid[0],out[1],out[2]));
        out
    }
}

/// Where a function's two rates are nought.
struct Flat<'a>(&'a Level);

impl System<2> for Flat<'_> {
    fn at(&self,x: At) -> (At,[At;2]) { let j = self.0.at(x); ([j[1],j[2]],[[j[3],j[4]],[j[4],j[5]]]) }
    fn value(&self,x: At) -> [Iv;2] { let j = self.0.read(Iv::point(x[0]),Iv::point(x[1])); [j[1],j[2]] }
    fn over(&self,bx: &[[f64;2];2]) -> ([Iv;2],[[Iv;2];2]) { let j = self.0.over(bx); ([j[1],j[2]],[[j[3],j[4]],[j[4],j[5]]]) }
}

/// **The function two near surfaces part by**: the wall it is read on, the function, what its unit is
/// of `b`'s implicit, and that implicit's rate off `b` at the second parameter `v`, least of all.
struct Parted { wall: Wall,level: Level,unit: f64,off: f64,rate: f64 }

/// The rate of the other surface's implicit polynomial across it at the wall's second parameter `v`.
fn rate_at(w: &Wall,v: f64) -> f64 {
    match w.shape {
        Shape::Round {m,..} => 2.*w.radius(v)*(1.+m*m).sqrt(),
        Shape::Ring {big,small} => 8.*big*small*w.radius(v),
    }
}

/// How far past the two faces' box a wall is read, as parts of half its height: each in its turn, where a
/// branch crosses too near the end of the last.
const MARGINS: [f64;4] = [0.07,0.11,0.16,0.23];

/// **`b` read on `a`**, where the two are of one kind and nowhere stand at more than `SHALLOW` to each
/// other; `None` otherwise, or where a cone's apex is near.
fn parted(a: &Surface,b: &Surface,region: Box3) -> Option<Parted> {
    let middle: V = std::array::from_fn(|k| 0.5*(region.0[k]+region.1[k]));
    let corners = (0..8).map(|i| -> V { std::array::from_fn(|k| if i>>k & 1 == 0 { region.0[k] } else { region.1[k] }) });
    let lean = |f: &Frame,g: &Frame| norm(cross(f.z,g.z));
    let most = MARGINS[MARGINS.len()-1];
    let (wall,form) = match (a,b) {
        (Surface::Torus(f,big,r),Surface::Torus(g,bog,s)) => {
            let (big,bog,small,tiny) = (big.abs(),bog.abs(),r.abs(),s.abs());
            // (a ring clear of its axis, each of its normals off the other's by no more than the lean
            // and what the two are moved by over the tube)
            let near = lean(f,g)*(big/small)+(distance(f.o,g.o)+(big-bog).abs())/small+(small-tiny).abs()/small;
            if !(near <= SHALLOW && small < 0.95*big) { return None }
            let wall = Wall {f:Frame {z:unit(f.z),..*f},shape:Shape::Ring {big,small}};
            let form = over_wall(&wall,g,|q,h| {
                // (|q|² + R² − r²)² − 4 R² (|q|² − (q · z)²)
                let far = Form::of(true,bog).by(&Form::of(true,bog));
                let all = q.clone().plus(&far).less(&Form::of(true,tiny).by(&Form::of(true,tiny)));
                all.by(&all).less(&far.by(&q.clone().less(&h.by(h))).times(4.))
            });
            (wall,form)
        }
        _ => {
            let ((f,r,m),(g,s,n)) = (round_of(a)?,round_of(b)?);
            let (mid,h) = moved_to(&f,middle);
            let half = corners.map(|c| dot(sub(c,mid.o),mid.z).abs()).fold(0.,f64::max);
            if !(half > 0. && half.is_finite()) { return None }
            let (r,(g,k)) = (r+m*h,moved_to(&g,mid.o));
            let (s,n) = (s+n*k,n);
            // (on the nappe past its apex a cone's radius is less than nothing)
            let (r,m,s,n) = if r < 0. { (-r,-m,-s,-n) } else { (r,m,s,n) };
            let reach = half*(1.+most);
            let least = r-m.abs()*reach;
            if !(least > 0.02*r) { return None }
            let sense = dot(mid.z,g.z).signum();
            let near = lean(&f,&g)*(1.+reach/least)+(distance(mid.o,g.o)+(r-s).abs())/least+(m-n*sense).abs()*(1.+reach/least);
            if !(near <= SHALLOW) { return None }
            let wall = Wall {f:mid,shape:Shape::Round {r,m,half}};
            let form = over_wall(&wall,&g,|q,h| {
                // |q|² − (q · z)² − (s + n q · z)²
                let radius = h.times(n).plus(&Form::of(false,s));
                q.clone().less(&h.by(h)).less(&radius.by(&radius))
            });
            (wall,form)
        }
    };
    let ring = form.ring;
    let all: Vec<(usize,usize,Iv)> = (0..TERMS*TERMS).map(|k| (k/TERMS,k%TERMS,form.c[k/TERMS][k%TERMS])).collect();
    let unit = all.iter().map(|t| t.2.mid().abs()).fold(0.,f64::max);
    if !(unit > 0. && unit.is_finite()) { return None }
    // (what a height's term comes to over the stretch read)
    let grown = |j: usize| if ring { 1. } else { (1.+most).dpowi(j as i32-MOST as i32).max(1.) };
    let mut off = 0.;
    let mut kept = Vec::new();
    for (i,j,x) in all {
        let mid = x.mid()/unit;
        let wide = (x-Iv::point(x.mid())).mag()/unit;
        off += grown(j)*(wide+f64::EPSILON*mid.abs());
        if mid.abs() > DROPPED { kept.push((i,j,mid)) } else { off += grown(j)*mid.abs() }
    }
    let ends = match wall.shape { Shape::Round {half:_,..} => [-1.-most,1.+most],Shape::Ring {..} => [PI;2] };
    let rate = rate_at(&wall,ends[0]).min(rate_at(&wall,ends[1]));
    Some(Parted {wall,level:Level::new(kept,ring),unit,off,rate})
}

/// What `form` makes of the other surface's `|q|²` and `q · z` at the wall's point, `q` from that
/// surface's origin.
fn over_wall(w: &Wall,g: &Frame,form: impl FnOnce(&Form,&Form) -> Form) -> Form {
    let f = &w.f;
    let (ring,rho,h) = match w.shape {
        Shape::Round {r,m,half} => (false,Form::of(false,r).plus(&Form::none(false).with(0,1,m).times(half)),Form::none(false).with(0,1,half)),
        Shape::Ring {big,small} => (true,Form::of(true,big).with(0,1,small),Form::none(true).with(0,-1,small)),
    };
    let (ox,oy) = (rho.by(&Form::none(ring).with(1,0,1.)),rho.by(&Form::none(ring).with(-1,0,1.)));
    let q: [Form;3] = std::array::from_fn(|k| {
        let mut o = Form::none(ring);
        o.c[MOST][MOST] = Iv::point(f.o[k])-Iv::point(g.o[k]);
        o.plus(&ox.times(f.x[k])).plus(&oy.times(f.y[k])).plus(&h.times(f.z[k]))
    });
    let along = q[0].times(g.z[0]).plus(&q[1].times(g.z[1])).plus(&q[2].times(g.z[2]));
    let all = q[0].by(&q[0]).plus(&q[1].by(&q[1])).plus(&q[2].by(&q[2]));
    form(&all,&along)
}

/// **Whether `a` and `b`, of one kind, stand within `reach` of each other all over `region`**, proved: what
/// parts them, bounded over boxes of the two parameters halved till each says. `false` where they do not, or
/// where it is not shown.
pub(crate) fn within(a: &Surface,b: &Surface,reach: Tol,region: Box3) -> bool {
    let Some(p) = parted(a,b,region) else { return false };
    let all = if p.level.ring { [0.,TAU] } else { [-1.,1.] };
    // the function's bound at a second parameter in `[v, w]`: a wall's rate is least at one end of them, or
    // at a tube's side toward the axis
    let most = |v: f64,w: f64| {
        let least = rate_at(&p.wall,v).min(rate_at(&p.wall,w)).min(if p.level.ring && v <= PI && PI <= w { p.rate } else { f64::INFINITY });
        reach.length()*least/p.unit-p.off
    };
    let mut cells: Vec<([[f64;2];2],u32)> = (0..8).flat_map(|i| (0..4).map(move |j| {
        let part = |r: [f64;2],k: u32,n: f64| [r[0]+(r[1]-r[0])*k as f64/n,r[0]+(r[1]-r[0])*(k+1) as f64/n];
        ([part([0.,TAU],i,8.),part(all,j,4.)],0)
    })).collect();
    while let Some((c,deep)) = cells.pop() {
        let bound = most(c[1][0],c[1][1]);
        if p.level.over(&c)[0].mag() <= bound { continue }
        let m = c.map(|r| 0.5*(r[0]+r[1]));
        if deep >= 12 || p.level.at(m)[0].abs() > bound { return false }
        // (each the longer way in its turn)
        let k = (deep%2) as usize;
        for half in [[c[k][0],m[k]],[m[k],c[k][1]]] { let mut d = c; d[k] = half; cells.push((d,deep+1)); }
    }
    true
}

/// **Where `a` and `b` meet within `region`**, both of one kind and a hair off one another: every branch
/// of their meeting there, run on a little past it, each on both surfaces within a part of `tol`, or
/// within `MOVED` of it where two branches were made to cross. `None` where the two are no such pair, or
/// the meeting is not proved so.
pub(crate) fn meeting(a: &Surface,b: &Surface,region: Box3,tol: Tol) -> Option<Branches> {
    if !(0..3).all(|k| region.0[k] < region.1[k]) { return None }
    let p = parted(a,b,region)?;
    let ring = p.level.ring;
    // the error of the terms, well within the tolerance
    if !(p.off*p.unit <= SURE*tol.length()*p.rate) { return None }
    let most = MARGINS[MARGINS.len()-1];
    let across = [[0.,TAU],if ring { [0.,TAU] } else { [-1.-most,1.+most] }];
    let depth = |v: f64| p.unit/rate_at(&p.wall,v);
    let met = crossings(&p.level,across,tol.length()*p.rate.max(0.)/p.unit,&|v| tol.length()/depth(v))?;
    let level = crossed(&p.level,&met)?;
    let moved: f64 = {
        let mut by: BTreeMap<(usize,usize),f64> = level.terms.iter().map(|&(i,j,c)| ((i,j),c)).collect();
        for &(i,j,c) in &p.level.terms { *by.entry((i,j)).or_insert(0.) -= c; }
        by.iter().map(|(&(_,j),c)| c.abs()*if ring { 1. } else { (1.+most).dpowi(j as i32-MOST as i32).max(1.) }).sum()
    };
    if !((moved+p.off)*p.unit <= MOVED*tol.length()*p.rate) { return None }
    let out = MARGINS.iter().enumerate().find_map(|(k,&margin)| {
        let part = k as f64;
        let start = [0.1234+0.2718*part,if ring { 0.0577+0.1618*part } else { -1.-margin }];
        let over = [TAU,if ring { TAU } else { 2.*(1.+margin) }];
        let l = Lattice {level:&level,wall:&p.wall,start,over,ring};
        l.curves(&met,tol)
    });
    if crate::debug() {
        eprintln!("brep: a {} and a {} {:.1e} apart at most, read on one another: {} crossings, {} curves",
            a.kind(),b.kind(),p.unit/p.rate,met.len(),out.as_ref().map_or(-1,|c| c.len() as i64));
    }
    let curves = out?;
    let crossed = met.iter().map(|&x| p.wall.point(x)).filter(|&q| curves.iter().any(|c| c.passes(q,tol.length()))).collect();
    Some(Branches {curves,crossed})
}

/// **The branches of a meeting**, and the points at which they cross.
#[derive(Clone,Debug)]
pub(crate) struct Branches { pub(crate) curves: Vec<Curve>,pub(crate) crossed: Vec<V> }

/// **The critical points at which the function is within the tolerance**, each proved alone in a box,
/// and its second rates there not singular: `least` the tolerance in the function's unit where it is
/// least, and `within` it at a second parameter.
fn crossings(level: &Level,across: [[f64;2];2],least: f64,within: &dyn Fn(f64) -> f64) -> Option<Vec<At>> {
    let flat = Flat(level);
    const SIDE: usize = 8;
    let side = |k: usize,i: usize| across[k][0]+(across[k][1]-across[k][0])*i as f64/SIDE as f64;
    let mut todo: Vec<[[f64;2];2]> = (0..SIDE*SIDE).map(|n| [[side(0,n/SIDE),side(0,n/SIDE+1)],[side(1,n%SIDE),side(1,n%SIDE+1)]]).collect();
    let mut found: Vec<At> = Vec::new();
    let mut asked = 0;
    // (the tolerance over a cell is no more than where the rate across is greatest, and is not
    // asked so near: twice the least over a cell or the point's own is told apart once found)
    let wide = across[1].iter().map(|&v| within(v)).chain([within(0.),within(PI)]).fold(least,f64::max);
    while let Some(bx) = todo.pop() {
        asked += 1;
        if asked > CELLS/4 { return None }
        let over = level.over(&bx);
        if over[0].lo() > wide || over[0].hi() < -wide || !over[1].has_zero() || !over[2].has_zero() { continue }
        // (grown, so one on a side two cells share is within one of them)
        let grown = bx.map(|[a,b]| { let w = 0.05*(b-a); [a-w,b+w] });
        match Krawczyk.read(&flat,&grown) {
            Verdict::Off => continue,
            Verdict::One {within:held,..} => {
                let at = Krawczyk.settle(&flat,held)?;
                if level.at(at)[0].abs() > within(at[1]) { continue }
                let same = |x: f64,y: f64,turns: bool| { let d = x-y; (if turns { d-TAU*(d/TAU).round() } else { d }).abs() < ONE };
                if !found.iter().any(|f| same(f[0],at[0],true) && same(f[1],at[1],level.ring)) { found.push(at) }
            }
            _ => {
                let long = if bx[0][1]-bx[0][0] >= bx[1][1]-bx[1][0] { 0 } else { 1 };
                let m = 0.5*(bx[long][0]+bx[long][1]);
                if !(bx[long][1]-bx[long][0] > NARROW) { return None }
                let (mut x,mut y) = (bx,bx);
                x[long][1] = m;
                y[long][0] = m;
                todo.push(y);
                todo.push(x);
            }
        }
    }
    found.sort_by(|a,b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    Some(found)
}

/// **The function moved to be nought at each of `met`**, its critical points, which stay so: less the
/// least sum of its own kind of terms with its value and no rate at each.
fn crossed(level: &Level,met: &[At]) -> Option<Level> {
    use crate::util::linalg::{min_norm_solve,Mat};
    if met.iter().all(|&p| level.at(p)[0].abs() <= TOLD) { return Some(level.clone()) }
    let cols: Vec<(usize,usize)> = (MOST-2..=MOST+2).flat_map(|i| (if level.ring { MOST-2 } else { MOST }..=MOST+2).map(move |j| (i,j))).collect();
    let mut m = Mat::zeros(3*met.len(),cols.len());
    let mut rhs = vec![0.;3*met.len()];
    for (k,&[u,v]) in met.iter().enumerate() {
        let (a,b) = (terms(u,true,2),terms(v,level.ring,2));
        for (c,&(i,j)) in cols.iter().enumerate() {
            for (row,(p,q)) in [(0,0),(1,0),(0,1)].into_iter().enumerate() { m.set(3*k+row,c,a[i][p]*b[j][q]); }
        }
        let at = level.at([u,v]);
        for row in 0..3 { rhs[3*k+row] = at[row]; }
    }
    let (w,_) = min_norm_solve(&m,&rhs,RANK);
    let mut by: BTreeMap<(usize,usize),f64> = level.terms.iter().map(|&(i,j,c)| ((i,j),c)).collect();
    for (c,&key) in cols.iter().enumerate() { *by.entry(key).or_insert(0.) -= w[c]; }
    let out = Level::new(by.into_iter().filter(|t| t.1 != 0.).map(|((i,j),c)| (i,j,c)).collect(),level.ring);
    met.iter().all(|&p| out.at(p)[..3].iter().all(|x| x.abs() <= TOLD)).then_some(out)
}

/// A place on a side of the lattice: along which parameter the side runs, the other's index, and the
/// index it begins at.
type Side = (usize,u32,u32);

/// A piece of the zero set between two sides: its points, and the crossing it runs through.
struct Arc { ends: [Side;2],pts: Vec<At>,through: Option<(usize,usize)> }

/// A block of cells round a critical point: its corner, its size, and the point.
struct Block { at: [u32;2],size: u32,point: At }

/// **The cells the parameters are halved into** (the module's).
struct Lattice<'a> { level: &'a Level,wall: &'a Wall,start: At,over: At,ring: bool }

impl Lattice<'_> {
    fn place(&self,k: usize,i: u32) -> f64 { self.start[k]+self.over[k]*(i as f64/ACROSS as f64) }
    fn corner(&self,[i,j]: [u32;2]) -> At { [self.place(0,i),self.place(1,j)] }
    fn turns(&self,k: usize) -> bool { k == 0 || self.ring }
    /// An index as it is kept: past a whole turn, from its start.
    fn kept(&self,k: usize,i: u32) -> u32 { if self.turns(k) { i%ACROSS } else { i } }
    /// `x` by whole turns nearest `about`.
    fn beside(&self,k: usize,x: f64,about: f64) -> f64 { if self.turns(k) { x-TAU*((x-about)/TAU).round() } else { x } }
    fn near(&self,p: At,about: At) -> At { std::array::from_fn(|k| self.beside(k,p[k],about[k])) }

    /// The curves of the zero set, or `None` where a cell or a block is not proved.
    fn curves(&self,met: &[At],tol: Tol) -> Option<Vec<Curve>> {
        let met: Vec<At> = met.iter().map(|&p| self.near(p,[self.start[0]+PI,self.start[1]+PI]))
            .filter(|p| self.ring || (p[1]-self.start[1] > 0. && p[1] < self.start[1]+self.over[1])).collect();
        let blocks = self.blocks(&met)?;
        let arcs = self.arcs(&blocks)?;
        let level = self.level;
        let settle = |mut x: At| -> Option<(At,V)> {
            // Newton's method along the steepest way in space
            for _ in 0..12 {
                let j = level.at(x);
                let w = self.wall.speeds(x[1]);
                let g = [j[1]/w[0],j[2]/w[1]];
                let gg = g[0]*g[0]+g[1]*g[1];
                if !(gg > 0.) { return None }
                let step = [j[0]*g[0]/gg/w[0],j[0]*g[1]/gg/w[1]];
                x = [x[0]-step[0],x[1]-step[1]];
                if step[0].abs()+step[1].abs() <= SETTLED { break }
            }
            (level.at(x)[0].abs() <= TOLD).then(|| (x,self.wall.point(x)))
        };
        self.chains(arcs)?.into_iter().map(|(pts,closed)| self.laid(&pts,closed,&met,&settle,tol)).collect()
    }

    /// **The cubic through a branch's points, along its own way at each**: each stretch halved until the cubic stands
    /// within `Tol::fit` of the branch at its middle and its quarters. A stretch is its own two ends' alone,
    /// so one halved moves no other.
    fn laid(&self,pts: &[At],closed: bool,met: &[At],settle: &dyn Fn(At) -> Option<(At,V)>,tol: Tol) -> Option<Curve> {
        let mut nodes: Vec<(At,V,V)> = Vec::with_capacity(pts.len());
        for (i,&p) in pts.iter().enumerate() {
            let (a,b) = (pts[i.saturating_sub(1)],pts[(i+1).min(pts.len()-1)]);
            nodes.push((p,self.wall.point(p),self.way(p,[b[0]-a[0],b[1]-a[1]],met)?));
        }
        if closed { let (x,d) = (nodes[0].1,nodes[0].2); let last = nodes.last_mut()?; (last.1,last.2) = (x,d); }
        let mut done = vec![nodes[0]];
        let mut lengths = Vec::new();
        for w in nodes.windows(2) {
            let mut todo = vec![(w[0],w[1],0)];
            while let Some((p,q,deep)) = todo.pop() {
                let length = run((p.1,p.2),(q.1,q.2));
                let at = |t: f64| hermite((p.1,p.2),(q.1,q.2),length,t);
                let off = |t: f64| -> Option<(f64,At)> {
                    let (x,on) = settle(std::array::from_fn(|k| p.0[k]+t*(q.0[k]-p.0[k])))?;
                    // (the cubic's nearest point to it: the foot on its way there)
                    let mut s = t;
                    for _ in 0..4 {
                        let (y,z) = (at(s),at(s+AHEAD));
                        let d = scale(sub(z,y),1./AHEAD);
                        s += dot(sub(on,y),d)/dot(d,d).max(f64::MIN_POSITIVE);
                    }
                    Some((distance(at(s),on),x))
                };
                let (middle,quarter,last) = (off(0.5)?,off(0.25)?,off(0.75)?);
                if middle.0.max(quarter.0).max(last.0) <= tol.fit() {
                    done.push(q);
                    lengths.push(length);
                    continue
                }
                if deep >= DEEP || done.len()+todo.len() > POINTS { return None }
                let x = middle.1;
                let m = (x,self.wall.point(x),self.way(x,[q.0[0]-p.0[0],q.0[1]-p.0[1]],met)?);
                todo.push((m,q,deep+1));
                todo.push((p,m,deep+1));
            }
        }
        // the cubics as one spline, its rate one and the same at each point
        let (mut knots,mut poles) = (vec![0.;4],vec![done[0].1]);
        let mut t = 0.;
        for (w,&l) in done.windows(2).zip(&lengths) {
            poles.push(add(w[0].1,scale(w[0].2,l/3.)));
            poles.push(sub(w[1].1,scale(w[1].2,l/3.)));
            t += l;
            knots.extend([t,t]);
        }
        knots.extend([t,t]);
        poles.push(done.last()?.1);
        Some(Curve::BSpline(std::sync::Arc::new(crate::nurbs::BSpline::new(3,knots,poles).ok()?)))
    }

    /// The way the branch through `p` runs in space, a unit along `along` (in the parameters): square to
    /// the function's rate, or at a crossing (`met`) the one of its two ways nearer `along`.
    fn way(&self,p: At,along: At,met: &[At]) -> Option<V> {
        let j = self.level.at(p);
        let w = self.wall.speeds(p[1]);
        let d: At = if met.iter().any(|&m| { let m = self.near(m,p); (m[0]-p[0]).abs()+(m[1]-p[1]).abs() < AT }) {
            // h_uu x² + 2 h_uv x y + h_vv y² = 0
            let (a,b,c) = (j[3],j[4],j[5]);
            let root = (b*b-a*c).max(0.).sqrt();
            let q = -(b+if b < 0. { -root } else { root });
            let ways: [At;2] = [[q,a],[c,q]];
            let cosine = |d: &At| ((d[0]*along[0]*w[0]*w[0]+d[1]*along[1]*w[1]*w[1])/(d[0]*w[0]).dhypot(d[1]*w[1]).max(f64::MIN_POSITIVE)).abs();
            if cosine(&ways[0]) >= cosine(&ways[1]) { ways[0] } else { ways[1] }
        } else { [-j[2],j[1]] };
        let sense = if d[0]*along[0]*w[0]*w[0]+d[1]*along[1]*w[1]*w[1] < 0. { -1. } else { 1. };
        let (su,sv) = self.wall.rates(p);
        crate::util::space::normalised(scale(add(scale(su,d[0]),scale(sv,d[1])),sense))
    }

    /// **A block of three cells by three round each of `met`**, as large as its second rates hold all
    /// but still over it, no two sharing a cell.
    fn blocks(&self,met: &[At]) -> Option<Vec<Block>> {
        let mut out: Vec<Block> = Vec::new();
        for &point in met {
            let h = self.level.at(point);
            // the lesser curvature there, either way it bends
            let (half,turn) = (0.5*(h[3]+h[5]),(0.5*(h[3]-h[5])).dhypot(h[4]));
            let least = (half.abs()-turn).abs();
            let on: [f64;2] = std::array::from_fn(|k| (point[k]-self.start[k])/self.over[k]*ACROSS as f64);
            let mut cell = FIRST/2;
            loop {
                if cell < LEAST { return None }
                let at: [u32;2] = std::array::from_fn(|k| {
                    let i = (on[k]/cell as f64).floor() as i64*cell as i64-cell as i64;
                    if self.turns(k) { i.rem_euclid(ACROSS as i64) as u32 } else { i.clamp(0,ACROSS as i64) as u32 }
                });
                let size = 3*cell;
                let inside = self.ring || (on[1] >= cell as f64 && at[1]+size <= ACROSS);
                let bx: [[f64;2];2] = std::array::from_fn(|k| {
                    let m = self.beside(k,self.place(k,at[k])+0.5*self.over[k]*size as f64/ACROSS as f64,point[k]);
                    let w = 0.5*self.over[k]*size as f64/ACROSS as f64;
                    [m-w,m+w]
                });
                let over = self.level.over(&bx);
                let change = [3,4,4,5].iter().map(|&k| (over[k]-Iv::point(h[k])).mag().dpowi(2)).sum::<f64>().sqrt();
                let apart = out.iter().all(|b| (0..2).any(|k| {
                    let gap = |from: u32,size: u32,to: u32| if self.turns(k) { (to+ACROSS-from)%ACROSS >= size } else { to >= from+size || to < from };
                    gap(at[k],size,b.at[k]) && gap(b.at[k],b.size,at[k])
                }));
                if inside && apart && change <= STILL*least { out.push(Block {at,size,point}); break }
                cell /= 2;
            }
        }
        Some(out)
    }

    /// The zero set's pieces in every cell and block.
    fn arcs(&self,blocks: &[Block]) -> Option<Vec<Arc>> {
        // (each side's corners, by which way it runs and the other parameter's index)
        let mut lines: BTreeMap<(usize,u32),BTreeSet<u32>> = BTreeMap::new();
        let mut cells: Vec<([u32;2],u32,usize)> = Vec::new();
        let mut todo: Vec<([u32;2],u32)> = (0..64).map(|n| ([n%8*FIRST,n/8*FIRST],FIRST)).collect();
        let mut asked = 0;
        'cells: while let Some((at,size)) = todo.pop() {
            asked += 1;
            if asked > CELLS { return None }
            let mut halve = false;
            for b in blocks {
                let way: [u32;2] = std::array::from_fn(|k| if self.turns(k) { (at[k]+ACROSS-b.at[k])%ACROSS } else { at[k].wrapping_sub(b.at[k]) });
                if (0..2).all(|k| way[k] < b.size && way[k]+size <= b.size) { self.mark(&mut lines,at,size); continue 'cells }
                let clear = (0..2).any(|k| if self.turns(k) { way[k] >= b.size && way[k]+size <= ACROSS }
                    else { at[k] >= b.at[k]+b.size || at[k]+size <= b.at[k] });
                halve |= !clear;
            }
            if !halve {
                let (lo,hi) = (self.corner(at),self.corner(at.map(|x| x+size)));
                let bx = [[lo[0],hi[0]],[lo[1],hi[1]]];
                let over = self.level.over(&bx);
                if !over[0].has_zero() { continue }
                // monotone in one parameter, and on the two sides along the other nowhere nought or
                // monotone: one zero at most on each side
                let graph = (0..2).find(|&k| !over[2-k].has_zero() && [0,1].iter().all(|&e| {
                    let mut side = bx;
                    side[1-k] = [bx[1-k][e];2];
                    let j = self.level.over(&side);
                    !j[0].has_zero() || !j[1+k].has_zero()
                }));
                if let Some(along) = graph { self.mark(&mut lines,at,size); cells.push((at,size,along)); continue }
            }
            if size <= LEAST { return None }
            let s = size/2;
            todo.extend([[at[0],at[1]],[at[0]+s,at[1]],[at[0],at[1]+s],[at[0]+s,at[1]+s]].map(|c| (c,s)));
        }
        let mut signs: BTreeMap<[u32;2],bool> = BTreeMap::new();
        let mut out = Vec::new();
        for (at,size,along) in cells {
            let roots = self.round(&lines,&mut signs,at,size)?;
            match &roots[..] {
                [] => continue,
                &[(a,p),(b,q)] => {
                    let bx: [[f64;2];2] = std::array::from_fn(|k| [self.place(k,at[k]),self.place(k,at[k]+size)]);
                    let w = self.wall.speeds(0.5*(bx[1][0]+bx[1][1]));
                    let n = (((q[0]-p[0])*w[0]).dhypot((q[1]-p[1])*w[1])/(w[0].min(self.turn())*STRIDE)).ceil().clamp(1.,256.) as usize;
                    let mut pts = vec![p];
                    for i in 1..n {
                        let x = p[along]+(q[along]-p[along])*i as f64/n as f64;
                        let on = |y: f64| { let mut c = [y;2]; c[along] = x; c };
                        let y = self.root(&|y| self.level.at(on(y))[0],bx[1-along])?;
                        pts.push(on(y));
                    }
                    pts.push(q);
                    out.push(Arc {ends:[a,b],pts,through:None});
                }
                _ => return None,
            }
        }
        for (k,b) in blocks.iter().enumerate() {
            let roots = self.round(&lines,&mut signs,b.at,b.size)?;
            let h = self.level.at(b.point);
            match (&roots[..],h[3]*h[5]-h[4]*h[4] < 0.) {
                ([],false) => continue,
                (&[a,b1,c,d],true) => for (p,q) in [(a,c),(b1,d)] {
                    let mut pts = self.arm(b.point,self.near(p.1,b.point))?;
                    pts.reverse();
                    let middle = pts.len();
                    pts.push(b.point);
                    pts.extend(self.arm(b.point,self.near(q.1,b.point))?);
                    out.push(Arc {ends:[p.0,q.0],pts,through:Some((k,middle))});
                },
                _ => return None,
            }
        }
        Some(out)
    }

    /// The radius a branch may be taken to turn in at most as tightly as.
    fn turn(&self) -> f64 { match self.wall.shape { Shape::Ring {small,..} => small,_ => f64::INFINITY } }

    /// A cell's corners marked on the lines they stand on.
    fn mark(&self,lines: &mut BTreeMap<(usize,u32),BTreeSet<u32>>,at: [u32;2],size: u32) {
        for i in [at[0],at[0]+size] { for j in [at[1],at[1]+size] {
            let (i,j) = (self.kept(0,i),self.kept(1,j));
            lines.entry((0,j)).or_default().insert(i);
            lines.entry((1,i)).or_default().insert(j);
        } }
    }

    /// **The zeros on the sides of the square at `at`**, in order round it, between every two corners
    /// of any cell that stand on them: where the function's sign changes, told at each corner or `None`.
    fn round(&self,lines: &BTreeMap<(usize,u32),BTreeSet<u32>>,signs: &mut BTreeMap<[u32;2],bool>,at: [u32;2],size: u32) -> Option<Vec<(Side,At)>> {
        let about: At = std::array::from_fn(|k| self.place(k,at[k])+0.5*self.over[k]*size as f64/ACROSS as f64);
        let mut out = Vec::new();
        for (way,other,back) in [(0,0,false),(1,size,false),(0,size,true),(1,0,true)] {
            let line = self.kept(1-way,at[1-way]+other);
            let on = lines.get(&(way,line))?;
            // the corners along the side, from its start, as far as each is along it
            let from = at[way];
            let mut along: Vec<u32> = on.range(from..=from+size).map(|x| x-from).collect();
            if self.turns(way) && from+size >= ACROSS { along.extend(on.range(..=from+size-ACROSS).map(|x| x+ACROSS-from)); }
            along.sort_unstable();
            along.dedup();
            if along.first() != Some(&0) || along.last() != Some(&size) { return None }
            let mut here = Vec::new();
            for w in along.windows(2) {
                let corner = |x: u32| { let mut c = [line;2]; c[way] = self.kept(way,from+x); c };
                let mut sign = |x: u32| -> Option<bool> {
                    let c = corner(x);
                    if let Some(&s) = signs.get(&c) { return Some(s) }
                    let g = self.level.at(self.corner(c))[0];
                    if g.abs() <= TOLD { return None }
                    signs.insert(c,g > 0.);
                    Some(g > 0.)
                };
                if sign(w[0])? == sign(w[1])? { continue }
                let begin = self.kept(way,from+w[0]);
                let fixed = self.place(1-way,line);
                let on = |x: f64| { let mut c = [fixed;2]; c[way] = x; c };
                let x = self.root(&|x| self.level.at(on(x))[0],[self.place(way,begin),self.place(way,begin+w[1]-w[0])])?;
                here.push(((way,line,begin),self.near(on(x),about)));
            }
            if back { here.reverse() }
            out.extend(here);
        }
        Some(out)
    }

    /// The zero of `g` between `a` and `b`, where its sign changes: by false position kept within a
    /// halving.
    fn root(&self,g: &dyn Fn(f64) -> f64,[mut a,mut b]: [f64;2]) -> Option<f64> {
        let (mut ga,mut gb) = (g(a),g(b));
        if ga == 0. { return Some(a) }
        if gb == 0. { return Some(b) }
        if (ga > 0.) == (gb > 0.) { return None }
        for i in 0..200 {
            let m = if i%3 == 2 { 0.5*(a+b) } else { (a*gb-b*ga)/(gb-ga) };
            let m = if m > a.min(b) && m < a.max(b) { m } else { 0.5*(a+b) };
            if m == a || m == b { break }
            let gm = g(m);
            if gm == 0. { return Some(m) }
            if (gm > 0.) == (ga > 0.) { (a,ga) = (m,gm); } else { (b,gb) = (m,gm); }
        }
        Some(if ga.abs() <= gb.abs() { a } else { b })
    }

    /// The points of a crossing's arm from it out to `end`, the crossing left out: each on the line
    /// square to the way out, all but where the way meets it.
    fn arm(&self,from: At,end: At) -> Option<Vec<At>> {
        let d = [end[0]-from[0],end[1]-from[1]];
        let mut out = Vec::new();
        for i in 1..ARM {
            let s = i as f64/ARM as f64;
            let on = |w: f64| [from[0]+s*d[0]-w*d[1],from[1]+s*d[1]+w*d[0]];
            // (the arm turns from its way out by no more than the second rates change)
            let w = self.root(&|w| self.level.at(on(w))[0],[-0.5*s,0.5*s])?;
            out.push(on(w));
        }
        out.push(end);
        Some(out)
    }

    /// **The pieces joined end to end**: each whole branch's points, its angles running on, and whether it
    /// closes. One that comes twice through a crossing is parted there, and each part ends at it.
    fn chains(&self,arcs: Vec<Arc>) -> Option<Vec<(Vec<At>,bool)>> {
        let mut at: BTreeMap<Side,Vec<usize>> = BTreeMap::new();
        for (i,a) in arcs.iter().enumerate() { for e in a.ends { at.entry(e).or_default().push(i) } }
        // (a side ends one piece only at the edge of what is read)
        let edge = |s: &Side| !self.ring && s.0 == 0 && (s.1 == 0 || s.1 == ACROSS);
        if at.iter().any(|(s,v)| v.len() != if edge(s) { 1 } else { 2 }) { return None }
        let mut used = vec![false;arcs.len()];
        let mut out = Vec::new();
        let starts: Vec<(usize,Side)> = at.iter().filter(|(_,v)| v.len() == 1).map(|(s,v)| (v[0],*s))
            .chain(arcs.iter().enumerate().map(|(i,a)| (i,a.ends[0]))).collect();
        for (first,start) in starts {
            if used[first] { continue }
            let (mut i,mut from) = (first,start);
            let mut pts: Vec<At> = Vec::new();
            let mut through: Vec<(usize,usize)> = Vec::new();
            let closed = loop {
                used[i] = true;
                let a = &arcs[i];
                let forward = a.ends[0] == from;
                let mut more = a.pts.clone();
                let mut mark = a.through;
                if !forward { more.reverse(); mark = mark.map(|(k,m)| (k,more.len()-1-m)); }
                if let Some(&last) = pts.last() {
                    let to = self.near(more[0],last);
                    let by = [to[0]-more[0][0],to[1]-more[0][1]];
                    for p in &mut more { *p = [p[0]+by[0],p[1]+by[1]]; }
                    pts.pop();
                }
                if let Some((k,m)) = mark { through.push((k,pts.len()+m)) }
                pts.extend(more);
                from = a.ends[if forward { 1 } else { 0 }];
                if from == start { break true }
                match at[&from].iter().find(|&&j| !used[j]) { Some(&j) => i = j,None if edge(&from) => break false,None => return None }
            };
            let cuts: Vec<usize> = through.iter().filter(|t| through.iter().filter(|s| s.0 == t.0).count() > 1).map(|t| t.1).collect();
            if cuts.is_empty() { out.push((pts,closed)); continue }
            for w in cuts.windows(2) { out.push((pts[w[0]..=w[1]].to_vec(),false)); }
            let (one,last) = (cuts[0],cuts[cuts.len()-1]);
            if closed {
                // (on past where the walk began, its angles by whole turns)
                let by = [pts[pts.len()-1][0]-pts[0][0],pts[pts.len()-1][1]-pts[0][1]];
                let mut round = pts[last..pts.len()-1].to_vec();
                round.extend(pts[..=one].iter().map(|p| [p[0]+by[0],p[1]+by[1]]));
                out.push((round,false));
            } else {
                out.push((pts[..=one].to_vec(),false));
                out.push((pts[last..].to_vec(),false));
            }
        }
        Some(out)
    }
}

/// How long the stretch between two points is run over, the way at each: the arc's through both that
/// turns as the ways do, to its second order.
fn run((p,d): (V,V),(q,e): (V,V)) -> f64 { let turn = sub(e,d); distance(p,q)*(1.+dot(turn,turn)/24.) }

/// The cubic from one point along its way to another along its, over `length`, at the part `t` of it.
fn hermite((p,d): (V,V),(q,e): (V,V),length: f64,t: f64) -> V {
    let s = 1.-t;
    let (a,b) = (add(p,scale(d,length/3.)),sub(q,scale(e,length/3.)));
    std::array::from_fn(|k| s*s*s*p[k]+3.*s*s*t*a[k]+3.*s*t*t*b[k]+t*t*t*q[k])
}

/// How often a stretch of a branch is halved, and the most points one is laid through.
const DEEP: usize = 16;
const POINTS: usize = 20_000;
/// How far apart the points a branch is first laid through stand, as a part of the radius it turns in.
const STRIDE: f64 = 0.125;
/// The points an arm is laid through.
const ARM: usize = 6;
