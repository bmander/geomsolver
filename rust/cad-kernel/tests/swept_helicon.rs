//! **A helicon face gear hobbed by its worm, across its parameters** (the family of brep-bench's
//! `swept/helicon-face-gear-hobbed-by-its-worm`, whose own gate is `swept_generated`'s): a
//! cylindrical worm lying over a ring's face on a shaft square to the ring's, turning in mesh with
//! it while the ring turns, the thread charted by its stations (`swept::generated`'s `stations`).
//! Each drawing of the family is built, checked, and held to its definition read point by point —
//! the volume a jittered grid of the definition removes (`Helicon::removed`) — so a missing,
//! doubled or misplaced tooth space anywhere in the family fails.
use crate::swept_rings::polygon;
use cad_kernel::build::{disc,kept,prism,screwed};
use cad_kernel::geom::Rigid;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

/// One drawing of the family: the worm's thread — its axial section the rack of module `m` (a pitch
/// of `π m`, the lead of its one start), half a pitch thick at its pitch radius `rp`, from `rp − ded`
/// to `rp + add`, its flanks `alpha` from square to the axis, right-handed where `hand` is 1 — on
/// the line through (0, `e`, `h`) along x from x = `x0` to `x1`; the ring about z between radii
/// `ri` and `ro` from z = `zb` to `zt`, of `teeth` teeth: the worm turns by t about its axis while
/// the ring turns by `hand` t / `teeth` about z, t over `teeth` whole turns of the worm.
#[derive(Clone,Copy,Debug)]
pub(crate) struct Helicon { m: f64,rp: f64,add: f64,ded: f64,alpha: f64,hand: f64,teeth: usize,e: f64,h: f64,ri: f64,ro: f64,zb: f64,zt: f64,x0: f64,x1: f64 }

impl Helicon {
    fn pitch(&self) -> f64 { PI*self.m }
    /// Half the thread's axial thickness at the radius `r`.
    fn half(&self,r: f64) -> f64 { 0.25*self.pitch()-(r-self.rp)*self.alpha.tan() }
    /// The thread's axial section about z, two pitches before its near end, and how many turns
    /// screw it a turn past either end.
    fn section(&self) -> (cad_kernel::build::Profile,f64) {
        let p = self.pitch();
        let (lo,hi) = (self.rp-self.ded,self.rp+self.add);
        let z0 = self.x0-2.*p;
        let section = polygon(&[[lo,0.,z0-self.half(lo)],[hi,0.,z0-self.half(hi)],[hi,0.,z0+self.half(hi)],[lo,0.,z0+self.half(lo)]]);
        (section,((self.x1-z0)/p).ceil()+2.)
    }
    /// The worm's thread: its section screwed a turn past either end and cut to them, then laid
    /// along x through (0, e, h).
    pub(crate) fn thread(&self) -> Brep {
        let (p,(section,turns)) = (self.pitch(),self.section());
        let thread = screwed(&section,[0.;3],[0.,0.,1.],self.hand*TAU*turns,p*turns).unwrap();
        let thread = kept(&thread,[0.,0.,self.x1],[0.,0.,-1.],0.).unwrap();
        let thread = kept(&thread,[0.,0.,self.x0],[0.,0.,1.],0.).unwrap();
        thread.moved(&Rigid::turn([0.;3],[0.,1.,0.],FRAC_PI_2).then(&Rigid {t:[0.,self.e,self.h],..Rigid::identity()}))
    }
    /// The ring.
    pub(crate) fn blank(&self) -> Brep {
        let up = [0.,0.,1.];
        let outer = prism(&disc([0.,0.,self.zb],up,self.ro),0.,self.zt-self.zb).unwrap();
        let bore = prism(&disc([0.,0.,self.zb-1.],up,self.ri),0.,self.zt-self.zb+2.).unwrap();
        cad_kernel::boolean::combined(&outer,&bore,cad_kernel::boolean::Op::Cut,0.).unwrap()
    }
    /// The worm turning at 1 about its axis seen from the ring turning at `hand / teeth` about z.
    pub(crate) fn path(&self) -> Trajectory {
        let worm = Trajectory::Twist(Screw {origin:[0.,self.e,self.h],axis:[1.,0.,0.],ratio:1.,advance:0.});
        let ring = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:self.hand/self.teeth as f64,advance:0.});
        Trajectory::Relative {source:Box::new(worm),observer:Box::new(ring)}
    }
    /// The roll: a turn of the ring.
    pub(crate) fn roll(&self) -> [f64;2] { [0.,TAU*self.teeth as f64] }
    /// The ring hobbed.
    pub(crate) fn build(&self) -> Result<Brep,cad_kernel::swept::closed::Unbuilt> {
        let blank = self.blank();
        cad_kernel::graph::cut_from(&blank,&self.thread(),&self.path(),self.roll(),0.01,cad_kernel::geom::tolerance(blank.size()))
    }
    /// The worm's lowest point: nothing of the ring below it is ever removed.
    fn lowest(&self) -> f64 { self.h-self.rp-self.add }

    /// **The definition read at a point** (the ring's at radius `rho`, angle `a` about z and height
    /// `z`): whether some t of the roll puts it in the thread. The ring turned by `hand` t / `teeth`
    /// brings it to `q` in the worm's frame, where it is in the thread turned by t iff `x0 ≤ x ≤
    /// x1`, `rp − ded ≤ r ≤ rp + add` and `|ξ| ≤ half(r)`, `ξ = x − hand (π m / 2π)(θ − t)` wrapped
    /// to a pitch. The search steps by the worst violation over a bound on its rate, so no t is
    /// skipped: `q` moves at `v = ρ / teeth`, ξ at most `v + (π m / 2π)(1 + v / r)` (each step at
    /// most `CAP`, so r stays above `r − v CAP`), the flank's bound at `v tan alpha`.
    pub(crate) fn removed(&self,rho: f64,a: f64,z: f64) -> bool {
        const CAP: f64 = 0.5;
        let (p,ta) = (self.pitch(),self.alpha.tan());
        let lead = p/TAU;
        let n = self.teeth as f64;
        let v = rho/n;
        let (mid,band) = (self.rp+0.5*(self.add-self.ded),0.5*(self.add+self.ded));
        let mut t = 0.;
        while t <= TAU*n {
            let al = a+self.hand*t/n;
            let (x,dy,dz) = (rho*al.cos(),rho*al.sin()-self.e,z-self.h);
            let r = dy.hypot(dz);
            let (mut e,mut k) = (self.x0-x,v);
            for (f,rate) in [(x-self.x1,v),((r-mid).abs()-band,v)] { if f > e { (e,k) = (f,rate) } }
            if e <= 0. {
                let xi = (x-self.hand*lead*(dz.atan2(dy)-t)+0.5*p).rem_euclid(p)-0.5*p;
                e = xi.abs()-self.half(r);
                if e <= 0. { return true }
                k = v+lead*(1.+v/(r-v*CAP).max(1e-3))+ta*v;
            }
            t += (e/k).min(CAP).max(1e-12);
        }
        false
    }

    /// **The volume the definition leaves** (the reference): the ring less the share of a jittered
    /// grid of `n`³ points over one pitch of it, between the worm's lowest point and the ring's top,
    /// that the definition removes; and that share's standard error, as a volume.
    pub(crate) fn volume_by_definition(&self,n: usize,seed: u64) -> (f64,f64) {
        let mut draw = seed|1;
        let mut next = || { draw ^= draw << 13; draw ^= draw >> 7; draw ^= draw << 17; (draw >> 11) as f64/(1u64 << 53) as f64 };
        let (zl,zh) = (self.lowest().max(self.zb),self.zt);
        let c = n as f64;
        let mut points = Vec::with_capacity(n*n*n);
        for i in 0..n { for j in 0..n { for l in 0..n {
            let rho = (self.ri*self.ri+(i as f64+next())/c*(self.ro*self.ro-self.ri*self.ri)).sqrt();
            let a = (j as f64+next())/c*TAU/self.teeth as f64;
            points.push((rho,a,zl+(l as f64+next())/c*(zh-zl)));
        } } }
        let hits: usize = std::thread::scope(|s| {
            let chunks: Vec<_> = points.chunks(points.len().div_ceil(8).max(1)).map(|ch| s.spawn(move || ch.iter().filter(|&&(r,a,z)| self.removed(r,a,z)).count())).collect();
            chunks.into_iter().map(|h| h.join().unwrap()).sum()
        });
        let ring = PI*(self.ro*self.ro-self.ri*self.ri);
        let share = hits as f64/points.len() as f64;
        let slab = ring*(zh-zl);
        // (a jittered grid's error is at most the plain draw's)
        (ring*(self.zt-self.zb)-slab*share,slab*(share*(1.-share)/points.len() as f64).sqrt())
    }

    /// **A drawing of the family drawn at random** within its statement: a thread neither pointed at
    /// its crest nor closed at its root, its pitch line within a fraction of the addendum of the
    /// ring's pitch plane, the ring's top below the worm's core and above its lowest point, the
    /// ring's hole past the worm's band at its top (so the worm's end at x0, which stands within
    /// the hole, never reaches the ring), and the worm's far end past the ring.
    pub(crate) fn drawn(next: &mut dyn FnMut() -> f64) -> Helicon {
        let mut between = |a: f64,b: f64| a+(b-a)*next();
        let m = between(1.,3.);
        let p = PI*m;
        let add = between(0.8,1.25)*m;
        let ded = between(add,1.3*m);
        let alpha = between(12.,28.).to_radians().min(((0.25-0.06)*p/add).atan());
        // (the root's thickness short of the pitch: neighbouring turns apart)
        let alpha = alpha.min(((0.5-0.25-0.06)*p/ded).atan());
        let rp = between((ded+1.5).max(3.*m),8.*m);
        let h = rp+between(-0.3,0.3)*add;
        let zt = h-rp+between(-0.5,0.9)*ded;
        let zt = zt.max(h-rp-add+0.3*add);
        let zb = h-rp-add-between(1.,3.)*m;
        let e = between(1.5,5.)*rp;
        let wide = ((rp+add).powi(2)-(h-zt).powi(2)).max(0.).sqrt();
        let ri = e+wide+between(0.02,0.3)*e;
        let ro = ri*between(1.12,1.6);
        let g = (ri*ri-(e+wide).powi(2)).sqrt();
        let x0 = between(-0.7,0.7)*g;
        let s = (ro*ro-(e-wide).max(0.).powi(2)).sqrt();
        let x1 = s*between(1.03,1.3);
        let hand = if between(0.,1.) < 0.5 { 1. } else { -1. };
        let teeth = between(12.,61.).floor() as usize;
        Helicon {m,rp,add,ded,alpha,hand,teeth,e,h,ri,ro,zb,zt,x0,x1}
    }
}

/// A seeded draw in [0, 1).
fn draws(seed: u64) -> impl FnMut() -> f64 {
    let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15)|1;
    move || { s ^= s << 13; s ^= s >> 7; s ^= s << 17; (s >> 11) as f64/(1u64 << 53) as f64 }
}

/// One drawing built, checked, and its volume held to its definition's within `sigmas` of its error.
fn holds(hx: &Helicon,n: usize,sigmas: f64) -> Result<(f64,f64,f64,usize,f64),String> {
    let clock = std::time::Instant::now();
    let cut = hx.build().map_err(|u| format!("refused: {u:?}"))?;
    let took = clock.elapsed().as_secs_f64();
    let tol = cad_kernel::geom::tolerance(hx.blank().size());
    cut.check(tol).map_err(|e| format!("invalid: {e:?}"))?;
    let v = cad_kernel::props::volume(&cut);
    let (reference,error) = hx.volume_by_definition(n,0x2545F4914F6CDD1D);
    if !((v-reference).abs() <= sigmas*error+1e-6*reference) {
        return Err(format!("its volume {v} against the definition's {reference} ± {error} ({:.1} σ)",(v-reference)/error))
    }
    Ok((v,reference,error,cut.faces().len(),took))
}

/// **The family hobbed across its parameters** (fuzzed): drawings at random within its statement
/// (`Helicon::drawn`) — module, pitch radius, addendum and dedendum, pressure angle, hand, teeth,
/// the worm's offset and height and ends, the ring's radii and heights — each built, valid, and its
/// volume its definition's within five standard errors of a 20³ grid of a pitch, or refused by
/// name: never built wrong (a judge's `Wrong`, an invalid solid, a volume off its definition, a
/// panic). Most are built: of these twelve, two are refused today (8, the trim's sheets not
/// closing; 11, the crest's fan turned back where the sheets cross, an undercut).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, a dozen helicons built and read point by point")]
fn the_helicon_family_is_hobbed_across_its_parameters() {
    let (mut built,mut refused,mut wrong) = (0,Vec::new(),Vec::new());
    for seed in 1..=12u64 {
        let hx = Helicon::drawn(&mut draws(seed));
        match std::panic::catch_unwind(|| holds(&hx,20,5.)) {
            Ok(Ok((v,r,e,f,s))) => { eprintln!("helicon {seed}: {v:.4} against {r:.4} ± {e:.4}, {f} faces, {s:.2} s"); built += 1 }
            Ok(Err(why)) if why.starts_with("refused: ") && !why.starts_with("refused: Wrong") => {
                eprintln!("helicon {seed}: {why}"); refused.push(seed) }
            Ok(Err(why)) => { eprintln!("helicon {seed}: {hx:?}: {why}"); wrong.push(seed) }
            Err(_) => { eprintln!("helicon {seed}: {hx:?}: panicked"); wrong.push(seed) }
        }
    }
    assert!(wrong.is_empty(),"helicons {wrong:?} not built as their definitions");
    assert!(built >= 10,"only {built} of 12 helicons built, {refused:?} refused");
}

/// **Fuzzing at will** (`HELICON_FUZZ=from..to`, each seed's drawing built and held to its
/// definition, the outcome of each printed): the exploration the family's test is a sample of.
#[test]
#[ignore = "exploration: HELICON_FUZZ=from..to"]
fn helicon_fuzz() {
    let Ok(range) = std::env::var("HELICON_FUZZ") else { return };
    let (a,b) = range.split_once("..").expect("from..to");
    let n: usize = std::env::var("HELICON_POINTS").ok().and_then(|x| x.parse().ok()).unwrap_or(16);
    let mut failed = Vec::new();
    for seed in a.parse::<u64>().unwrap()..b.parse::<u64>().unwrap() {
        let hx = Helicon::drawn(&mut draws(seed));
        match std::panic::catch_unwind(|| holds(&hx,n,5.)) {
            Ok(Ok((v,r,e,f,s))) => eprintln!("FUZZ {seed} ok {s:.2} s, {f} faces: {v:.3} against {r:.3} ± {e:.3}"),
            Ok(Err(why)) => { eprintln!("FUZZ {seed} FAILED {hx:?}: {}",&why[..why.len().min(600)]); failed.push(seed) }
            Err(_) => { eprintln!("FUZZ {seed} PANICKED {hx:?}"); failed.push(seed) }
        }
    }
    eprintln!("FUZZ failed: {failed:?}");
}

/// **A thread screwed many turns and kept between two planes is read point by point, either hand**
/// (`query::face_box`, `Brep::face_bounds`): seed 3's thread of the family, 18 turns of a trapezoid
/// screwed up z, kept above one plane and below another. Each flank's face winds round the axis;
/// its box was read off 17 points along each edge, more than a turn apart, and fell short of the
/// flank's sides, so a ray from a point inside the thread read no crossing of it there, the point
/// out — the second plane's section kept and dropped at once ("a shell of the arrangement is kept on
/// one side of a plane"), for a left hand always and for a right where the samples fell so. Now every
/// face's box holds every point of it, every point of the section at the second plane reads where
/// the thread's definition puts it against the once-cut thread, and the two hands keep one volume.
#[test]
fn a_thread_kept_between_two_planes_is_read_point_by_point_either_hand() {
    let hx = Helicon::drawn(&mut draws(3));
    let (p,(section,turns)) = (hx.pitch(),hx.section());
    let ((lo,hi),z0) = ((hx.rp-hx.ded,hx.rp+hx.add),hx.x0-2.*p);
    assert!(turns >= 18.,"{turns} turns");
    let mut volumes = Vec::new();
    for hand in [1.,-1.] {
        let thread = screwed(&section,[0.;3],[0.,0.,1.],hand*TAU*turns,p*turns).unwrap();
        let once = kept(&thread,[0.,0.,hx.x0],[0.,0.,1.],0.).unwrap();
        let located = cad_kernel::Located::new(&once,1e-7);
        // (every point of each face within its box)
        for (fi,f) in once.faces().iter().enumerate() {
            let [[u0,v0],[u1,v1]] = located.parameter_box(fi);
            let (blo,bhi) = located.face_box(fi);
            for i in 0..=12 { for j in 0..=40 {
                let q = f.surface.point([u0+(u1-u0)*i as f64/12.,v0+(v1-v0)*j as f64/40.]);
                if located.face_place(fi,q) != cad_kernel::Place::In { continue }
                assert!((0..3).all(|k| q[k] >= blo[k] && q[k] <= bhi[k]),"hand {hand}: {q:?} of face {fi} outside its box {:?}",(blo,bhi));
            } }
        }
        // (the section at the second plane: each point where the definition puts it, a margin off
        // the flanks and the cylinders)
        let mut wrong = Vec::new();
        for i in 0..8 { for j in 0..120 {
            let r = lo+(hi-lo)*(0.05+0.9*i as f64/7.);
            let th = TAU*j as f64/120.;
            let q = [r*th.cos(),r*th.sin(),hx.x1];
            let xi = (q[2]-z0-hand*p*th/TAU+0.5*p).rem_euclid(p)-0.5*p;
            if (xi.abs()-hx.half(r)).abs() < 0.05 { continue }
            let inside = xi.abs() < hx.half(r);
            if (located.solid_place(q) == cad_kernel::Place::In) != inside { wrong.push(q) }
        } }
        assert!(wrong.is_empty(),"hand {hand}: {} points of the section read on the wrong side, e.g. {:?}",wrong.len(),wrong.first());
        let twice = kept(&once,[0.,0.,hx.x1],[0.,0.,-1.],0.).unwrap_or_else(|e| panic!("hand {hand}: {e:?}"));
        twice.check(1e-6).unwrap_or_else(|e| panic!("hand {hand}: {e:?}"));
        volumes.push(cad_kernel::props::volume(&twice));
    }
    assert!((volumes[0]-volumes[1]).abs() <= 1e-6*volumes[0],"the two hands' volumes {volumes:?}");
}
