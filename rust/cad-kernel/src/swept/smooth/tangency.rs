//! **Where a contact curve touches an edge of its faces** (#1104): on one side of the instant a
//! curve of a group and, along the edge, a stretch — *whole* — and on the other the curve parted in
//! two and the stretch with it, a gap opened between — *split*: two roots of the group's `g` along
//! the chain born at one place. Drawn along the chain against the roll the two roots are one curve,
//! turning there, so a wall ended at one of them has a corner of no angle at the instant, and no
//! grid along the roll holds the pieces either side of it.
//!
//! On the group's *surface*, which goes on past its edge, nothing happens there: the contact
//! (`g = 0`) is one curve, passing over the edge between the two roots; and the edge carried along
//! the motion is one sheet, gap or none. So the whole curve and the whole stretch are followed on
//! past the instant a station or two (`Smooth::over`, `Event::over`), and handed over to the split
//! pieces there, where the gap is open: their walls cut in three across, the first row of each split
//! piece the last of its part. What the middle parts lay past the contact bounds nothing — the
//! curve's part past a convex edge stands off the tool, and an edge's points carried along the
//! motion stay within the sweep — and the two touch along the roots' curve, which is known
//! (`Smooth::touch`), and which stands wholly in them (read so, `plans`, or refused).

use super::*;
use crate::geom::Curve;

/// How many stations past the first with the gap open the walls are handed over at (`Event`).
const HANDED: i64 = 1;

/// The most points a touch is read at (`Smooth::touch`).
const TOUCH_POINTS: usize = 1025;

/// How many stretches of a touch its place in the parts either side of it is read between (`plans`).
const TOUCH_READ: usize = 16;

/// How far a root may stand between two stations either side of a tangency from where it was, along
/// its chain (`events`): of an edge.
const NEARBY: f64 = 0.25;

/// How near its corner a branch's end stands to be marched on to it (`general::SHORT`) beside a
/// tangency: the band it is born in is short there and the walls part slowly, so the trace stops a
/// larger part of its length from the corner (a twentieth and a thirty-fifth in two tapered
/// worms). The march proves itself, on both walls all the way and at the corner, or is not taken.
pub(super) const SHORT: f64 = 1./8.;

/// **A tangency of the contact with an edge** (see the module), by its pieces at the tracking's start:
/// two curves and two stretches (`split`: a curve, the stretch at its root, the other's stretch and
/// the other curve, in the chain's order) and a curve and a stretch (`whole`).
#[derive(Clone,Debug)]
pub struct Event {
    pub chain: usize,
    pub group: usize,
    pub split: [usize;4],
    pub whole: [usize;2],
    /// Per piece of `split`, whether it is walked as the whole piece it is part of is.
    pub(super) along: [bool;4],
    /// Whether the whole pieces' first ends are at the first of `split`'s two sides.
    pub(super) forward: [bool;2],
    /// Whether the split pieces are the ones whose lives end here, the whole ones' then beginning.
    pub ends_split: bool,
    /// The station the walls are handed over at and the last of the whole pieces' own, of the split
    /// pieces' numbering and of the whole ones'.
    pub handed: [i64;2],
    pub(super) last: i64,
    /// The whole pieces followed on, from the station `last` to the one handed over at.
    pub(super) over: Period,
}

impl Event {
    /// The two roots the split pieces part at, along the chain, at the instant handed over.
    pub fn roots(&self,lives: &Lives) -> Option<[f64;2]> {
        // (the stretch below the gap by its upper root of the group's, and the one above by its lower)
        let roots = |p: usize| -> Option<Vec<f64>> {
            let (data,q,j) = lives.member(p,self.handed[0])?;
            let s = &data.states[j];
            Some(ties(s,q).iter().filter_map(|t| match t { Tie::Root(k) if s.roots[*k].group == self.group => Some(s.roots[*k].x),_ => None }).collect())
        };
        let low = roots(self.split[1])?.into_iter().max_by(f64::total_cmp)?;
        let high = roots(self.split[2])?.into_iter().min_by(f64::total_cmp)?;
        Some([low,high])
    }
}

/// The ends of a piece of `state`, as ties.
fn ties(state: &State,p: usize) -> [Tie;2] {
    match &state.pieces[p] { Held::Curve {ends,..} => ends.map(Tie::Root),Held::Stretch {ends,..} => *ends }
}

impl<'a> Smooth<'a> {
    /// The roots of the `side`th group's `g` along chain `c` between its places `i − 1` and `i`, none
    /// of them within a hair of one of `held` (numbers along it): each change of sign between them.
    fn unheld(&self,c: usize,side: usize,i: usize,held: &[f64],w: &Twist) -> Vec<f64> {
        let (x0,x1) = (self.places[c][i-1].0,self.places[c][i].0);
        let hair = 1e-6*(x1-x0);
        let group = self.chains[c].groups[side];
        let mut cuts = vec![x0];
        let mut within: Vec<f64> = held.iter().copied().filter(|&x| x > x0-hair && x < x1+hair).collect();
        within.sort_by(f64::total_cmp);
        for x in within { cuts.extend([(x-hair).max(x0),(x+hair).min(x1)]) }
        cuts.push(x1);
        cuts.chunks(2).filter_map(|k| {
            let (a,b) = (k[0],k[1]);
            if !(b > a) { return None }
            let g = |x: f64| self.chain_g(c,group,x,w);
            let (ga,gb) = (g(a)?,g(b)?);
            ((ga < 0.) != (gb < 0.)).then(|| crate::util::roots::bracketed_root(g,a,ga,b,gb,1e-15*x1.max(1.)))
        }).collect()
    }

    /// Whether the root `x` of `group`'s `g` along chain `c` is on the contact curve from `a` to `b`
    /// whose held points are `uv`: the curve's point at its fraction is it.
    fn carried_over(&self,group: usize,w: &Twist,[a,b]: [V;2],uv: &[Uv],c: usize,x: f64) -> bool {
        let p = self.chain_at(c,x);
        let f = fraction(p,a,b);
        if !(f > 0. && f < 1.) { return false }
        let i = ((f*(uv.len()+1) as f64).round() as usize).clamp(1,uv.len());
        let s = self.group_surface(group).0;
        self.on_curve(group,w,a,b,f,uv[i-1]).is_some_and(|q| distance(s.point(q),p) <= 1e-7*self.brep.size())
    }

    /// **Whether every root of the `side`th group's `g` none holds between chain `c`'s places `i − 1`
    /// and `i` is one a contact curve held passes over** (`advance`, `Smooth::over`): on it, on the
    /// group's surface, and there is one. `held` the roots held there, `curves` the group's held
    /// curves under `w`, their ends and points.
    pub(super) fn passed_over(&self,c: usize,side: usize,i: usize,held: &[f64],curves: &[([V;2],&[Uv])],w: &Twist) -> bool {
        let roots = self.unheld(c,side,i,held,w);
        !roots.is_empty() && roots.iter().all(|&x| curves.iter().any(|&(ends,uv)| self.carried_over(self.chains[c].groups[side],w,ends,uv,c,x)))
    }

    /// **The tangencies between the stations of `lives`** (`Event`): among the pieces whose lives end
    /// on the way ahead and those whose lives begin on the way behind, each set of four split and
    /// two whole that stand at one place of a chain either side of one instant, whose whole pieces
    /// are followed on past it (`Smooth::over`) to a station every split one is alive at.
    pub fn events(&self,lives: &Lives,path: &Trajectory) -> Result<Vec<Event>,Unbuilt> {
        let n = STATIONS as i64;
        let count = lives.next.len();
        // the last station each piece ending ahead is alive at, and the first of each beginning behind
        let ahead: Vec<Option<i64>> = (0..count).map(|q| lives.next[q].is_none().then(|| (0..=n).take_while(|&j| lives.ahead.states[j as usize].alive[q]).last()).flatten()).collect();
        let behind: Vec<Option<i64>> = (0..count).map(|q| lives.before[q].is_none().then(|| (0..=n).take_while(|&j| lives.behind.states[j as usize].alive[q]).last().map(|j| -j)).flatten()).collect();
        let state = |ahead: bool,m: i64| if ahead { &lives.ahead.states[m as usize] } else { &lives.behind.states[(-m) as usize] };
        let mut out: Vec<Event> = Vec::new();
        for ends_split in [true,false] {
            let (from,to) = if ends_split { (&ahead,&behind) } else { (&behind,&ahead) };
            // (the way from the split pieces to the instant)
            let way = if ends_split { 1i64 } else { -1 };
            for a in 0..count {
                let Some(ma) = from[a] else { continue };
                let sa = state(ends_split,ma);
                let Held::Curve {group,ends,..} = &sa.pieces[a] else { continue };
                for ia in 0..2 {
                    let r1 = sa.roots[ends[ia]];
                    let c = r1.chain;
                    // the group's next root up the chain, another curve's end, both of whose
                    // stretches run away from the gap
                    let at = |k: usize| (0..count).filter(|&p| sa.alive[p]).find_map(|p| match &sa.pieces[p] {
                        Held::Curve {ends,..} => ends.iter().position(|&x| x == k).map(|i| (p,i)),_ => None });
                    let stretch = |k: usize| (0..count).filter(|&p| sa.alive[p]).find_map(|p| match &sa.pieces[p] {
                        Held::Stretch {ends,..} => ends.iter().position(|&x| x == Tie::Root(k)).map(|i| (p,i)),_ => None });
                    let Some(k2) = (0..sa.roots.len()).filter(|&k| sa.roots[k].chain == c && sa.roots[k].group == *group && sa.roots[k].x > r1.x && at(k).is_some())
                        .min_by(|&x,&y| sa.roots[x].x.total_cmp(&sa.roots[y].x)) else { continue };
                    let r2 = sa.roots[k2];
                    let (Some((b,ib)),Some((s1,i1)),Some((s2,i2))) = (at(k2),stretch(ends[ia]),stretch(k2)) else { continue };
                    if b == a || s1 == s2 { continue }
                    let split = [a,s1,s2,b];
                    if split.iter().any(|&p| from[p].is_none_or(|m| (m-ma).abs() > 1)) { continue }
                    let (x,y) = (ties(sa,s1)[1-i1],ties(sa,s2)[1-i2]);
                    if !(self.tie_x(sa,x) < r1.x && self.tie_x(sa,y) > r2.x) { continue }
                    let (oa,ob) = (ties(sa,a)[1-ia],ties(sa,b)[1-ib]);
                    // the whole ones the other side: ends where the split ones' outer ends are, by
                    // the chain, its group there and nearly its number
                    let e = split.iter().map(|&p| from[p].unwrap()).min_by_key(|&m| m*way).unwrap();
                    let whole = |curve: bool,[t0,t1]: [Tie;2]| -> Option<(usize,bool,i64)> {
                        let mut found = None;
                        for p in 0..count {
                            // (read a period from the split ones', at the first station past the
                            // instant, whose own end may be past it the other way)
                            let Some(m) = to[p] else { continue };
                            let at = e+way-way*n;
                            if (at-m)*way < 0 || !(-n..=n).contains(&at) { continue }
                            let sw = state(!ends_split,at);
                            if !sw.alive[p] || matches!(sw.pieces[p],Held::Curve {..}) != curve { continue }
                            let same = |t: Tie,u: Tie| match (t,u) {
                                (Tie::Root(i),Tie::Root(j)) => { let (r,q) = (sa.roots[i],sw.roots[j]); r.chain == q.chain && r.group == q.group && (r.x-q.x).abs() <= NEARBY }
                                (t,u) => t == u,
                            };
                            let [u0,u1] = ties(sw,p);
                            let forward = if same(t0,u0) && same(t1,u1) { true } else if same(t0,u1) && same(t1,u0) { false } else { continue };
                            if found.replace((p,forward,at)).is_some() { return None }
                        }
                        found
                    };
                    let (Some((wc,fc,last)),Some((wt,ft,_))) = (whole(true,[oa,ob]),whole(false,[x,y])) else { continue };
                    // the whole ones followed on past the instant, in eighths of a station
                    let split_at = e-way*HANDED;
                    if split.iter().any(|&p| lives.member(p,split_at).is_none()) { continue }
                    let over = self.followed_on(state(!ends_split,last),path,lives,last,-way,1+HANDED)?;
                    if over.states.last().is_none_or(|s| !s.alive[wc] || !s.alive[wt]) { continue }
                    if crate::debug() { eprintln!("smooth: a contact curve on group {group} touches chain {c} beside {}, pieces {split:?} and {:?}, handed over at station {split_at}",r1.x,[wc,wt]) }
                    out.push(Event {chain:c,group:*group,split,whole:[wc,wt],
                        along:[(ia == 1) == fc,(i1 == 1) == ft,(i2 == 0) == ft,(ib == 0) == fc],forward:[fc,ft],ends_split,
                        handed:[split_at,last-way*(1+HANDED)],last,over});
                }
            }
        }
        Ok(out)
    }

    /// The contact held at the station `m` followed on `steps` stations the way `way`, its curves
    /// held whole over the edges they pass (`Smooth::over`), each station's in eighths.
    fn followed_on(&self,state: &State,path: &Trajectory,lives: &Lives,m: i64,way: i64,steps: i64) -> Result<Period,Unbuilt> {
        let (mut at,mut states) = (vec![lives.instant(m)],vec![state.clone()]);
        for i in 0..steps {
            let (s0,s1) = (lives.instant(m+way*i),lives.instant(m+way*(i+1)));
            let mut x = states.last().unwrap().clone();
            for k in 1..=8 { x = self.advance(&x,&Twist::body(path.at(s0+(s1-s0)*k as f64/8.)?)) }
            at.push(s1);
            states.push(x);
        }
        Ok(Period {at,states})
    }

    /// **The curve two walls touch along past a tangency** (see the module): the two roots of
    /// `group`'s `g` along chain `c`, `pair` at the instant `far`, from the first back to the tip,
    /// between `far` and `none` where there are none, and on to the second, where the motion carries
    /// them; and the roll and the place along the chain of some of its points (`TOUCH_READ`). The
    /// roots part as the square root of the roll from the tip, so it is read evenly in that.
    pub fn touch(&self,path: &Trajectory,(c,group): (usize,usize),pair: [f64;2],[none,far]: [f64;2],tol: f64) -> Result<(Curve,Vec<(f64,f64)>),Unbuilt> {
        let n = self.chains[c].edges.len() as f64;
        let lost = |what: &str,s: f64| Unbuilt::failed(format!("a contact curve touching chain {c}: {what} not found, at roll {s}"));
        let twist = |s: f64| -> Result<Twist,Unbuilt> { Ok(Twist::body(path.at(s)?)) };
        let sign = {
            let g = self.chain_g(c,group,0.5*(pair[0]+pair[1]),&twist(far)?).ok_or_else(|| lost("its speed",far))?;
            if g < 0. { -1. } else { 1. }
        };
        // where `g` is most, signed as it is between the two roots, and it: the root of its rate along
        // the chain, stepped to uphill from `from` — the roots run along the chain as they part, so
        // no two places of it stand either side of them at every instant
        let step = (pair[1]-pair[0])/16.;
        let speed = |x: f64,w: &Twist| self.chain_g(c,group,x,w).map(|g| sign*g);
        let deepest = |w: &Twist,from: f64| -> Option<(f64,f64)> {
            let h = 1e-6*(pair[1]-pair[0]);
            let rate = |x: f64| Some(speed((x+h).min(n),w)?-speed((x-h).max(0.),w)?);
            let (mut x,mut d) = (from,rate(from)?);
            let up = if d > 0. { step } else { -step };
            for _ in 0..64 {
                let y = x+up;
                if !(y >= 0. && y <= n) { return None }
                let dy = rate(y)?;
                if (dy > 0.) != (d > 0.) {
                    let x = crate::util::roots::bracketed_root(rate,x,d,y,dy,1e-12*n);
                    return Some((x,speed(x,w)?))
                }
                (x,d) = (y,dy);
            }
            None
        };
        // (each instant's sought from the last's, halved towards the one with none)
        let (mut on,mut off) = (far,none);
        let mut at = deepest(&twist(on)?,0.5*(pair[0]+pair[1])).filter(|x| x.1 > 0.).ok_or_else(|| lost("its tip",on))?;
        for _ in 0..200 {
            let m = 0.5*(on+off);
            if m == on || m == off { break }
            match deepest(&twist(m)?,at.0) { Some(x) if x.1 > 0. => (on,at) = (m,x),_ => off = m }
        }
        if off == none { return Err(lost("its tip",on)) }
        let tip = (on,at.0);
        let middle = deepest(&twist(far)?,0.5*(pair[0]+pair[1])).ok_or_else(|| lost("a root",far))?.0;
        let place = |psi: f64| -> Result<(f64,f64),Unbuilt> {
            let part = psi*psi;
            if psi == -1. { return Ok((far,pair[0])) }
            if psi == 1. { return Ok((far,pair[1])) }
            let s = tip.0+(far-tip.0)*part;
            let w = twist(s)?;
            let (mid,most) = deepest(&w,tip.1+(middle-tip.1)*part).ok_or_else(|| lost("a root",s))?;
            let out = if psi < 0. { -step } else { step };
            let (mut x,mut g) = (mid,most);
            loop {
                if !(g > 0.) { return Ok((s,x)) }
                let y = x+out;
                if !(y >= 0. && y <= n) || (y-mid).abs() > 2.*(pair[1]-pair[0]) { return Err(lost("a root",s)) }
                let gy = speed(y,&w).ok_or_else(|| lost("a root",s))?;
                if gy <= 0. { return Ok((s,crate::util::roots::bracketed_root(|x| speed(x,&w),x,g,y,gy,1e-15*n))) }
                (x,g) = (y,gy);
            }
        };
        // (the tip's place where the middle of its two roots runs to: the nearer the tip a root is
        // read, the more of its place is rounding's, so read from two pairs a way off it, their
        // middles straying as the square of the way)
        let between = |psi: f64| -> Result<f64,Unbuilt> { Ok(0.5*(place(-psi)?.1+place(psi)?.1)) };
        let middle_of_tip = (4.*between(1./64.)?-between(1./32.)?)/3.;
        let place = |psi: f64| if psi == 0. { Ok((tip.0,middle_of_tip)) } else { place(psi) };
        let point = |psi: f64| -> Result<V,Unbuilt> {
            let (s,x) = place(psi)?;
            Ok(path.pose(s)?.point(self.chain_at(c,x)))
        };
        let mut count = 65;
        loop {
            let t: Vec<f64> = (0..count).map(|i| 2.*i as f64/(count-1) as f64-1.).collect();
            let pts: Vec<V> = crate::util::par::indices(count,|i| point(t[i])).into_iter().collect::<Result<_,_>>()?;
            let curve = crate::nurbs::interpolate(&pts,&t,3).ok_or_else(|| lost("its touch",tip.0))?;
            let off = crate::util::par::indices(count-1,|i| { let m = 0.5*(t[i]+t[i+1]); Ok(distance(curve.point(m),point(m)?)) })
                .into_iter().collect::<Result<Vec<f64>,Unbuilt>>()?.into_iter().fold(0.,f64::max);
            if crate::debug() { eprintln!("smooth: a touch along chain {c} from its tip at {:?}, {count} points, {off:.1e} off",tip) }
            if off <= 0.1*tol {
                let read = (0..=TOUCH_READ).map(|k| place(2.*k as f64/TOUCH_READ as f64-1.)).collect::<Result<_,_>>()?;
                return Ok((Curve::BSpline(std::sync::Arc::new(curve)),read))
            }
            if 2*count-1 > TOUCH_POINTS { return Err(Unbuilt::failed(format!("a contact curve touching chain {c}: the walls' touch {off} off, read at {count} points"))) }
            count = 2*count-1;
        }
    }
}

impl<'a> Smooth<'a> {
    /// **The part of a followed piece between two places along it** (`Strip::part`): a curve's its
    /// own curve, its points at even fractions between its own ends; so its fold is read, and it is
    /// clipped, as a whole one's is.
    pub(super) fn part_of(&self,f: Followed,part: [f64;2],w: &Twist) -> Result<Followed,Unbuilt> {
        if part == [0.,1.] { return Ok(f) }
        let new = [self.along(&f,part[0],w)?,self.along(&f,part[1],w)?];
        Ok(match f {
            Followed::Stretch {chain,s:[a,b],x,on} => {
                let s = part.map(|p| a+(b-a)*p);
                let at = |k: usize| if part[k] <= 0. { x[0] } else if part[k] >= 1. { x[1] } else { self.at_arc(chain,s[k]) };
                Followed::Stretch {chain,x:[at(0),at(1)],s,on:[if part[0] <= 0. { on[0] } else { (chain,false) },if part[1] >= 1. { on[1] } else { (chain,false) }]}
            }
            Followed::Curve {group,ref uv,on,..} => {
                let s = self.group_surface(group).0;
                let n = uv.len();
                let held: Vec<Option<Uv>> = (1..=n).map(|i| {
                    let t = i as f64/(n+1) as f64;
                    let p = part[0]+(part[1]-part[0])*t;
                    let k = ((p*(n+1) as f64).round() as usize).clamp(1,n);
                    let (seed,_) = foot(s,self.along(&f,p,w).ok()?,uv[k-1]);
                    self.on_curve(group,w,new[0],new[1],t,seed)
                }).collect();
                let seed = held.iter().flatten().next().copied().unwrap_or(uv[0]);
                let uv = self.threaded(group,w,new[0],new[1],held,seed).ok_or_else(|| Unbuilt::failed("a part of a contact curve not read"))?;
                Followed::Curve {group,ends:new,uv,on}
            }
        })
    }
}

/// **A piece of a run's walls over a part of the roll** (`Plan`): a piece by its life (`Lives::lives`),
/// whether it is walked back, the part of the way along it (walked its own way) laid, and the tag of
/// the wall it is, one tag's walls one sheet across the instants between parts of the roll.
#[derive(Clone,Copy,Debug)]
pub(super) struct Strip { pub life: usize,pub back: bool,pub part: [f64;2],pub tag: usize }

/// **A run of the contact's pieces whose walls are laid together** (`candidates`): the parts of the
/// roll it is laid over, between stations, each its strips one after another; and the tags of the
/// walls that touch, with the curve they touch along (`Smooth::touch`).
#[derive(Clone,Debug)]
pub(super) struct Plan { pub over: Vec<([i64;2],Vec<Strip>)>,pub touches: Vec<([usize;2],Curve)> }

impl Plan {
    /// The run of `pieces` over the stations `[a, b]`, whole.
    pub fn whole(pieces: &[(usize,bool)],[a,b]: [i64;2]) -> Plan {
        Plan {over:vec![([a,b],pieces.iter().enumerate().map(|(tag,&(life,back))| Strip {life,back,part:[0.,1.],tag}).collect())],touches:Vec::new()}
    }
}

/// **The runs about the contact's tangencies** (`Event`): from each event with a piece near the
/// reach, its pieces, the lives of the split and the whole numbered so they meet at it, and with them
/// the pieces next to any of them, near the reach (`near`: a life's stations near it, and whether
/// within), grown one orbit at a time, none twice (`taken`): one period's walls about the event, as a
/// window of one period is of a path with none. Each laid either side of the station its event is
/// handed over at, the whole pieces' walls cut in three there.
pub(super) fn plans(read: &Smooth,lives: &mut Lives,path: &Trajectory,orbit: &[usize],near: &dyn Fn(&Lives,usize) -> Vec<(i64,bool)>,
    taken: &mut std::collections::BTreeSet<usize>,tol: f64) -> Result<Vec<Plan>,Unbuilt> {
    use std::collections::BTreeMap;
    let n = STATIONS as i64;
    let mut out = Vec::new();
    for x in 0..lives.events.len() {
        let e = lives.events[x].clone();
        if taken.contains(&orbit[e.split[0]]) { continue }
        let (lag,other) = (0,if e.ends_split { 1 } else { -1 });
        let split = e.split.map(|q| lives.life(q,lag));
        let whole = e.whole.map(|q| lives.life(q,other));
        let handed = e.handed[0];
        debug_assert_eq!(handed,e.handed[1]+other*n);
        let mut set: BTreeMap<usize,Vec<(i64,bool)>> = split.iter().chain(&whole).map(|&l| (l,near(lives,l))).collect();
        // (its pieces out of the reach about it: the runs of the pieces' own lives stand)
        let about = |m: i64| (m-handed).abs() <= 2+HANDED;
        if !set.values().flatten().any(|&(m,on)| on && about(m)) { continue }
        for l in set.keys() { taken.insert(orbit[lives.lives[*l].0]); }
        grown(lives,orbit,near,&mut set,taken);
        let stations = || set.values().flatten().map(|x| x.0);
        let (a,b) = (stations().min().unwrap_or(handed)-1,stations().max().unwrap_or(handed)+1);
        let (a,b) = (a.min(handed-1),b.max(handed+1));
        // a life that ends within the reach, but at the event
        for (&l,stood) in &set {
            let at_event = split.contains(&l) || whole.contains(&l);
            if let Some(&(m,_)) = stood.iter().find(|&&(m,on)| on && [m-1,m+1].iter().any(|&y| lives.member(l,y).is_none()) && !(at_event && about(m))) {
                return Err(lost_at(lives.instant(m)))
            }
        }
        // the lives laid over each part of the roll
        let split_first = e.ends_split;
        let sides: [Vec<usize>;2] = [true,false].map(|first| set.keys().copied()
            .filter(|l| if split.contains(l) { first == split_first } else if whole.contains(l) { first != split_first } else { true }).collect());
        let parts = [[a,handed],[handed,b]];
        let tag: BTreeMap<usize,usize> = set.keys().copied().enumerate().map(|(i,l)| (l,i)).collect();
        let gaps = [set.len(),set.len()+1];
        // the parts of the whole pieces, from where the roots stand at the instant handed over
        let at = lives.instant(handed);
        let w = Twist::body(path.at(at)?);
        let ends = |l: usize| lives.followed(read,l,handed,&w);
        let [r1,r2] = e.roots(lives).ok_or_else(|| lost_at(at))?;
        let (Followed::Curve {ends:[ca,cb],..},Followed::Stretch {s:[ta,tb],..}) = (ends(whole[0])?,ends(whole[1])?) else { return Err(lost_at(at)) };
        let on_curve = [r1,r2].map(|r| fraction(read.chain_at(e.chain,r),ca,cb));
        let on_chain = [r1,r2].map(|r| (read.arc(e.chain,r)-ta)/(tb-ta));
        let mut cuts: BTreeMap<usize,Vec<([f64;2],usize)>> = BTreeMap::new();
        for (k,f,forward,[t0,t1]) in [(0,on_curve,e.forward[0],[split[0],split[3]]),(1,on_chain,e.forward[1],[split[1],split[2]])] {
            let (f,t) = if forward { (f,[tag[&t0],tag[&t1]]) } else { ([f[1],f[0]],[tag[&t1],tag[&t0]]) };
            if !(f[0] > 0. && f[1] > f[0] && f[1] < 1.) { return Err(Unbuilt::failed(format!("a contact curve touching chain {}: the roots at {f:?} along the whole piece handed over",e.chain))) }
            cuts.insert(whole[k],vec![([0.,f[0]],t[0]),([f[0],f[1]],gaps[k]),([f[1],1.],t[1])]);
        }
        // each side's lives in the order they stand along the contact, and its paths walked so one
        // tag's walls are walked one way either side
        let mut lines: Vec<(usize,Vec<(usize,bool)>)> = Vec::new();
        for (side,on) in sides.iter().enumerate() {
            for line in lined(read,lives,path,on,parts[side],&set)? { lines.push((side,line)) }
        }
        // (how each line walks each tag: true its own piece's way; a part of a whole piece's as the
        // split piece it carries on to is)
        let ways = |line: &[(usize,bool)]| -> Vec<(usize,bool)> { line.iter().flat_map(|&(l,back)| {
            if l == whole[0] { vec![(tag[&split[0]],back != e.along[0]),(tag[&split[3]],back != e.along[3])] }
            else if l == whole[1] { vec![(tag[&split[1]],back != e.along[1]),(tag[&split[2]],back != e.along[2])] }
            else { vec![(tag[&l],!back)] } }).collect() };
        let mut turned: Vec<Option<bool>> = vec![None;lines.len()];
        for start in 0..lines.len() {
            if turned[start].is_some() { continue }
            turned[start] = Some(false);
            let mut todo = vec![start];
            while let Some(i) = todo.pop() {
                let here = turned[i].unwrap();
                for (t,way) in ways(&lines[i].1) {
                    for j in 0..lines.len() {
                        if lines[j].0 == lines[i].0 { continue }
                        for (u,other) in ways(&lines[j].1) {
                            if u != t { continue }
                            let turn = (way != here) != other;
                            match turned[j] {
                                None => { turned[j] = Some(turn); todo.push(j) }
                                Some(x) if x != turn => return Err(Unbuilt::failed(format!("the contact's paths either side of a curve touching chain {} walked two ways",e.chain))),
                                _ => {}
                            }
                        }
                    }
                }
            }
        }
        let mut over: Vec<([i64;2],Vec<Strip>)> = parts.iter().map(|&p| (p,Vec::new())).collect();
        for ((side,line),turn) in lines.into_iter().zip(turned) {
            let line: Vec<(usize,bool)> = if turn == Some(true) { line.into_iter().rev().map(|(l,b)| (l,!b)).collect() } else { line };
            for (life,back) in line {
                match cuts.get(&life) {
                    Some(c) => {
                        let strips = c.iter().map(|&(part,tag)| Strip {life,back,part,tag});
                        if back { over[side].1.extend(strips.rev()) } else { over[side].1.extend(strips) }
                    }
                    None => over[side].1.push(Strip {life,back,part:[0.,1.],tag:tag[&life]}),
                }
            }
        }
        let none = lives.instant(handed+if e.ends_split { 1+HANDED } else { -1-HANDED });
        let (touch,places) = read.touch(path,(e.chain,e.group),[r1,r2],[none,at],tol)?;
        // (the roots run along the chain as they part, and the cuts do not: the touch is the two
        // parts' own only where it stands within both all along it)
        for (s,x) in places {
            let (m,w) = (((s-lives.s0)/lives.t*n as f64).round() as i64,Twist::body(path.at(s)?));
            let (Followed::Curve {ends:[ca,cb],..},Followed::Stretch {s:[ta,tb],..}) = (lives.followed(read,whole[0],m,&w)?,lives.followed(read,whole[1],m,&w)?) else { return Err(lost_at(s)) };
            let stands = [fraction(read.chain_at(e.chain,x),ca,cb),(read.arc(e.chain,x)-ta)/(tb-ta)];
            for (f,cut) in stands.into_iter().zip([on_curve,on_chain]) {
                if !(f >= cut[0].min(cut[1])-1e-9 && f <= cut[0].max(cut[1])+1e-9) {
                    return Err(Unbuilt::failed(format!("a contact curve touching chain {}: the walls' touch past the parts of them cut for it, at roll {s}",e.chain)))
                }
            }
        }
        if crate::debug() { eprintln!("smooth: the walls about event {} over stations [{a}, {}, {b}]: {over:?}",x,handed) }
        out.push(Plan {over,touches:vec![(gaps,touch)]});
    }
    Ok(out)
}

/// The lives `set`, near the reach at the stations of each, grown by the pieces next to any of them
/// there that are near it themselves, one of each orbit and none `taken`.
fn grown(lives: &mut Lives,orbit: &[usize],near: &dyn Fn(&Lives,usize) -> Vec<(i64,bool)>,set: &mut std::collections::BTreeMap<usize,Vec<(i64,bool)>>,
    taken: &mut std::collections::BTreeSet<usize>) {
    let mut todo: std::collections::VecDeque<usize> = set.keys().copied().collect();
    while let Some(l) = todo.pop_front() {
        for (m,_) in set[&l].clone() {
            for (q,lag) in lives.beside(l,m) {
                if taken.contains(&orbit[q]) { continue }
                let next = lives.life(q,lag);
                let stood = near(lives,next);
                if stood.is_empty() { continue }
                taken.insert(orbit[q]);
                set.insert(next,stood);
                todo.push_back(next);
            }
        }
    }
}

/// **The runs of the pieces within the reach on no run yet** (`taken`): a contact closed on itself — a
/// curve and the stretch between its two ends — is carried round no path, and stands in no window
/// of one (`chosen`). Each from such a piece and those next to it (`grown`), over the instants any
/// of them stands near the reach.
pub(super) fn apart_from(read: &Smooth,lives: &mut Lives,path: &Trajectory,orbit: &[usize],near: &dyn Fn(&Lives,usize) -> Vec<(i64,bool)>,reaches: &[Vec<(i64,bool)>],
    taken: &mut std::collections::BTreeSet<usize>) -> Result<Vec<Plan>,Unbuilt> {
    let mut out = Vec::new();
    for p in 0..reaches.len() {
        if taken.contains(&orbit[p]) || !reaches[p].iter().any(|x| x.1) || (lives.next[p].is_none() && lives.before[p].is_none()) { continue }
        taken.insert(orbit[p]);
        let mut set: std::collections::BTreeMap<usize,Vec<(i64,bool)>> = [(p,reaches[p].clone())].into();
        grown(lives,orbit,near,&mut set,taken);
        for (&l,stood) in &set {
            if let Some(&(m,_)) = stood.iter().find(|&&(m,on)| on && [m-1,m+1].iter().any(|&y| lives.member(l,y).is_none())) { return Err(lost_at(lives.instant(m))) }
        }
        let stations = || set.values().flatten().map(|x| x.0);
        let over = [stations().min().unwrap()-1,stations().max().unwrap()+1];
        let on: Vec<usize> = set.keys().copied().collect();
        let line: Vec<(usize,bool)> = lined(read,lives,path,&on,over,&set)?.into_iter().flatten().collect();
        if crate::debug() { eprintln!("smooth: pieces on no path over stations {over:?}: {line:?}") }
        out.push(Plan::whole(&line,over));
    }
    Ok(out)
}

/// A piece not followed over its life within the reach, at an instant.
pub(super) fn lost_at(s: f64) -> Unbuilt { Unbuilt::failed(format!("a piece of the contact within the blank's reach is not followed over its life, at {s}")) }

/// The lives `on` one after another along the contact, by the ends they share at the station of
/// `over` the most of them stand at, within the reach first; one alive at none of it by itself.
fn lined(read: &Smooth,lives: &Lives,path: &Trajectory,on: &[usize],over: [i64;2],stood: &std::collections::BTreeMap<usize,Vec<(i64,bool)>>) -> Result<Vec<Vec<(usize,bool)>>,Unbuilt> {
    let rank = |m: i64| (on.iter().filter(|l| stood[l].iter().any(|&(x,w)| x == m && w) && lives.member(**l,m).is_some()).count(),
        on.iter().filter(|&&l| lives.member(l,m).is_some()).count());
    let m = (over[0]..=over[1]).max_by_key(|&m| (rank(m),std::cmp::Reverse(m))).unwrap();
    let w = Twist::body(path.at(lives.instant(m))?);
    let mut ends: Vec<(usize,Option<[V;2]>)> = Vec::new();
    for &l in on {
        ends.push((l,if lives.member(l,m).is_some() { let f = lives.followed(read,l,m,&w)?; Some([read.along(&f,0.,&w)?,read.along(&f,1.,&w)?]) } else { None }));
    }
    let near = JOINED*read.brep.size();
    let next = |i: usize,k: usize| -> Option<(usize,usize)> {
        let p = ends[i].1?[k];
        (0..ends.len()).filter(|&j| j != i).find_map(|j| ends[j].1.and_then(|e| (0..2).find(|&h| distance(e[h],p) <= near).map(|h| (j,h))))
    };
    let mut used = vec![false;ends.len()];
    let mut out = Vec::new();
    // (from an end no other shares, or round a loop from anywhere)
    let starts: Vec<(usize,usize)> = (0..ends.len()).flat_map(|i| [(i,0),(i,1)]).filter(|&(i,k)| next(i,k).is_none()).chain((0..ends.len()).map(|i| (i,0))).collect();
    for (i,k) in starts {
        if used[i] { continue }
        let (mut i,mut k,mut line) = (i,k,Vec::new());
        loop {
            used[i] = true;
            line.push((ends[i].0,k == 1));
            match next(i,1-k) { Some((j,h)) if !used[j] => (i,k) = (j,h),_ => break }
        }
        out.push(line);
    }
    Ok(out)
}
