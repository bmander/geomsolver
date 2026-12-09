//! **The strip road: a tool of smooth strips swept whole under any motion** (K2, where the tool's
//! curved faces are strips between sharp edges — a thread's flanks, its crest and root, a helical
//! tooth's — and no blank is given): the candidates of the closed solid such a tool sweeps over a
//! finite roll, read off its own B-rep and the motion alone, and trimmed by membership.
//!
//! **A strip** (`Strip::read`) is a smooth group of the tool (`smooth::Smooth`: faces on one surface
//! carried on, parted wherever the B-rep parts them) running between two of its sharp chains, its
//! **sides**, each a run the group's surface parameters advance along one way (`along`): the
//! group's other chains are its **ends**, short beside them. Read in the surface's parameters each
//! side is a function of the way along, `c₀(a)` and `c₁(a)`, carried on past its ends straight, and
//! the strip's point at `(a, t)` is `P(a, t) = (1 − t) c₀(a) + t c₁(a)` — `t` across it from one
//! side to the other, nought and one on the sides themselves.
//!
//! **A contact curve on a strip is a graph across it.** At each instant the group touches where
//! its normal is square to the instant's velocity, `g = n · v = 0` (`general`); on a strip that is a
//! curve crossing it from side to side, met once by each line of fixed `t` — so read at `t` it is a
//! root `a(s, t)` of `g(P(a, t))`. The strip is read **endless**, its surface carried on past its
//! ends: there each curve lives the whole roll, never born and never ending where it meets an end
//! of the strip, and its wall
//!
//! `W(s, t) = M(s) S(P(a(s, t), t))`
//!
//! is one sheet over the roll and across the strip, with no event in it: its rails `t = 0` and
//! `t = 1` lie on its sides' fans, tangent to them. Where the strip ends, the wall runs on over the
//! surface carried on, as the general road's chords run on over their face's reach, and membership
//! trims what of it bounds nothing; its rail on an end's chain is that chain's root of `g`, tangent
//! to the end chain's fan there too. The curves are found at every station of the roll by the
//! changes of sign of `g` along a few lines across the strip, followed from station to station
//! (`track`), each a wall over the stations it comes near the strip's own faces at; a curve that is
//! no graph across the strip, or two that meet, are refused by name.
//!
//! **A chain's fan** is the chain carried over the whole roll, `F(s, x) = M(s) C(x)`, `x` its
//! length along it: smooth across its vertices, where the chain is (`Smooth::arc`), with no event
//! either — what of it is a stretch bounding the sweep is the trim's.
//!
//! **The candidates** are those walls and fans and the tool at each end of the roll, each wall and
//! fan fitted through exact points on one grid (`fit::fitted`). What the trim could not find of
//! their meetings is given (`topo::Given`): a wall's two rails, with its sides' fans; its rails on
//! the ends' chains, the roots there followed (`end_rails`); two fans' corner, the path of the
//! vertex they share; each crossing beside those (`general::beside_rails`); and each wall's and
//! fan's whole meeting with each face of the tool posed at either end, touching the faces it is
//! carried from along its rim (`contacts::pose_meeting`). A wall buried all over — the tool at its
//! own neighbouring instants holding every point of it (`Smooth::second_rate`) — is left out.
//!
//! What it does not take, refused by name: a curved group that is no strip (its chains not two
//! sides running along it), a plane face whose own contact crosses it, a curve on a strip that
//! does not cross it as a graph, and two curves that meet within the roll.
use crate::geom::{Curve,Rigid,Surface,Uv};
use crate::nurbs::Net;
use crate::topo::{Brep,FaceId,Given};
use crate::trajectory::{Pose,Trajectory,Twist};
use crate::util::space::{distance,norm,sub};
use super::closed::Unbuilt;
use super::fit::{fitted,Chart};
use super::smooth::{foot,Along,Smooth};
use std::sync::Arc;

type V = [f64;3];

/// How many stations the roll is read at, at the least, for every turn the tool takes on it.
const STATIONS: usize = 96;

/// How many lines across a strip a curve is followed along at each station (`Followed::lines`):
/// `t = k / LINES`.
const LINES: usize = 8;

/// How many places along each unit of a strip's way along its faces a line across it is read at
/// for the changes of sign of `g` (`Strip::roots_on`), at the least.
const LOOKS: usize = 96;

/// How many places along each side a side's parameters are read at (`Side::read`).
const SIDE_LOOKS: usize = 64;

/// The degree a side is read at between its places (`Side`).
const SIDE_DEGREE: usize = 5;

/// How far past the strip's faces along its way a curve is read as coming near them, as a part of
/// their reach along it.
const NEAR: f64 = 0.02;

/// How the road's refusal of a tool it does not read begins: the tool no tool of strips.
pub const NOT_STRIPS: &str = "not a tool of strips";

fn failed(why: impl Into<String>) -> Unbuilt { Unbuilt::failed(why.into()) }

/// **A side of a strip** (`Strip`): the other parameter of the group's surface as a function of the
/// way along, read through its places on the chain and carried on straight past its ends.
#[derive(Clone,Debug)]
struct Side {
    chain: usize,
    /// The way along of its first and last place, and the curve through `(a, c(a), 0)`.
    span: [f64;2],
    curve: crate::nurbs::BSpline,
}

impl Side {
    /// The other parameter at `a`, and its rate.
    fn at(&self,a: f64) -> (f64,f64) {
        let [a0,a1] = self.span;
        let x = a.clamp(a0,a1);
        let (p,d) = self.curve.d1(x);
        let rate = if d[0].abs() > 0. { d[1]/d[0] } else { 0. };
        (p[1]+rate*(a-x),rate)
    }
}

/// **A smooth group read as a strip** (see the module).
#[derive(Clone,Debug)]
pub struct Strip {
    pub group: usize,
    /// Which of the surface's parameters runs along the strip (0 for `u`).
    pub along: usize,
    sides: [Side;2],
    /// The chains its ends lie on.
    pub ends: Vec<usize>,
    /// How far along its faces reach.
    pub reach: [f64;2],
}

impl Strip {
    /// The chains its sides lie on, at `t = 0` and `t = 1`.
    pub fn sides(&self) -> [usize;2] { [self.sides[0].chain,self.sides[1].chain] }

    /// The surface's parameters at `(a, t)`, and their rate in `a`.
    fn uv(&self,a: f64,t: f64) -> (Uv,Uv) {
        let ((c0,r0),(c1,r1)) = (self.sides[0].at(a),self.sides[1].at(a));
        let c = c0+t*(c1-c0);
        let r = r0+t*(r1-r0);
        if self.along == 0 { ([a,c],[1.,r]) } else { ([c,a],[r,1.]) }
    }

    /// The group's surface.
    fn surface<'a>(&self,read: &'a Smooth) -> &'a Surface { &read.brep.faces()[read.groups[self.group].faces[0]].surface }

    /// `g` at `(a, t)` under `w`.
    fn g(&self,s: &Surface,a: f64,t: f64,w: &Twist) -> Option<f64> { s.normal_velocity(self.uv(a,t).0,w) }

    /// **The strip read off the group** (see the module): its chains' places carried to the group's
    /// surface (each foot sought from the last); its two longest the sides, each a run the
    /// parameters advance along one way — the one either advances farther — and the rest its ends,
    /// none more than a quarter as long. None where the group is no strip.
    pub fn read(read: &Smooth,group: usize) -> Result<Strip,String> {
        let g = &read.groups[group];
        let s = &read.brep.faces()[g.faces[0]].surface;
        let chains: Vec<usize> = (0..read.chains.len()).filter(|&c| read.chains[c].groups.contains(&group)).collect();
        // each chain's places on the group's surface, from the face's seed it starts on
        let placed: Vec<(usize,Vec<Uv>,f64)> = chains.iter().map(|&c| {
            let n = read.chains[c].edges.len();
            let (e,_) = read.chains[c].edges[0];
            let f = read.sides[e].and_then(|fs| fs.into_iter().find(|&f| read.of_face[f].0 == group)).unwrap_or(g.faces[0]);
            let mut uv = g.seeds[read.of_face[f].1];
            // (from the face's middle to the chain's start, along the face)
            let start = read.chain_at(c,0.);
            for k in 1..=16 {
                let q = crate::util::space::lerp(s.point(uv),start,k as f64/16.);
                uv = foot(s,q,uv).0;
            }
            let looks = SIDE_LOOKS*n;
            let mut out = Vec::with_capacity(looks+1);
            let mut worst = 0f64;
            for i in 0..=looks {
                let (next,d) = foot(s,read.chain_at(c,n as f64*i as f64/looks as f64),uv);
                uv = next;
                worst = worst.max(d);
                out.push(uv);
            }
            (c,out,worst)
        }).collect();
        if let Some((c,_,d)) = placed.iter().find(|x| x.2 > 1e-6*read.brep.size().max(1.)) {
            return Err(format!("chain {c} stands {d:e} off its group {group}'s surface"))
        }
        if placed.len() < 2 { return Err(format!("group {group} has {} chains, no two sides",placed.len())) }
        let length = |k: usize| { let l = &read.lengths[placed[k].0]; l[l.len()-1] };
        let ends_of = |k: usize| -> [crate::topo::VertexId;2] { chain_ends(read,placed[k].0) };
        // (the sides: the two chains sharing no vertex, the longest so; every other chain joins them)
        let mut sides: Option<(usize,usize)> = None;
        for x in 0..placed.len() {
            for y in x+1..placed.len() {
                let (ex,ey) = (ends_of(x),ends_of(y));
                if ex.iter().any(|v| ey.contains(v)) { continue }
                if sides.is_none_or(|(p,q)| length(x)+length(y) > length(p)+length(q)) { sides = Some((x,y)) }
            }
        }
        let Some((i0,i1)) = sides else { return Err(format!("group {group} has no two chains apart for its sides")) };
        let order: Vec<usize> = [i0,i1].into_iter().chain((0..placed.len()).filter(|&k| k != i0 && k != i1)).collect();
        if let Some(&k) = order[2..].iter().find(|&&k| { let e = ends_of(k); !(e.iter().any(|v| ends_of(i0).contains(v)) && e.iter().any(|v| ends_of(i1).contains(v))) }) {
            return Err(format!("group {group}'s chain {} runs from side to side of it nowhere",placed[k].0))
        }
        // the way along: the parameter the sides advance farther along, each one way all along it
        let advance = |uv: &[Uv],k: usize| uv[uv.len()-1][k]-uv[0][k];
        let along = if advance(&placed[i0].1,0).abs()+advance(&placed[i1].1,0).abs() >= advance(&placed[i0].1,1).abs()+advance(&placed[i1].1,1).abs() { 0 } else { 1 };
        let side = |i: usize| -> Result<Side,String> {
            let (c,uv,_) = &placed[i];
            let mut pts: Vec<(f64,f64)> = uv.iter().map(|x| (x[along],x[1-along])).collect();
            if pts[pts.len()-1].0 < pts[0].0 { pts.reverse() }
            if pts.windows(2).any(|w| !(w[1].0 > w[0].0)) { return Err(format!("group {group}'s side on chain {c} turns back along it")) }
            let ts: Vec<f64> = pts.iter().map(|x| x.0).collect();
            let curve = crate::nurbs::interpolate(&pts.iter().map(|&(a,c)| [a,c,0.]).collect::<Vec<V>>(),&ts,SIDE_DEGREE)
                .ok_or_else(|| format!("group {group}'s side on chain {c} not read"))?;
            Ok(Side {chain:*c,span:[ts[0],ts[ts.len()-1]],curve})
        };
        let sides = [side(i0)?,side(i1)?];
        // (the sides apart all along their common way)
        let reach = placed.iter().flat_map(|x| x.1.iter().map(|uv| uv[along])).fold([f64::INFINITY,f64::NEG_INFINITY],|r,a| [r[0].min(a),r[1].max(a)]);
        let ends = order[2..].iter().map(|&k| placed[k].0).collect();
        let strip = Strip {group,along,sides,ends,reach};
        let [a0,a1] = reach;
        let width = |a: f64| strip.sides[1].at(a).0-strip.sides[0].at(a).0;
        if (0..=64).any(|k| { let w = width(a0+(a1-a0)*k as f64/64.); !(w.abs() > 0.) || w*width(a0) <= 0. }) {
            return Err(format!("group {group}'s sides cross"))
        }
        Ok(strip)
    }

    /// **The roots of `g` along the line `t` across the strip** under `w`, within `[a0, a1]`: read at
    /// `looks` places, each change of sign closed on by halving.
    fn roots_on(&self,s: &Surface,t: f64,w: &Twist,[a0,a1]: [f64;2],looks: usize) -> Vec<f64> {
        let g = |a: f64| self.g(s,a,t,w);
        let mut out = Vec::new();
        let mut last: Option<(f64,f64)> = None;
        for i in 0..=looks {
            let a = a0+(a1-a0)*i as f64/looks as f64;
            let Some(v) = g(a) else { last = None; continue };
            if let Some((x,gx)) = last {
                if (gx < 0.) != (v < 0.) { out.push(crate::util::roots::bracketed_root(&g,x,gx,a,v,1e-15*(a1-a0).abs().max(1.))) }
            }
            last = Some((a,v));
        }
        out
    }

    /// **The root of `g` on the line `t` nearest `a0`** under `w`: read out either way from it, the
    /// step doubling from `step` to `most`, the first change of sign closed on by halving. None where
    /// there is none so near.
    fn root_near(&self,s: &Surface,t: f64,w: &Twist,a0: f64,step: f64,most: f64) -> Option<f64> {
        let g = |a: f64| self.g(s,a,t,w);
        let g0 = g(a0)?;
        if g0 == 0. { return Some(a0) }
        let (mut lo,mut hi,mut glo,mut ghi) = (a0,a0,g0,g0);
        let mut d = step;
        let width = 1e-15*(1.+a0.abs()+most);
        while d <= most {
            for side in [-1.,1.] {
                let to = a0+side*d;
                let (from,gf) = if side < 0. { (lo,glo) } else { (hi,ghi) };
                let gt = g(to)?;
                if (gt < 0.) != (gf < 0.) {
                    let (x,gx,y,gy) = if side < 0. { (to,gt,from,gf) } else { (from,gf,to,gt) };
                    return Some(crate::util::roots::bracketed_root(&g,x,gx,y,gy,width))
                }
                if side < 0. { lo = to; glo = gt } else { hi = to; ghi = gt }
            }
            d *= 2.;
        }
        None
    }
}

/// **A contact curve on a strip followed over the roll** (`track`): at each station, its root on
/// each line across the strip, `t = k / LINES`.
#[derive(Clone,Debug)]
struct Followed { strip: usize,lines: Vec<[f64;LINES+1]> }

/// The stations of the roll: `n` stretches.
fn stations([a,b]: [f64;2],n: usize) -> Vec<f64> { (0..=n).map(|j| if j == n { b } else { a+(b-a)*j as f64/n as f64 }).collect() }

/// **A curve's roots on every line across the strip at one instant, from its root on the middle
/// line** (`LINES / 2`), each line's sought from the one before, out to either side: None where one
/// is not found within a step of the strip's least spacing between curves — the curve no graph
/// across it.
fn across(strip: &Strip,s: &Surface,w: &Twist,middle: f64,step: f64,most: f64) -> Option<[f64;LINES+1]> {
    let mut out = [0.;LINES+1];
    out[LINES/2] = middle;
    for k in (0..LINES/2).rev() { out[k] = strip.root_near(s,k as f64/LINES as f64,w,out[k+1],step,most)? }
    for k in LINES/2+1..=LINES { out[k] = strip.root_near(s,k as f64/LINES as f64,w,out[k-1],step,most)? }
    Some(out)
}

/// **The contact curves of each strip, followed over the roll** (see the module): at each station
/// the roots of `g` along the middle line across the strip, within its faces' reach and as far again
/// past either end of it; each followed from the station before (sought from where it was, no
/// farther than half way to its neighbours), any found that none followed there followed back to the
/// roll's start, so that every curve is read at every station.
fn track(read: &Smooth,strips: &[Strip],path: &Trajectory,at: &[f64]) -> Result<Vec<Followed>,Unbuilt> {
    let twists: Vec<Twist> = at.iter().map(|&s| Ok(Twist::body(path.at(s)?))).collect::<Result<_,Unbuilt>>()?;
    let mut out = Vec::new();
    for (k,strip) in strips.iter().enumerate() {
        let s = strip.surface(read);
        let [r0,r1] = strip.reach;
        let span = r1-r0;
        let range = [r0-span,r1+span];
        let looks = LOOKS*(3.*span).ceil().max(1.) as usize;
        let mid = 0.5;
        // (every station's roots on the middle line, read at once)
        let found: Vec<Vec<f64>> = crate::util::par::map(&twists,|w| strip.roots_on(s,mid,w,range,looks));
        let gap = |roots: &[f64]| roots.windows(2).map(|w| w[1]-w[0]).fold(span,f64::min);
        let least = found.iter().map(|r| gap(r)).fold(span,f64::min);
        let step = 1e-3*least;
        // each curve's middle root at each station
        let mut curves: Vec<Vec<f64>> = Vec::new();
        // (followed from station `j` to `j + 1`, in quarters where it moved more than a quarter of
        // the way to its neighbours)
        let follow = |from: f64,j: usize,to: usize,others: &[f64]| -> Option<f64> {
            let near = others.iter().filter(|&&x| x != from).map(|&x| (x-from).abs()).fold(least,f64::min);
            let (sa,sb) = (at[j],at[to]);
            let mut a = from;
            let parts = 4;
            for p in 1..=parts {
                let sx = sa+(sb-sa)*p as f64/parts as f64;
                let w = Twist::body(path.at(sx).ok()?);
                a = strip.root_near(s,mid,&w,a,step,0.5*near)?;
            }
            Some(a)
        };
        let mut known: Vec<Vec<Option<f64>>> = Vec::new();
        for (j,roots) in found.iter().enumerate() {
            // the curves held, carried on
            if j > 0 {
                let before: Vec<f64> = known.iter().filter_map(|c| c[j-1]).collect();
                for c in known.iter_mut() {
                    let from = c[j-1].ok_or_else(|| failed("a contact curve lost"))?;
                    let next = follow(from,j-1,j,&before).ok_or_else(|| failed(format!("a contact curve on group {} lost between {} and {}: two \
                        curves meet, or one is no graph across its strip",strip.group,at[j-1],at[j])))?;
                    c.push(Some(next));
                }
            }
            // any root found that no curve held is a curve followed back to the start
            for &r in roots {
                if known.iter().any(|c| c[j].is_some_and(|x| (x-r).abs() <= 1e-6*least)) { continue }
                let mut back = vec![None;at.len()];
                back[j] = Some(r);
                let mut x = r;
                for i in (0..j).rev() {
                    let others: Vec<f64> = known.iter().filter_map(|c| c[i+1]).collect();
                    x = follow(x,i+1,i,&others).ok_or_else(|| failed(format!("a contact curve on group {} born within the roll, before {}",strip.group,at[i+1])))?;
                    back[i] = Some(x);
                }
                back.truncate(j+1);
                known.push(back);
            }
        }
        for c in known { curves.push(c.into_iter().map(|x| x.unwrap()).collect()) }
        // two curves come to one: refused
        for j in 0..at.len() {
            let mut xs: Vec<f64> = curves.iter().map(|c| c[j]).collect();
            xs.sort_by(f64::total_cmp);
            if xs.windows(2).any(|w| w[1]-w[0] <= 1e-6*least) { return Err(failed(format!("two contact curves on group {} meet at {}",strip.group,at[j]))) }
        }
        // each across the strip at each station
        let lines: Vec<Result<Followed,Unbuilt>> = crate::util::par::indices(curves.len(),|c| {
            let lines = (0..at.len()).map(|j| across(strip,s,&twists[j],curves[c][j],step,0.5*least)
                .ok_or_else(|| failed(format!("a contact curve on group {} no graph across its strip at {}",strip.group,at[j])))).collect::<Result<_,_>>()?;
            Ok(Followed {strip:k,lines})
        });
        for x in lines { out.push(x?) }
    }
    Ok(out)
}

/// **A wall charted over the roll** (`fit::Chart`): a row the instant's twist and pose and the
/// curve's roots on the lines across, sought from the stations either side; a point the curve's at
/// `t` across, posed.
struct WallChart<'a> {
    read: &'a Smooth<'a>,
    strip: &'a Strip,
    path: &'a Trajectory,
    at: &'a [f64],
    curve: &'a Followed,
    /// The stations it spans, first and last.
    span: [usize;2],
    step: f64,
    most: f64,
}

impl WallChart<'_> {
    fn instant(&self,x: f64) -> f64 { let [j0,j1] = self.span; self.at[j0]+x*(self.at[j1]-self.at[j0]) }
}

impl Chart for WallChart<'_> {
    type Row = (Twist,Pose,[f64;LINES+1]);
    fn row(&self,x: f64) -> Result<Self::Row,Unbuilt> {
        let s = self.instant(x);
        let w = Twist::body(self.path.at(s)?);
        let j = self.at.partition_point(|&q| q <= s).clamp(1,self.at.len()-1);
        let f = ((s-self.at[j-1])/(self.at[j]-self.at[j-1])).clamp(0.,1.);
        let surface = self.strip.surface(self.read);
        let seed = self.curve.lines[j-1][LINES/2]*(1.-f)+self.curve.lines[j][LINES/2]*f;
        let middle = self.strip.root_near(surface,0.5,&w,seed,self.step,self.most).ok_or_else(|| failed("a wall's row lost"))?;
        let lines = across(self.strip,surface,&w,middle,self.step,self.most).ok_or_else(|| failed("a wall's row not across its strip"))?;
        Ok((w,self.path.pose(s)?,lines))
    }
    fn point(&self,(w,pose,lines): &Self::Row,_: usize,t: f64) -> Result<V,Unbuilt> {
        let surface = self.strip.surface(self.read);
        let k = ((t*LINES as f64).floor() as usize).min(LINES-1);
        let f = t*LINES as f64-k as f64;
        let seed = lines[k]*(1.-f)+lines[k+1]*f;
        let a = if f == 0. { lines[k] } else if t >= 1. { lines[LINES] } else {
            self.strip.root_near(surface,t,w,seed,self.step,self.most).ok_or_else(|| failed("a wall's point lost"))?
        };
        Ok(pose.point(surface.point(self.strip.uv(a,t).0)))
    }
}

/// **A chain's fan charted over the roll** (`fit::Chart`): a row the instant's pose; a point the
/// chain's at the length `L₀ + w (L₁ − L₀)` along it (`Smooth::at_arc`), posed.
struct FanChart<'a> { read: &'a Smooth<'a>,path: &'a Trajectory,chain: usize,arc: [f64;2],roll: [f64;2] }

impl Chart for FanChart<'_> {
    type Row = Pose;
    fn row(&self,x: f64) -> Result<Pose,Unbuilt> { Ok(self.path.pose(self.roll[0]+x*(self.roll[1]-self.roll[0]))?) }
    fn point(&self,pose: &Pose,_: usize,w: f64) -> Result<V,Unbuilt> {
        let [l0,l1] = self.arc;
        Ok(pose.point(self.read.chain_at(self.chain,self.read.at_arc(self.chain,l0+w*(l1-l0)))))
    }
}

/// **A sheet fitted over `[0, 1]²`, read as a rolled sheet** (`contacts::pose_meeting`): `u` across
/// it, `v` along the roll.
struct Rolled<'a>(&'a Net);

impl super::contacts::Rolled for Rolled<'_> {
    fn at(&self,u: f64,v: f64) -> V { self.0.point(u,v) }
    fn rate(&self,u: f64,v: f64) -> V { self.0.d1(u,v).2 }
    fn still(&self,_: f64,_: f64) -> bool { false }
}

/// What a candidate sheet carries: a wall of a strip's curve, or a chain's fan.
#[derive(Clone,Copy,Debug,PartialEq)]
enum Carries { Wall { strip: usize },Fan { chain: usize } }

/// A candidate sheet: its net, what it carries, the roll it spans, and its sheet.
struct Sheet { net: Arc<Net>,carries: Carries,roll: [f64;2],brep: Brep }

impl Sheet {
    fn surface(&self) -> &Surface { &self.brep.faces()[0].surface }
}

/// The vertices a chain starts and ends at.
fn chain_ends(read: &Smooth,c: usize) -> [crate::topo::VertexId;2] {
    let ch = &read.chains[c].edges;
    let (e0,r0) = ch[0];
    let (e1,r1) = ch[ch.len()-1];
    [read.brep.edges()[e0].v[if r0 { 1 } else { 0 }],read.brep.edges()[e1].v[if r1 { 0 } else { 1 }]]
}

/// A sheet of one net, named.
fn sheet_of(net: Net,name: String) -> Result<(Arc<Net>,Brep),Unbuilt> {
    let brep = crate::build::banded(vec![vec![vec![(net,name,0)]]]).map_err(|e| Unbuilt::Failed(e.saying(|e| format!("a strip's sheet: {e}"))))?;
    let net = match &brep.faces()[0].surface { Surface::BSpline(_,n) => n.clone(),_ => unreachable!("a sheet of one net") };
    Ok((net,brep))
}

/// **Whether the strip road reads the tool** (`candidates`' first steps): every curved group a
/// strip, and every plane group's contact clear of it at the roll's stations. The tool read as
/// smooth pieces and its strips; refused by name where not.
fn strips(read: &Smooth) -> Result<Vec<Strip>,Unbuilt> {
    let mut out = Vec::new();
    for g in 0..read.groups.len() {
        if matches!(read.brep.faces()[read.groups[g].faces[0]].surface,Surface::Plane(_)) { continue }
        out.push(Strip::read(read,g).map_err(|why| failed(format!("{NOT_STRIPS}: {why}")))?);
    }
    if out.is_empty() { return Err(failed(format!("{NOT_STRIPS}: no curved face"))) }
    Ok(out)
}

/// **The candidates of the strip road** (see the module) and the meetings given between them: the
/// walls, the fans and the tool at either end of the roll.
pub fn candidates(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<(Vec<Brep>,Vec<Given>),Unbuilt> {
    let [a,b] = [roll[0].min(roll[1]),roll[0].max(roll[1])];
    let clock = crate::util::clock::Instant::now();
    let read = Smooth::read(tool,tol)?;
    let strips = strips(&read)?;
    // the stations: as many a turn of the tool as `STATIONS`
    let turned = {
        let n = 256;
        (0..n).map(|k| { let s = a+(b-a)*(k as f64+0.5)/n as f64; path.at(s).map(|x| norm(Twist::body(x).omega)*(b-a)/n as f64) })
            .collect::<Result<Vec<f64>,_>>()?.iter().sum::<f64>()
    };
    let n = STATIONS*((turned/std::f64::consts::TAU).ceil() as usize).max(1);
    let at = stations([a,b],n);
    let twists: Vec<Twist> = at.iter().map(|&s| Ok(Twist::body(path.at(s)?))).collect::<Result<_,Unbuilt>>()?;
    // (a plane's contact crossing it at a station: not this road's)
    for (g,group) in read.groups.iter().enumerate() {
        if !matches!(read.brep.faces()[group.faces[0]].surface,Surface::Plane(_)) { continue }
        for (j,w) in twists.iter().enumerate().step_by(4) {
            for &f in &group.faces {
                if let super::contacts::Contact::Pieces(found) = super::contacts::face_contact(tool,&read.located,f,w,tol,8) {
                    if !found.is_empty() { return Err(failed(format!("a plane face of the tool in contact across it, group {g} at {}",at[j]))) }
                }
            }
        }
    }
    let curves = track(&read,&strips,path,&at)?;
    if crate::timing() { eprintln!("strips: {} strips, {} curves over {} stations in {:?}",strips.len(),curves.len(),at.len(),clock.elapsed()) }
    // each curve's stations near its strip's faces, a station either side
    let mut walls: Vec<(usize,[usize;2])> = Vec::new();
    for (c,curve) in curves.iter().enumerate() {
        let strip = &strips[curve.strip];
        let [r0,r1] = strip.reach;
        let m = NEAR*(r1-r0);
        let near: Vec<usize> = (0..at.len()).filter(|&j| {
            let (lo,hi) = curve.lines[j].iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),&x| (l.min(x),h.max(x)));
            hi >= r0-m && lo <= r1+m
        }).collect();
        let (Some(&j0),Some(&j1)) = (near.first(),near.last()) else { continue };
        let span = [j0.saturating_sub(1),(j1+1).min(at.len()-1)];
        // (a wall buried all over, at every station and line within the faces' reach: left out)
        let surface = strip.surface(&read);
        let mut real = false;
        for j in span[0]..=span[1] {
            let dw = super::general::rate(path,at[j])?;
            for (k,&x) in curve.lines[j].iter().enumerate() {
                if x < r0 || x > r1 { continue }
                let uv = strip.uv(x,k as f64/LINES as f64).0;
                if read.second_rate(strip.group,uv,&twists[j],&dw).is_some_and(|f| f >= 0.) { real = true; break }
            }
            if real { break }
        }
        let _ = surface;
        if !real {
            if crate::debug() { eprintln!("strips: curve {c} on group {} buried all over: left out",strip.group) }
            continue
        }
        if crate::debug() { eprintln!("strips: curve {c} on group {} a wall over stations {}..{} of {}",strip.group,span[0],span[1],at.len()-1) }
        walls.push((c,span));
    }
    // the gaps between curves, for how far a root is sought
    let least = |k: usize| -> f64 {
        let mut least = strips[k].reach[1]-strips[k].reach[0];
        for j in 0..at.len() {
            let mut xs: Vec<f64> = curves.iter().filter(|c| c.strip == k).map(|c| c.lines[j][LINES/2]).collect();
            xs.sort_by(f64::total_cmp);
            least = xs.windows(2).map(|w| w[1]-w[0]).fold(least,f64::min);
        }
        least
    };
    let leasts: Vec<f64> = (0..strips.len()).map(least).collect();
    let fit_tol = 0.25*tol;
    // the walls fitted
    let mut sheets: Vec<Sheet> = Vec::new();
    for &(c,span) in &walls {
        let curve = &curves[c];
        let strip = &strips[curve.strip];
        let chart = WallChart {read:&read,strip,path,at:&at,curve,span,step:1e-3*leasts[curve.strip],most:0.5*leasts[curve.strip]};
        let name = format!("contact curve {c} on group {}",strip.group);
        let net = fitted(&[name.clone()],&chart,fit_tol)?.remove(0);
        let (net,brep) = sheet_of(net,name)?;
        sheets.push(Sheet {net,carries:Carries::Wall {strip:curve.strip},roll:[at[span[0]],at[span[1]]],brep});
    }
    if crate::timing() { eprintln!("strips: {} walls fitted by {:?}",sheets.len(),clock.elapsed()) }
    // the fans: each chain bounding the sweep at some station, whole
    let fans: Vec<usize> = (0..read.chains.len()).filter(|&c| twists.iter().any(|w| {
        let roots = read.roots(c,w,16);
        !read.stretches(c,w,&roots).is_empty()
    })).collect();
    for &c in &fans {
        let n = read.chains[c].edges.len();
        let length = read.lengths[c][n];
        let chart = FanChart {read:&read,path,chain:c,arc:[0.,length],roll:[a,b]};
        let name = format!("fan of chain {c}");
        let net = fitted(&[name.clone()],&chart,fit_tol)?.remove(0);
        let (net,brep) = sheet_of(net,name)?;
        sheets.push(Sheet {net,carries:Carries::Fan {chain:c},roll:[a,b],brep});
    }
    if crate::timing() { eprintln!("strips: {} fans fitted by {:?}",fans.len(),clock.elapsed()) }
    let given = given(tool,&read,&strips,&curves,path,[a,b],&sheets,&walls,tol)?;
    if crate::timing() { eprintln!("strips: {} meetings given by {:?}",given.len(),clock.elapsed()) }
    let mut out: Vec<Brep> = [a,b].iter().map(|&s| Ok(tool.moved(&rigid(&path.pose(s)?)))).collect::<Result<_,Unbuilt>>()?;
    out.extend(sheets.into_iter().map(|s| s.brep));
    Ok((out,given))
}

fn rigid(p: &Pose) -> Rigid { Rigid {r:p.r,t:p.p} }

/// **The meetings given between the candidates** (see the module).
#[allow(clippy::too_many_arguments)]
fn given(tool: &Brep,read: &Smooth,strips: &[Strip],curves: &[Followed],path: &Trajectory,[a,b]: [f64;2],sheets: &[Sheet],
    walls: &[(usize,[usize;2])],tol: f64) -> Result<Vec<Given>,Unbuilt> {
    let fan_of = |c: usize| sheets.iter().position(|s| s.carries == Carries::Fan {chain:c});
    // the pairs met along rails, each met on its own (`beside`), all at once
    enum Along { Rail(usize,usize,Curve),End(usize,usize,usize),Corner(usize,usize,Vec<Curve>) }
    let mut jobs: Vec<Along> = Vec::new();
    // **a wall's rails on its sides' fans**: its first and last rows across
    for (k,sheet) in sheets.iter().enumerate() {
        let Carries::Wall {strip} = sheet.carries else { continue };
        for (side,&chain) in strips[strip].sides().iter().enumerate() {
            let Some(f) = fan_of(chain) else { continue };
            jobs.push(Along::Rail(k,f,Curve::BSpline(Arc::new(sheet.net.row(if side == 0 { 0 } else { sheet.net.poles.len()-1 })))));
        }
    }
    // **a wall's rails on its strip's ends' fans**: the roots there of its group's `g` followed (the
    // walls come first among the sheets, in their order)
    for (i,&(c,_)) in walls.iter().enumerate() {
        for &chain in &strips[curves[c].strip].ends {
            if let Some(f) = fan_of(chain) { jobs.push(Along::End(i,f,chain)) }
        }
    }
    // **two fans' corner**: the path of the vertex they share, either fan's own row at that end
    for (x,sx) in sheets.iter().enumerate() {
        let Carries::Fan {chain:cx} = sx.carries else { continue };
        for (y,sy) in sheets.iter().enumerate().skip(x+1) {
            let Carries::Fan {chain:cy} = sy.carries else { continue };
            let (ex,ey) = (chain_ends(read,cx),chain_ends(read,cy));
            let rails: Vec<Curve> = ex.iter().enumerate().filter(|(_,v)| ey.contains(v))
                .map(|(ix,_)| Curve::BSpline(Arc::new(sx.net.row(if ix == 0 { 0 } else { sx.net.poles.len()-1 })))).collect();
            if !rails.is_empty() { jobs.push(Along::Corner(x,y,rails)) }
        }
    }
    let met: Vec<Result<Option<Given>,Unbuilt>> = crate::util::par::indices(jobs.len(),|j| Ok(match &jobs[j] {
        Along::Rail(k,f,rail) => Some(beside(&sheets[*k].brep,&sheets[*f].brep,vec![rail.clone()],&[],tol)),
        Along::End(i,f,chain) => {
            let rails = end_rails(read,&strips[curves[walls[*i].0].strip],path,&sheets[*i],*chain,tol)?;
            (!rails.is_empty()).then(|| beside(&sheets[*i].brep,&sheets[*f].brep,rails,&[],tol))
        }
        Along::Corner(x,y,rails) => Some(beside(&sheets[*x].brep,&sheets[*y].brep,rails.clone(),&[],tol)),
    }));
    let mut out: Vec<Given> = Vec::new();
    for m in met { out.extend(m?) }
    // **each sheet's whole meeting with each face of the tool at either end**
    let ends = [rigid(&path.pose(a)?),rigid(&path.pose(b)?)];
    let poses: Vec<Brep> = ends.iter().map(|m| tool.moved(m)).collect();
    let located = crate::query::Located::new(tool,tol);
    let boxes: Vec<Vec<([f64;3],[f64;3])>> = poses.iter().map(|p| (0..p.faces().len()).map(|fi| crate::query::face_box(p,fi)).collect()).collect();
    let jobs: Vec<(usize,usize,usize)> = (0..sheets.len()).flat_map(|k| (0..2).flat_map(move |e| (0..tool.faces().len()).map(move |fi| (k,e,fi)))).collect();
    let met: Vec<Option<Given>> = crate::util::par::indices(jobs.len(),|j| {
        let (k,e,fi) = jobs[j];
        let sheet = &sheets[k];
        let at_end = if e == 0 { sheet.roll[0] == a } else { sheet.roll[1] == b };
        // (the faces a sheet is carried from: a wall's group's, touching it; a fan's chain's two,
        // crossing each)
        let (on,order) = match sheet.carries {
            Carries::Wall {strip} => (read.groups[strips[strip].group].faces.clone(),2),
            Carries::Fan {chain} => (read.chains[chain].edges.iter().filter_map(|&(e,_)| read.sides[e]).flatten().collect::<Vec<usize>>(),1),
        };
        let touch = (at_end && on.contains(&fi)).then_some((e as f64,order));
        let f = &poses[e].faces()[fi];
        let v = e as f64;
        let mut curves: Vec<Curve> = touch.map(|_| Curve::BSpline(Arc::new(sheet.net.column(if e == 0 { 0 } else { sheet.net.poles[0].len()-1 })))).into_iter().collect();
        if touch.is_some() || crate::boolean::overlap(&sheet.brep.bounds(),&boxes[e][fi],tol) {
            let back = ends[e].inverse();
            let place = |p: V| located.face_place(fi,back.point(p));
            let corners: Vec<Uv> = if touch.is_some() && matches!(sheet.carries,Carries::Wall {..}) { vec![[0.,v],[1.,v]] } else { Vec::new() };
            curves.extend(super::contacts::pose_meeting(&Rolled(&sheet.net),&f.surface,boxes[e][fi],touch,None,&corners,&place,tol));
        }
        if curves.is_empty() { return None }
        if crate::debug() { eprintln!("strips: sheet {k} ({:?}) meets the tool's face {fi} at end {e}{}: {} curves",sheet.carries,if touch.is_some() { ", touching" } else { "" },curves.len()) }
        Some(Given {surfaces:[sheet.surface().clone(),f.surface.clone()],curves,touches:Vec::new()})
    });
    out.extend(met.into_iter().flatten());
    Ok(out)
}

/// **Two sheets' meeting along `rails`** and their crossings beside them (`general::beside_rails`,
/// each ended on the rails where the two touch and at the corners they share).
fn beside(x: &Brep,y: &Brep,rails: Vec<Curve>,corners: &[V],tol: f64) -> Given {
    let (sx,sy) = (&x.faces()[0].surface,&y.faces()[0].surface);
    let mut curves = rails.clone();
    curves.extend(super::general::beside_rails(x,sx,y,sy,&rails,super::general::SHALLOWEST,tol).into_iter()
        .map(|c| super::general::ended_on_rails(c,x,sx,y,sy,&rails,tol))
        .map(|c| super::general::ended_at_corners(c,x,sx,y,sy,corners,tol)));
    Given {surfaces:[sx.clone(),sy.clone()],curves,touches:Vec::new()}
}

/// **A wall's rails on an end's chain** (see the module): at each station of the wall's span the
/// roots along `chain` of its group's `g` that lie on the wall's curve — each root's point read on
/// the strip and matched to the curve's root on the line through it — each followed between
/// stations (`Smooth::root_near`), and each run of them laid as a curve through its points posed,
/// from where it comes onto the chain to where it leaves it: an instant where the root stands at an
/// end of the chain, found by halving.
fn end_rails(read: &Smooth,strip: &Strip,path: &Trajectory,sheet: &Sheet,chain: usize,tol: f64) -> Result<Vec<Curve>,Unbuilt> {
    let group = strip.group;
    let n = read.chains[chain].edges.len() as f64;
    let [s0,s1] = sheet.roll;
    // the wall's rows: its curve at an instant, read off the fitted net at the instant's place
    let on_wall = |s: f64,q: V| -> bool {
        let v = (s-s0)/(s1-s0);
        // (the root posed, against the wall's row there: within the fit and the root's rounding)
        let pose = match path.pose(s) { Ok(p) => p,Err(_) => return false };
        let y = pose.point(q);
        let net = &sheet.net;
        let looks = 32;
        let mut u = (0..=looks).map(|i| i as f64/looks as f64).min_by(|&x,&z| distance(net.point(x,v),y).total_cmp(&distance(net.point(z,v),y))).unwrap();
        for _ in 0..20 {
            let (p,du,_) = net.d1(u,v);
            let d2 = crate::util::space::dot(du,du);
            if !(d2 > 0.) { break }
            u = (u-crate::util::space::dot(sub(p,y),du)/d2).clamp(0.,1.);
        }
        distance(net.point(u,v),y) <= 1e3*tol
    };
    const LOOKS: usize = 256;
    let ss: Vec<f64> = (0..=LOOKS).map(|i| s0+(s1-s0)*i as f64/LOOKS as f64).collect();
    // each station's roots of the group's `g` along the chain on the wall
    let roots: Vec<Vec<f64>> = crate::util::par::indices(ss.len(),|i| {
        let w = match path.at(ss[i]) { Ok(x) => Twist::body(x),Err(_) => return Vec::new() };
        read.roots(chain,&w,64).into_iter().filter(|r| r.0 == group).map(|r| r.1.number())
            .filter(|&x| on_wall(ss[i],read.chain_at(chain,x))).collect()
    });
    // runs over consecutive stations, each a root followed
    let mut out = Vec::new();
    let mut i = 0;
    while i < ss.len() {
        if roots[i].is_empty() { i += 1; continue }
        if roots[i].len() > 1 { return Err(failed(format!("a wall's curve meets the end chain {chain} twice at {}",ss[i]))) }
        let start = i;
        while i < ss.len() && roots[i].len() == 1 { i += 1 }
        let end = i-1;
        // (where the root comes onto the chain and leaves it: the instant its end stands at an end
        // of the chain, the root there, halved between the stations either side)
        let at_end = |x: f64| if x < 0.5*n { 0. } else { n };
        let tip = |sa: f64,sb: f64,x: f64| -> f64 {
            let tipx = at_end(x);
            let g = |s: f64| -> Option<f64> { let w = Twist::body(path.at(s).ok()?); read.chain_g(chain,group,tipx,&w) };
            match (g(sa),g(sb)) {
                (Some(ga),Some(gb)) if (ga < 0.) != (gb < 0.) => crate::util::roots::bracketed_root(&g,sa,ga,sb,gb,1e-15*(s1-s0)),
                _ => sa,
            }
        };
        let first = if start > 0 { tip(ss[start-1],ss[start],roots[start][0]) } else { ss[start] };
        let last = if end+1 < ss.len() { tip(ss[end],ss[end+1],roots[end][0]) } else { ss[end] };
        // the run's points: the root at each station, its ends where it stands at the chain's ends
        let mut pts: Vec<(f64,V)> = Vec::new();
        let mut x = roots[start][0];
        let sample = |s: f64,x: &mut f64| -> Result<V,Unbuilt> {
            let w = Twist::body(path.at(s)?);
            if let Some(y) = read.root_near(chain,group,*x,&w) { *x = y }
            Ok(path.pose(s)?.point(read.chain_at(chain,*x)))
        };
        if first < ss[start] { pts.push((first,path.pose(first)?.point(read.chain_at(chain,at_end(x))))) }
        for k in start..=end {
            // (four between each two stations, for the curve's fit)
            let sub_steps = if k < end { 4 } else { 1 };
            for q in 0..sub_steps {
                let s = ss[k]+(ss[(k+1).min(ss.len()-1)]-ss[k])*q as f64/4.;
                if s < first || s > last { continue }
                pts.push((s,sample(s,&mut x)?));
            }
        }
        if last > ss[end] { pts.push((last,path.pose(last)?.point(read.chain_at(chain,at_end(x))))) }
        pts.dedup_by(|p,q| (p.0-q.0).abs() <= 1e-12*(s1-s0));
        if pts.len() >= 2 {
            let ts: Vec<f64> = pts.iter().map(|x| x.0).collect();
            let xs: Vec<V> = pts.iter().map(|x| x.1).collect();
            let c = crate::nurbs::interpolate(&xs,&ts,3.min(xs.len()-1)).ok_or_else(|| failed("a wall's rail on an end chain not laid"))?;
            out.push(Curve::BSpline(Arc::new(c)));
        }
    }
    let _ = sub;
    Ok(out)
}

/// The tool's faces a strip's group holds.
#[allow(dead_code)]
fn faces_of(read: &Smooth,group: usize) -> Vec<FaceId> { read.groups[group].faces.iter().map(|&f| FaceId::new(f)).collect() }

#[allow(dead_code)]
fn along_of(x: f64,n: usize) -> Along { Along::of(x,n) }
