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
//! vertex they share; each wall's and fan's rim on a face of the tool posed at an end it is carried
//! from there; and every other meeting of a sheet's face with another candidate's face as its
//! **cuts** (`cuts::cuts`), traced in the sweep's own coordinates from a witness on the tool and
//! laid through their exact points — the side traced the longer kept of each pair. Every other
//! pair is given apart, as no curve, which the arrangement does not search again. Every wall
//! within reach of the tool's own faces is built: which of its stretches bound is the cuts' and
//! the trim's to say, not a reading of its rate ahead of them.
//!
//! What it does not take, refused by name: a curved group that is no strip (its chains not two
//! sides running along it), a plane face whose own contact crosses it, a curve on a strip that
//! does not cross it as a graph, and two curves that meet within the roll.
use crate::geom::{Curve,Rigid,Surface,Uv};
use crate::family::{Rail,Rim,Run};
use crate::topo::{Brep,EdgeCurve};
use super::arranged::{Face2,Meeting,SNAP};
use crate::trajectory::{Pose,Trajectory,Twist};
use crate::util::space::{distance,norm};
use super::closed::Unbuilt;
use super::smooth::{foot,Smooth};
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

/// How many seeds a wall's numbers hold across the strip at the least (`WallNumbers`), on its
/// Chebyshev–Lobatto lines.
const WALL_SEEDS: usize = 9;

/// The most seeds a wall's numbers hold (`WALL_SEEDS` doubled four times).
const MOST_SEEDS: usize = 129;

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

    /// The strip as a contact run reads it (`family::Across`): its group's surface, its way along
    /// and its two sides, each over its span.
    fn across(&self,read: &Smooth) -> crate::family::Across {
        let side = |k: usize| (self.sides[k].curve.clone(),self.sides[k].span);
        crate::family::Across {surface:self.surface(read).clone(),along:self.along,sides:[side(0),side(1)]}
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
        let ends_of = |k: usize| -> [crate::topo::VertexId;2] { read.chain_ends(placed[k].0) };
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

/// **A wall's numbers at the instant `s`** (`family::Run::Contact`): the pose, the body's twist, the
/// strip's whole width `[0, 1]` across, and the curve's roots on the lines across at `seeds` — each
/// sought from the curve's roots at the stations either side, the middle line's first, as the
/// lines across are (`across`). The roots are seeds alone: the sheet's point is the root Newton's
/// method finds from them, to the rounding.
struct WallNumbers<'a> {
    read: &'a Smooth<'a>,
    strip: &'a Strip,
    path: &'a Trajectory,
    at: &'a [f64],
    curve: &'a Followed,
    across: crate::family::Across,
    step: f64,
    most: f64,
    seeds: Vec<f64>,
}

impl WallNumbers<'_> {
    fn at(&self,s: f64) -> Result<Vec<f64>,Unbuilt> {
        let w = Twist::body(self.path.at(s)?);
        let pose = self.path.pose(s)?;
        let j = self.at.partition_point(|&q| q <= s).clamp(1,self.at.len()-1);
        let f = ((s-self.at[j-1])/(self.at[j]-self.at[j-1])).clamp(0.,1.);
        let surface = self.strip.surface(self.read);
        let seed = self.curve.lines[j-1][LINES/2]*(1.-f)+self.curve.lines[j][LINES/2]*f;
        let middle = self.strip.root_near(surface,0.5,&w,seed,self.step,self.most).ok_or_else(|| failed(format!("a wall's roots lost at {s}")))?;
        let lines = across(self.strip,surface,&w,middle,self.step,self.most).ok_or_else(|| failed(format!("a wall not across its strip at {s}")))?;
        let mut seeds = Vec::with_capacity(self.seeds.len());
        for &t in &self.seeds {
            let k = ((t*LINES as f64).floor() as usize).min(LINES-1);
            let f = t*LINES as f64-k as f64;
            let a = if f <= 0. { lines[k] } else if t >= 1. { lines[LINES] } else {
                self.strip.root_near(surface,t,&w,lines[k]*(1.-f)+lines[k+1]*f,self.step,self.most).ok_or_else(|| failed(format!("a wall's root lost at {s}")))?
            };
            seeds.push(a);
        }
        let out = crate::family::contact_numbers(&self.across,crate::family::pose_numbers(pose.r,pose.p),w.omega,w.v0,[0.,1.],&seeds);
        Ok(out)
    }
}

/// **A chain of the tool as one curve** (`chained::Chained`): its edges in its order, each over its
/// span the chain's way, the `k`th over `[k, k + 1]` as the road reads the chain (`Smooth::chain_at`).
fn chain_curve(read: &Smooth,c: usize) -> Result<Curve,Unbuilt> {
    let pieces = read.chains[c].edges.iter().map(|&(e,rev)| {
        let edge = &read.brep.edges()[e];
        let crate::topo::EdgeCurve::Curve(curve) = &edge.curve else { return Err(failed(format!("chain {c}'s edge {e} has no curve"))) };
        Ok((curve.clone(),if rev { [edge.t[1],edge.t[0]] } else { edge.t }))
    }).collect::<Result<Vec<_>,Unbuilt>>()?;
    Ok(crate::chained::Chained::curve(pieces)?)
}

/// What a candidate sheet carries: a wall of a strip's curve, or a chain's fan.
#[derive(Clone,Copy,Debug,PartialEq)]
enum Carries { Wall { strip: usize },Fan { chain: usize } }

/// A candidate sheet: its exact sheet (`family::Sheet`: `u` across it, the roll `s` along it), what
/// it carries, the roll it spans, and its sheet of one face.
struct Sheet { sheet: Arc<crate::family::Sheet>,carries: Carries,roll: [f64;2],brep: Brep }

impl Sheet {
    fn surface(&self) -> &Surface { &self.brep.faces()[0].surface }
    /// Its rail at `u` (nought or one), along the roll.
    fn rail(&self,u: f64) -> Curve { Rail::curve(self.sheet.clone(),u) }
    /// Its rim at the instant `s`, across it.
    fn rim(&self,s: f64) -> Curve { Rim::curve(self.sheet.clone(),s) }
}

/// **A sheet of one face: an exact sheet over `[0, 1] × [a, b]`**, named — bounded by its rims at
/// either end of its roll and its rails at either side, each read off the sheet itself (`Rim`,
/// `Rail`), its parameters lines.
fn sheet_of(sheet: &Arc<crate::family::Sheet>,name: String) -> Brep {
    use crate::topo::{Coedge,EdgeCurve,Face,Pcurve};
    let [a,b] = sheet.span();
    let (p,du,ds) = sheet.d1([0.5,0.5*(a+b)]);
    let normal = crate::util::space::normalised(crate::util::space::cross(du,ds)).unwrap_or([0.,0.,1.]);
    let surface = Surface::Defined(crate::geom::Frame::about(p,normal),crate::geom::DefinedSurface::of_shared(sheet.clone()));
    let mut out = Brep::editor();
    let v: Vec<crate::topo::VertexId> = [(0.,a),(1.,a),(1.,b),(0.,b)].iter().map(|&(u,s)| out.vertex(sheet.rim(u,s).0)).collect();
    // the loop (0, a) → (1, a) → (1, b) → (0, b) → back, counter-clockwise in (u, s)
    let e0 = out.edge(EdgeCurve::Curve(Rim::curve(sheet.clone(),a)),[0.,1.],[v[0],v[1]]);
    let e1 = out.edge(EdgeCurve::Curve(Rail::curve(sheet.clone(),1.)),[a,b],[v[1],v[2]]);
    let e2 = out.edge(EdgeCurve::Curve(Rim::curve(sheet.clone(),b)),[0.,1.],[v[3],v[2]]);
    let e3 = out.edge(EdgeCurve::Curve(Rail::curve(sheet.clone(),0.)),[a,b],[v[0],v[3]]);
    let line = |x: [f64;2],y: [f64;2]| Pcurve::Line {a:x,b:y};
    let lp = vec![
        Coedge {edge:e0,reversed:false,pcurve:line([0.,a],[1.,a])},
        Coedge {edge:e1,reversed:false,pcurve:line([1.,a],[1.,b])},
        Coedge {edge:e2,reversed:true,pcurve:line([0.,b],[1.,b])},
        Coedge {edge:e3,reversed:true,pcurve:line([0.,a],[0.,b])},
    ];
    out.face(Face {surface,reversed:false,loops:vec![lp],name:name.into()});
    out.finish()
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
/// **What the strip road found of a tool and a motion** (`candidates`): the tool read, its strips
/// and their curves followed, the sheets (and which of them are walls, by curve and stations), and
/// the candidates — the tool posed at either end of the roll, then each sheet.
pub(crate) struct Found<'a> { read: Smooth<'a>,strips: Vec<Strip>,curves: Vec<Followed>,sheets: Vec<Sheet>,walls: Vec<(usize,[usize;2])>,
    acrosses: Vec<crate::family::Across>,folds: Vec<Vec<super::fold::Fold>>,proved: Vec<bool>,candidates: Vec<Brep> }

pub(crate) fn candidates<'a>(tool: &'a Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<Found<'a>,Unbuilt> {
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
                    if !found.is_empty() { return Err(failed(format!("{NOT_STRIPS}: a plane face of the tool in contact across it, group {g} at {}",at[j]))) }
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
        // (every curve within the faces' reach a wall, buried or not: which of it bounds, its cuts
        // say — a station's second rate, read at its lines alone, left out a wall that bounds
        // between them)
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
    let exact = crate::family::EXACT*read.brep.size().max(1.);
    // the walls, each an exact sheet over its stations (a piece of the roll for every four)
    let made: Vec<Result<Sheet,Unbuilt>> = crate::util::par::indices(walls.len(),|i| {
        let (c,span) = walls[i];
        let curve = &curves[c];
        let strip = &strips[curve.strip];
        let across = strip.across(&read);
        let roll = [at[span[0]],at[span[1]]];
        let mut numbers = WallNumbers {read:&read,strip,path,at:&at,curve,across:across.clone(),step:1e-3*leasts[curve.strip],most:0.5*leasts[curve.strip],
            seeds:crate::family::seed_points(WALL_SEEDS)};
        // (as many seeds as hold the root within `SEED_HOLD` of the series through them, read at five
        // instants: each count doubled, so the points of the last stand among the next's)
        loop {
            let mut miss = 0f64;
            for k in 0..=4 { miss = miss.max(numbers.at(roll[0]+(roll[1]-roll[0])*k as f64/4.)?[crate::family::CONTACT_MISS]) }
            let count = numbers.seeds.len();
            if miss <= crate::family::SEED_HOLD*across.width() || count >= MOST_SEEDS { break }
            numbers.seeds = crate::family::seed_points(2*count-1);
        }
        if crate::debug() { eprintln!("strips: curve {c}'s wall read by {} seeds",numbers.seeds.len()) }
        let first = (span[1]-span[0]).div_ceil(4).max(1);
        let run = Run::Contact(Arc::new(across));
        // (layered, as every sheet of the road: run over its strip's roll, a wall slides along
        // itself — the tapered thread's over a whole turn passes within 1.6e-2 of itself a part of a
        // turn on, and a foot searched from the grid's nearest point alone settled there, a point of
        // its own cut read 1.6e-2 off it)
        let sheet = Arc::new(crate::family::solved::<Unbuilt>(&[run],&|s| Ok(vec![numbers.at(s)?]),roll,exact,&[],first)?.remove(0).layered());
        let brep = sheet_of(&sheet,format!("contact curve {c} on group {}",strip.group));
        Ok(Sheet {sheet,carries:Carries::Wall {strip:curve.strip},roll,brep})
    });
    let mut sheets: Vec<Sheet> = made.into_iter().collect::<Result<_,_>>()?;
    if crate::timing() { eprintln!("strips: {} walls made by {:?}",sheets.len(),clock.elapsed()) }
    // **each wall's fold** (#1121 §1, `fold`): `F″ = 0` over its `(u, s)`, solved as a curve
    let acrosses: Vec<crate::family::Across> = sheets.iter().map(|sh| match sh.carries {
        Carries::Wall {strip} => strips[strip].across(&read),
        Carries::Fan {..} => unreachable!("the walls are made before the fans"),
    }).collect();
    let folded: Vec<Result<super::fold::Folds,Unbuilt>> = crate::util::par::indices(sheets.len(),|k| {
        let Carries::Wall {strip} = sheets[k].carries else { return Ok(super::fold::Folds {folds:Vec::new(),proved:true}) };
        folding(&read,&strips[strip],&acrosses[k],path,&sheets[k].sheet).folds(tol)
    });
    let folded: Vec<super::fold::Folds> = folded.into_iter().collect::<Result<_,_>>()?;
    let proved: Vec<bool> = folded.iter().map(|f| f.proved).collect();
    let folds: Vec<Vec<super::fold::Fold>> = folded.into_iter().map(|f| f.folds).collect();
    if crate::debug() {
        for k in (0..proved.len()).filter(|&k| !proved[k]) { eprintln!("strips: wall {k}'s folds found but not proved whole") }
        for (k,f) in folds.iter().enumerate() {
            for (i,fold) in f.iter().enumerate() {
                let (p0,p1) = (fold.points[0].us,fold.points[fold.points.len()-1].us);
                eprintln!("strips: wall {k}'s fold {i}, {} points from {p0:?} to {p1:?}{}",fold.points.len(),if fold.closed { ", closed" } else { "" });
            }
        }
    }
    if crate::timing() { eprintln!("strips: {} folds by {:?}",folds.iter().map(Vec::len).sum::<usize>(),clock.elapsed()) }
    // the fans: each chain bounding the sweep at some station, whole, all on the one roll's stations
    let fans: Vec<usize> = (0..read.chains.len()).filter(|&c| twists.iter().any(|w| {
        let roots = read.roots(c,w,16);
        !read.stretches(c,w,&roots).is_empty()
    })).collect();
    if !fans.is_empty() {
        let runs: Vec<Run> = fans.iter().map(|&c| Ok(Run::Carried(chain_curve(&read,c)?))).collect::<Result<_,Unbuilt>>()?;
        let numbers = |s: f64| -> Result<Vec<Vec<f64>>,Unbuilt> {
            let pose = path.pose(s)?;
            let posed = crate::family::pose_numbers(pose.r,pose.p);
            Ok(fans.iter().map(|&c| { let mut n = posed.to_vec(); n.extend([0.,read.chains[c].edges.len() as f64]); n }).collect())
        };
        let made = crate::family::solved(&runs,&numbers,[a,b],exact,&[],(at.len()-1).div_ceil(4).max(1))?;
        for (sheet,&c) in made.into_iter().zip(&fans) {
            let sheet = Arc::new(sheet.layered());
            let brep = sheet_of(&sheet,format!("fan of chain {c}"));
            sheets.push(Sheet {sheet,carries:Carries::Fan {chain:c},roll:[a,b],brep});
        }
    }
    if crate::timing() { eprintln!("strips: {} fans made by {:?}",fans.len(),clock.elapsed()) }
    let mut out: Vec<Brep> = [a,b].iter().map(|&s| Ok(tool.moved(&rigid(&path.pose(s)?)))).collect::<Result<_,Unbuilt>>()?;
    out.extend(sheets.iter().map(|s| s.brep.clone()));
    Ok(Found {read,strips,curves,sheets,walls,acrosses,folds,proved,candidates:out})
}

/// **Each wall of the strip road over `roll` and its folds** (#1121 §1, `fold`): the walls'
/// sheets in order, each with the folds solved on it and whether they are proved all of them
/// (`fold::Folds`) — what `built` lays as the walls' sides.
pub fn folds(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<Vec<Wall>,Unbuilt> {
    let found = candidates(tool,path,[roll[0].min(roll[1]),roll[0].max(roll[1])],tol)?;
    let mut out = Vec::new();
    for ((sh,folds),proved) in found.sheets.iter().zip(found.folds).zip(found.proved) {
        let Carries::Wall {strip} = sh.carries else { continue };
        let outward = outward(&found.read,&found.strips[strip]);
        out.push(Wall {sheet:sh.sheet.clone(),outward,folds:super::fold::Folds {folds,proved}});
    }
    Ok(out)
}

/// **A wall of the strip road** (`folds`): its sheet, whether its strip's surface's own normal
/// points out of the tool (`1`) or in (`−1`), and its folds — what reads it again for its fold
/// (`fold::Folding`, its strip the sheet's `Run::Contact`).
pub struct Wall { pub sheet: Arc<crate::family::Sheet>,pub outward: f64,pub folds: super::fold::Folds }

fn rigid(p: &Pose) -> Rigid { Rigid {r:p.r,t:p.p} }

/// A wall read for its fold (`fold::Folding`): its strip's contact, turned out of the tool.
fn folding<'a>(read: &Smooth,strip: &Strip,across: &'a crate::family::Across,path: &'a Trajectory,sheet: &'a crate::family::Sheet)
    -> super::fold::Folding<'a> {
    super::fold::Folding {across,outward:outward(read,strip),path,sheet}
}

/// Whether a strip's surface's own normal points out of the tool (`1`) or into it (`−1`).
fn outward(read: &Smooth,strip: &Strip) -> f64 { if read.brep.faces()[read.groups[strip.group].faces[0]].reversed { -1. } else { 1. } }

/// The lattice each candidate face's burial is read on for its cuts (`cuts::cuts`), a side's count.
const CUT_LATTICE: usize = 8;
/// The steps of the roll each burial is read at (`member::Swept::deepest`).
pub(crate) const CUT_STEPS: usize = 512;
/// How deep, in tolerances, a point is buried to count so on the lattice.
pub(crate) const CUT_DEPTH: f64 = 1e2;

/// **The candidates' meetings, each one curve with its image on every face it lies on**
/// (`arranged::Meeting`, docs/exact-sheets-plan.md, N6), `candidates` the tool posed at either end
/// and then `sheets`, in order. By construction: the tool's edges posed, on the faces they bound
/// there and — a chain's — on its fan's rim at that end (the fan's own parameters there, `(u, e)`
/// with `u` its rim's foot); each wall's rims, on its own sheet and on the faces of its group
/// posed at an end of the roll it reaches, where it lies on them; each sheet's rails, a wall's on
/// its sides' fans at the instant along them (`(u, s)`, `u` the fan's rim's foot at `s`) where it
/// lies on them, a fan's on every fan sharing its chain's end vertex; a wall's rails on its strip's
/// ends' fans (`end_rails`). Then the cuts (`cuts::cuts`), each pair's from the face of the two that
/// traced more of it: on its own face at its traced parameters, and on its partner at the
/// witness's instant — a fan's or a wall's `(u, s)` with `s` that instant, a posed face's foot.
/// No pair is searched: a meeting not given here is not one.
#[allow(clippy::too_many_arguments)]
fn meetings(read: &Smooth,strips: &[Strip],curves: &[Followed],path: &Trajectory,[a,b]: [f64;2],sheets: &[Sheet],
    walls: &[(usize,[usize;2])],folds: &[Vec<super::fold::Fold>],candidates: &[Brep],ctx: &super::cuts::Tracing,tol: f64)
    -> Result<Vec<Meeting>,Unbuilt> {
    use super::arranged::{Image,Use};
    let clock = crate::util::clock::Instant::now();
    let fan_of = |c: usize| sheets.iter().position(|s| s.carries == Carries::Fan {chain:c});
    let sheet = |k: usize| (k+2,0usize);
    let near = ON*tol;
    let uniform = |[t0,t1]: [f64;2],n: usize| -> Vec<f64> { (0..=n).map(|i| if i == n { t1 } else { t0+(t1-t0)*i as f64/n as f64 }).collect() };
    let mut out: Vec<Meeting> = Vec::new();
    // **the tool's edges posed**, and a chain's on its fan's rim there
    for (e,end) in [a,b].into_iter().enumerate() {
        let posed = &candidates[e];
        for (ei,edge) in posed.edges().iter().enumerate() {
            let EdgeCurve::Curve(c) = &edge.curve else { continue };
            let ts = uniform(edge.t,EDGE_LOOKS);
            let mut uses = Vec::new();
            for (fi,f) in posed.faces().iter().enumerate() {
                for co in f.loops.iter().flatten().filter(|co| co.edge.index() == ei) {
                    uses.push(Use {face:(e,fi),span:edge.t,image:Image::Edge {edge:ei,pcurve:co.pcurve.clone()}});
                }
            }
            if let Some(f) = read.of_edge[ei].and_then(|(chain,_)| fan_of(chain)) {
                let sh = &sheets[f].sheet;
                let mut samples = Vec::with_capacity(ts.len());
                for &t in &ts {
                    let p = c.point(t);
                    let u = sh.rim_inverse(end,p);
                    if distance(sh.rim(u,end).0,p) > near {
                        return Err(failed(format!("strips: edge {ei} posed at {end} stands {:.2e} off its fan's rim",distance(sh.rim(u,end).0,p))))
                    }
                    samples.push((t,[u,end]));
                }
                uses.push(Use {face:sheet(f),span:edge.t,image:Image::Samples(samples)});
            }
            out.push(Meeting {curve:c.clone(),span:edge.t,ts,uses,name:format!("edge {ei} posed at the roll's {}",["start","end"][e]),side:false});
        }
    }
    // (an image on a surface read by its feet, each from the last: none past where the curve
    // leaves it)
    let footed = |c: &Curve,ts: &[f64],surface: &Surface| -> Vec<(f64,Uv)> {
        let mut out: Vec<(f64,Uv)> = Vec::with_capacity(ts.len());
        for &t in ts {
            let p = c.point(t);
            let uv = match out.last() { Some(&(_,uv)) => surface.foot_from(p,uv).unwrap_or_else(|| surface.inverse(p)),None => surface.inverse(p) };
            if distance(surface.point(uv),p) > near { break }
            out.push((t,uv));
        }
        out
    };
    // (the parameters of `ts` within `span`, and its ends)
    let within = |ts: &[f64],[s0,s1]: [f64;2]| -> Vec<f64> {
        let mut v: Vec<f64> = vec![s0];
        v.extend(ts.iter().copied().filter(|&t| t > s0 && t < s1));
        v.push(s1);
        v
    };
    // **each wall's rims**, on its group's faces posed at an end it reaches
    for (k,sh) in sheets.iter().enumerate() {
        let Carries::Wall {strip} = sh.carries else { continue };
        for s in sh.roll {
            let curve = sh.rim(s);
            let ts = uniform([0.,1.],RIM_LOOKS);
            let mut uses = vec![Use {face:sheet(k),span:[0.,1.],image:Image::Line {a:[0.,s],b:[1.,s]}}];
            if let Some(e) = [a,b].iter().position(|&x| x == s) {
                for &fi in &read.groups[strips[strip].group].faces {
                    let surface = &candidates[e].faces()[fi].surface;
                    for span in on_spans(&curve,surface,tol) {
                        let samples = footed(&curve,&within(&ts,span),surface);
                        if samples.len() >= 2 { uses.push(Use {face:(e,fi),span:[samples[0].0,samples[samples.len()-1].0],image:Image::Samples(samples)}) }
                    }
                }
            }
            out.push(Meeting {curve,span:[0.,1.],ts,uses,name:format!("rim at {s} of wall {k}"),side:false});
        }
    }
    // **each sheet's rails**: a wall's on its sides' fans, a fan's on the fans sharing its vertex
    let mut railed: std::collections::BTreeSet<(usize,usize)> = std::collections::BTreeSet::new();
    for (k,sh) in sheets.iter().enumerate() {
        for side in 0..2usize {
            if railed.contains(&(k,side)) { continue }
            let u = side as f64;
            let curve = sh.rail(u);
            let ts = uniform(sh.roll,RAIL_LOOKS);
            let mut uses = vec![Use {face:sheet(k),span:sh.roll,image:Image::Line {a:[u,sh.roll[0]],b:[u,sh.roll[1]]}}];
            match sh.carries {
                Carries::Wall {strip} => {
                    let Some(f) = fan_of(strips[strip].sides()[side]) else { continue };
                    let fan = &sheets[f].sheet;
                    for span in on_spans(&curve,sheets[f].surface(),tol) {
                        // (where the rail leaves the fan through its chain's end, between two of
                        // its looks, the way out closed on by halving: a rail stopped at its last
                        // look on the fan left a hair of it unparted, a cell of the thread's fan
                        // read both ways about the rail's end, #1121)
                        let on_fan = |t: f64| -> Option<f64> {
                            let p = curve.point(t);
                            let x = fan.rim_inverse(t,p);
                            (distance(fan.rim(x,t).0,p) <= near).then_some(x)
                        };
                        let mut samples: Vec<(f64,Uv)> = Vec::new();
                        for t in within(&ts,span) {
                            let Some(x) = on_fan(t) else {
                                let Some(&(mut lo,_)) = samples.last() else { break };
                                let mut hi = t;
                                while hi-lo > 1e-13*(sh.roll[1]-sh.roll[0]).abs() {
                                    let m = 0.5*(lo+hi);
                                    if on_fan(m).is_some() { lo = m } else { hi = m }
                                }
                                if let Some(x) = on_fan(lo).filter(|_| lo > samples[samples.len()-1].0) { samples.push((lo,[x,lo])) }
                                break
                            };
                            samples.push((t,[x,t]));
                        }
                        if samples.len() >= 2 { uses.push(Use {face:sheet(f),span:[samples[0].0,samples[samples.len()-1].0],image:Image::Samples(samples)}) }
                    }
                }
                Carries::Fan {chain} => {
                    let v = read.chain_ends(chain)[side];
                    for (y,sy) in sheets.iter().enumerate().skip(k+1) {
                        let Carries::Fan {chain:cy} = sy.carries else { continue };
                        for (iy,w) in read.chain_ends(cy).into_iter().enumerate() {
                            if w != v || railed.contains(&(y,iy)) { continue }
                            railed.insert((y,iy));
                            let x = iy as f64;
                            uses.push(Use {face:sheet(y),span:sy.roll,image:Image::Line {a:[x,sy.roll[0]],b:[x,sy.roll[1]]}});
                        }
                    }
                }
            }
            out.push(Meeting {curve,span:sh.roll,ts,uses,name:format!("rail at {u} of sheet {k}"),side:false});
        }
    }
    // **a wall's rails on its strip's ends' fans**: the roots there of its group's `g` followed (the
    // walls come first among the sheets, in their order)
    let ends: Vec<(usize,usize,usize)> = walls.iter().enumerate().flat_map(|(i,&(c,_))| {
        strips[curves[c].strip].ends.iter().filter_map(move |&chain| fan_of(chain).map(|f| (i,f,chain)))
    }).collect();
    let rails = crate::util::par::indices(ends.len(),|j| {
        let (i,_,chain) = ends[j];
        end_rails(read,&strips[curves[walls[i].0].strip],path,&sheets[i],chain,tol)
    });
    for (&(i,f,_),rails) in ends.iter().zip(rails) {
        for curve in rails? {
            let Some(span) = crate::geom::curve_domain(&curve) else { continue };
            let ts = uniform(span,RAIL_LOOKS);
            let mut uses = Vec::new();
            for k in [i,f] {
                let samples = footed(&curve,&ts,sheets[k].surface());
                if samples.len() >= 2 { uses.push(Use {face:sheet(k),span:[samples[0].0,samples[samples.len()-1].0],image:Image::Samples(samples)}) }
            }
            out.push(Meeting {curve,span,ts,uses,name:format!("end rail of wall {i} on fan {f}"),side:false});
        }
    }
    // **each wall's fold** (`fold`): on its wall alone, its image the fold's own `(u, s)` — the wall
    // past it its sheet folded back, buried, and the wall before it cut off short of it by its own
    // sheet past it, so no cell kept is bounded by it
    for (k,f) in folds.iter().enumerate() {
        for (i,fold) in f.iter().enumerate() {
            let Some(curve) = fold.curve.clone() else {
                return Err(failed(format!("strips: wall {k}'s fold {i} not laid as a curve")))
            };
            let ts = fold.run();
            let span = [ts[0],ts[ts.len()-1]];
            let samples: Vec<(f64,Uv)> = ts.iter().zip(&fold.points).map(|(&t,p)| (t,p.us)).collect();
            out.push(Meeting {curve,span,ts,uses:vec![Use {face:sheet(k),span,image:Image::Samples(samples)}],name:format!("fold {i} of wall {k}"),side:true});
        }
    }
    if crate::timing() { eprintln!("strips: {} meetings by construction by {:?}",out.len(),clock.elapsed()) }
    // **the cuts**: each candidate face's, traced where its burial changes, its partner named by what
    // carries it (`ctx.own`)
    let cut = super::cuts::cuts(ctx,CUT_DEPTH*tol,CUT_LATTICE,CUT_STEPS,&|_,_| false);
    if crate::timing() { eprintln!("strips: {} cuts traced by {:?}",cut.len(),clock.elapsed()) }
    laid_in(read,strips,sheets,candidates,[a,b],tol,&cut,true,&mut out);
    if crate::timing() { eprintln!("strips: {} meetings by {:?}",out.len(),clock.elapsed()) }
    Ok(out)
}

/// **Cuts laid as meetings** (`meetings`), pushed to `out` after those given there: each on its
/// own face at its traced parameters and on its partner at the witness's instant — a fan's or a
/// wall's `(u, s)` with `s` that instant, a posed face's foot — and, `by_pair`, each pair's from
/// the face of the two that traced more of it. A cut's points along a meeting given already (one
/// with it in space and in the parameters of its face and its partner's) are dropped, the runs
/// between kept, each with the point either side, which lands on it; and its points on the trivial
/// branch of a sheet's meeting with what it is carried from, posed at an end (`on_rim`).
#[allow(clippy::too_many_arguments)]
fn laid_in(read: &Smooth,strips: &[Strip],sheets: &[Sheet],candidates: &[Brep],[a,b]: [f64;2],tol: f64,cut: &[super::cuts::Cut],
    by_pair: bool,out: &mut Vec<Meeting>) {
    use super::arranged::{Image,Use};
    let fan_of = |c: usize| sheets.iter().position(|s| s.carries == Carries::Fan {chain:c});
    let sheet = |k: usize| (k+2,0usize);
    let near = ON*tol;
    // (a cut's point on a sheet at an instant: its rim's foot there, where it lies on it; an instant
    // past the roll's end by no more than the tolerance is at the end — a cut landed on a rim there
    // holds its instant to the end only so, `-5e-26` on the tapered worm, #1121)
    let on_sheet = |k: usize,s: f64,p: V| on_sheet(&sheets[k],s,p,tol,near);
    // each cut's partner face at each of its points, and its parameters there
    let partnered = |c: &super::cuts::Cut| -> Vec<Option<(Face2,Uv)>> {
        use super::cuts::Partner;
        let mut last: Option<Uv> = None;
        c.pts.iter().zip(&c.instants).enumerate().map(|(i,(&p,&s))| -> Option<(Face2,Uv)> {
            let found = match c.partner {
                // (the face posed is the tool's face moved: the witness's own parameters)
                Partner::Pose {end,face} => {
                    let surface = &candidates[end].faces()[face].surface;
                    let uv = c.faced[i].or_else(|| last.and_then(|l| surface.foot_from(p,l))).unwrap_or_else(|| surface.inverse(p));
                    (distance(surface.point(uv),p) <= near).then_some(((end,face),uv))
                }
                Partner::Fan {chain} => fan_of(chain).and_then(|f| on_sheet(f,s,p).map(|(uv,_)| (sheet(f),uv))),
                Partner::Wall {group} => sheets.iter().enumerate()
                    .filter(|(_,sh)| matches!(sh.carries,Carries::Wall {strip} if strips[strip].group == group))
                    .filter_map(|(k,_)| on_sheet(k,s,p).map(|(uv,d)| (sheet(k),uv,d)))
                    .min_by(|x,y| x.2.total_cmp(&y.2)).map(|(f,uv,_)| (f,uv)),
            };
            last = found.map(|x| x.1);
            found
        }).collect()
    };
    // (each pair's cuts from the face that traced more of it)
    let given = out.len();
    type Pair = (Face2,Face2);
    let mut traced: std::collections::BTreeMap<Pair,[(f64,Vec<(usize,Vec<Option<(Face2,Uv)>>)>);2]> = std::collections::BTreeMap::new();
    let mut unpartnered = 0;
    for (ci,c) in cut.iter().enumerate() {
        if c.curve.is_none() { unpartnered += 1; continue }
        let at = partnered(c);
        let Some(other) = at[at.len()/2].or_else(|| at.iter().flatten().next().copied()).map(|x| x.0) else { unpartnered += 1; continue };
        if other.0 == c.sheet.0 { continue }
        let key = if c.sheet < other { (c.sheet,other) } else { (other,c.sheet) };
        let side = usize::from(c.sheet != key.0);
        let len: f64 = c.pts.windows(2).map(|w| distance(w[0],w[1])).sum();
        if crate::debug() { eprintln!("strips: cut {ci} of {:?} meets {other:?}, {len:.4} long",c.sheet) }
        let entry = &mut traced.entry(key).or_default()[side];
        entry.0 += len;
        entry.1.push((ci,at));
    }
    if crate::timing() && unpartnered > 0 { eprintln!("strips: {unpartnered} cuts with no candidate to meet") }
    // (the longest first, so a trace of one meeting again, shorter, is found along the first)
    let mut chosen: Vec<(usize,Vec<Option<(Face2,Uv)>>)> = traced.into_values().flat_map(|[x,y]| {
        if !by_pair { x.1.into_iter().chain(y.1).collect() } else if x.0 >= y.0 { x.1 } else { y.1 }
    }).collect();
    let length = |c: &super::cuts::Cut| -> f64 { c.pts.windows(2).map(|w| distance(w[0],w[1])).sum() };
    chosen.sort_by(|x,y| length(&cut[y.0]).total_cmp(&length(&cut[x.0])).then(x.0.cmp(&y.0)));
    let mut dropped = 0usize;
    {
        for (ci,at) in chosen {
            let c = &cut[ci];
            let curve = c.curve.clone().expect("a laid cut");
            // (its parameter: the chord length run through its points, as it was laid)
            let mut run = vec![0.];
            for w in c.pts.windows(2) { run.push(run[run.len()-1]+distance(w[0],w[1])) }
            // **a cut along a meeting given already on its face is that meeting**: a wall's rim where
            // the wall touches the face posed at an end along it, or one meeting traced again from
            // another seed — its points within reach of it dropped, the runs between kept, each
            // with the point either side, which lands on it
            // — and a cut's points on the trivial branch of a sheet's meeting with what it is carried
            // from, posed at an end (`cuts::TRIVIAL`): the rim, given by construction
            let rim = |i: usize| -> bool { on_rim(read,strips,sheets,c,i,[a,b]) };
            // (along a meeting where it lies on it in space and is one with it in the parameters of
            // its own face and its partner's, where the meeting has an image: beside a wall's edge of
            // regression a span of the roll is a hair in space; the meeting's parameters there its
            // face's foot of its point, from its image's: an
            // image of samples read between them drifts along the curve — a fan's cut traced twice
            // read 1.5e-5 of the roll apart, 1e-5 apart in space, and was laid twice, #1121 — and
            // the foot from the image's own stays on its branch where the face folds; the foot held
            // to the face's domain, a point a hair past it is read as its image gives it)
            let one = |m: &Meeting,i: usize,t: f64| -> bool {
                let mine = std::iter::once((c.sheet,c.uv[i])).chain(at[i]);
                mine.into_iter().all(|(f,uv)| m.uv_on(f,t,candidates).is_none_or(|x| {
                    let surface = &candidates[f.0].faces()[f.1].surface;
                    let one = |x: Uv| super::arranged::one_in_parameters(surface,x,uv,SNAP*tol);
                    one(x) || surface.foot_from(m.curve.point(t),x).is_some_and(one)
                }))
            };
            let along: Vec<bool> = c.pts.iter().enumerate().map(|(i,&p)| rim(i) || out.iter().any(|m| {
                m.uses.iter().any(|u| u.face == c.sheet) && lies_at(m,p,SNAP*tol).is_some_and(|t| one(m,i,t))
            })).collect();
            if crate::debug() {
                let rims = (0..c.pts.len()).filter(|&i| rim(i)).count();
                let n = along.iter().filter(|&&x| x).count();
                eprintln!("strips: cut {ci} of {:?} by {:?}: {} points from {:?} to {:?}, {n} along ({rims} on the rim), ends {:?}, instants {:?}..{:?}",c.sheet,c.partner,c.pts.len(),c.pts[0],c.pts[c.pts.len()-1],c.ends,c.instants[0],c.instants[c.instants.len()-1]);
            }
            let mut k = 0;
            while k < along.len() {
                if along[k] { k += 1; dropped += 1; continue }
                let mut j = k;
                while j+1 < along.len() && !along[j+1] { j += 1 }
                let (i0,i1) = (k.saturating_sub(1),(j+1).min(along.len()-1));
                k = j+1;
                if i1 <= i0 { continue }
                let span = [run[i0],run[i1]];
                let mut uses = vec![Use {face:c.sheet,span,image:Image::Samples((i0..=i1).map(|x| (run[x],c.uv[x])).collect())}];
                // (its partner's images, one for each run of its points on one face)
                let mut i = i0;
                while i <= i1 {
                    let Some((f,_)) = at[i] else { i += 1; continue };
                    let mut j = i;
                    while j+1 <= i1 && at[j+1].is_some_and(|x| x.0 == f) { j += 1 }
                    if j > i {
                        let samples: Vec<(f64,Uv)> = (i..=j).map(|x| (run[x],at[x].unwrap().1)).collect();
                        uses.push(Use {face:f,span:[run[i],run[j]],image:Image::Samples(samples)});
                    }
                    i = j+1;
                }
                out.push(Meeting {curve:curve.clone(),span,ts:run[i0..=i1].to_vec(),uses,name:format!("cut of {:?} by {:?}",c.sheet,c.partner),side:false});
            }
        }
    }
    if crate::timing() { eprintln!("strips: {} cuts' meetings, {dropped} points along a meeting given already",out.len()-given) }
}

/// **Whether point `i` of cut `c` is on the trivial branch** of its sheet's meeting with what the
/// sheet is carried from, posed at an end of the roll (`cuts::carried`): a face posed at an end
/// against a wall of its own group or the fan of a chain bounding that group, the partner's instant
/// within `cuts::TRIVIAL` of the end; a wall or a fan against a face of its group (or bounded by its
/// chain) posed at an end, its own instant within it. There the two lie on one another all along
/// the rim, which is given by construction.
fn on_rim(read: &Smooth,strips: &[Strip],sheets: &[Sheet],c: &super::cuts::Cut,i: usize,roll: [f64;2]) -> bool {
    use super::cuts::Partner;
    let near = super::cuts::TRIVIAL*(roll[1]-roll[0]).abs();
    let bounds = |chain: usize,group: usize| read.chains.get(chain).is_some_and(|ch| ch.groups.contains(&group));
    let (k,f) = c.sheet;
    if k < 2 {
        let group = read.of_face[f].0;
        let carried = match c.partner { Partner::Wall {group:g} => g == group,Partner::Fan {chain} => bounds(chain,group),_ => false };
        return carried && (c.instants[i]-roll[k]).abs() <= near
    }
    let Partner::Pose {end,face} = c.partner else { return false };
    let group = read.of_face[face].0;
    let carried = match sheets[k-2].carries { Carries::Wall {strip} => strips[strip].group == group,Carries::Fan {chain} => bounds(chain,group) };
    carried && (c.uv[i][1]-roll[end.min(1)]).abs() <= near
}

/// Where `p` lies within `reach` of meeting `m`'s curve, its parameter there: the nearest of its
/// points' polygon, and the curve's foot from there where that is within a span's length.
fn lies_at(m: &Meeting,p: V,reach: f64) -> Option<f64> {
    let (mut best,mut bt,mut span) = (f64::INFINITY,m.span[0],0.);
    let pts: Vec<(f64,V)> = m.ts.iter().map(|&t| (t,m.curve.point(t))).collect();
    for w in pts.windows(2) {
        let (a,b) = (w[0].1,w[1].1);
        let d = crate::util::space::sub(b,a);
        let l = crate::util::space::dot(d,d);
        let f = if l > 0. { (crate::util::space::dot(crate::util::space::sub(p,a),d)/l).clamp(0.,1.) } else { 0. };
        let x = distance(crate::util::space::add(a,crate::util::space::scale(d,f)),p);
        if x < best { best = x; bt = w[0].0+(w[1].0-w[0].0)*f; span = l.sqrt() }
    }
    if best > reach+0.1*span { return None }
    // (Newton on the curve's foot from there)
    let mut t = bt;
    for _ in 0..16 {
        let (x,d,dd) = m.curve.d2(t);
        let r = crate::util::space::sub(x,p);
        let h = crate::util::space::dot(d,d)+crate::util::space::dot(dd,r);
        if !(h > 0.) { break }
        t = (t-crate::util::space::dot(d,r)/h).clamp(m.span[0],m.span[1]);
    }
    (distance(m.curve.point(t),p) <= reach).then_some(t)
}

/// The most times the faces are arranged again with the cuts that part cells read both ways.
const HEALS: usize = 3;
/// How many parts of the roll a sheet's rail is read at to arrange it, and a wall's rim across it.
const RAIL_LOOKS: usize = 128;
const RIM_LOOKS: usize = 64;
/// How many parts of a posed edge it is read at to arrange it.
const EDGE_LOOKS: usize = 32;
/// How near, in tolerances, a meeting's point is to a face's to lie on it.
const ON: f64 = 64.;

/// What each candidate face is: a face posed at an end, or a sheet named by what carries it.
fn partner(found: &Found,k: usize,f: usize) -> Option<super::cuts::Partner> {
    use super::cuts::Partner;
    if k < 2 { return Some(Partner::Pose {end:k,face:f}) }
    Some(match found.sheets[k-2].carries {
        Carries::Wall {strip} => Partner::Wall {group:found.strips[strip].group},
        Carries::Fan {chain} => Partner::Fan {chain},
    })
}

/// **A cut's point on a sheet at an instant** (`laid_in`): its rim's foot there, where it lies within
/// `near` of it — an instant past the sheet's roll by no more than `tol` read at its end — with
/// the distance.
fn on_sheet(sh: &Sheet,s: f64,p: V,tol: f64,near: f64) -> Option<(Uv,f64)> {
    if s < sh.roll[0]-tol || s > sh.roll[1]+tol { return None }
    let s = s.clamp(sh.roll[0],sh.roll[1]);
    let u = sh.sheet.rim_inverse(s,p);
    let d = distance(sh.sheet.rim(u,s).0,p);
    (d <= near).then_some(([u,s],d))
}

/// **What the cuts over `roll` name** (`named`): how many cuts there are, how many name a wall,
/// and each of those that lies on no wall built of the group it names (its candidate face, and its
/// middle point) — none where every wall within reach of the tool's faces is built.
#[derive(Clone,Debug)]
pub struct Named { pub cuts: usize,pub walls: usize,pub unbuilt: Vec<((usize,usize),V)> }

/// **The cuts of the strip road's candidates over `roll` and the walls they name** (#1121): its
/// candidates (`candidates`) and their cuts (`cuts::cuts`), traced as `built` traces them, each cut
/// that names a wall read against the walls built of its group at its own instants — what `built`
/// would lay it on — and none of the trim. Every wall within reach of the tool's own faces is
/// built, so no cut names one that is not.
pub fn named(tool: &Brep,path: &Trajectory,roll: [f64;2],bar: f64,tol: f64) -> Result<Named,Unbuilt> {
    use super::cuts::Partner;
    let [a,b] = [roll[0].min(roll[1]),roll[0].max(roll[1])];
    let found = candidates(tool,path,[a,b],tol)?;
    let solid = super::member::Solid::new(tool,bar,1.)?;
    let swept = super::member::Swept::new(&solid,path,[a,b]);
    let partner = |k: usize,f: usize| partner(&found,k,f);
    let ctx = super::cuts::Tracing::new(&found.read,&swept,[a,b],&found.candidates,tol,&partner);
    let cut = super::cuts::cuts(&ctx,CUT_DEPTH*tol,CUT_LATTICE,CUT_STEPS,&|_,_| false);
    let mut named = Named {cuts:cut.len(),walls:0,unbuilt:Vec::new()};
    for c in &cut {
        let Partner::Wall {group} = c.partner else { continue };
        named.walls += 1;
        let on = c.pts.iter().zip(&c.instants).any(|(&p,&s)| found.sheets.iter()
            .filter(|sh| matches!(sh.carries,Carries::Wall {strip} if found.strips[strip].group == group))
            .any(|sh| on_sheet(sh,s,p,tol,ON*tol).is_some()));
        if !on { named.unbuilt.push((c.sheet,c.pts[c.pts.len()/2])) }
    }
    Ok(named)
}

/// **The strip road's solid** (docs/exact-sheets-plan.md, N6): its candidates (`candidates`) and
/// their meetings (`meetings`), its faces arranged each in its own parameters and sewn by the
/// meetings' identity (`arranged::sewn`), each cell kept where a point of it is not buried and
/// turned the way the tool is from it (`trim::burial_side`); judged as every road's solid is.
pub fn built(tool: &Brep,path: &Trajectory,roll: [f64;2],bar: f64,tol: f64) -> Result<Brep,Unbuilt> {
    let clock = crate::util::clock::Instant::now();
    let [a,b] = [roll[0].min(roll[1]),roll[0].max(roll[1])];
    let found = candidates(tool,path,[a,b],tol)?;
    let solid = super::member::Solid::new(tool,bar,1.)?;
    let swept = super::member::Swept::new(&solid,path,[a,b]);
    let partner = |k: usize,f: usize| partner(&found,k,f);
    let ctx = super::cuts::Tracing::new(&found.read,&swept,[a,b],&found.candidates,tol,&partner);
    let mut meetings = meetings(&found.read,&found.strips,&found.curves,path,[a,b],&found.sheets,&found.walls,&found.folds,&found.candidates,&ctx,tol)?;
    // (a sheet's point is a candidate of the boundary only where it is the tool's at its own
    // instant: past where its run leaves the faces it is carried from — a wall's contact solved onto
    // a surface past its face's edge — it is no point of the sweep's, though it may touch another
    // sheet there; read off before its burial)
    let own_reach = crate::tolerant::ON_CURVE*tol;
    let own = |f2: Face2,uv: Uv,p: V| -> Option<bool> {
        if f2.0 < 2 { return Some(true) }
        let q = path.pose(uv[1]).ok()?.inverse().point(p);
        // (unsigned: a fan's point lies on its chain, where the side is read `On` and no signed
        // distance given — read so, a fan's cells beside a rail read off at a point, #1121)
        Some(solid.near(q,2.*own_reach).is_some_and(|d| d <= own_reach))
    };
    // (a wall's point past its fold — `F″ < 0`, the tool at its neighbouring instants holding it
    // inside — is off by construction, #1121 §1; within the fold's rounding its burial says)
    let folded = |f2: Face2,uv: Uv| -> bool {
        let k = f2.0.wrapping_sub(2);
        let Some(Carries::Wall {strip}) = found.sheets.get(k).map(|sh| sh.carries) else { return false };
        if found.folds[k].is_empty() { return false }
        folding(&found.read,&found.strips[strip],&found.acrosses[k],path,&found.sheets[k].sheet).read(uv)
            .is_some_and(|p| p.value < -super::fold::BEYOND)
    };
    let keep = |f2: Face2,face: &crate::topo::Face,uv: Uv,p: V| -> Option<Option<bool>> {
        if !own(f2,uv,p)? || folded(f2,uv) { return Some(None) }
        let n = face.surface.normal(uv)?;
        let n = if face.reversed { crate::util::space::scale(n,-1.) } else { n };
        super::trim::burial_side(&swept,p,n,tol)
    };
    // **healed**: a cell read both ways is parted by a meeting not given — a burial the cuts' lattice
    // held between its points — and a cut is traced between the two points that disagree, laid, and
    // the faces arranged again; at the last, or where no cut is found, each such cell read off
    let mut heals = 0;
    let out = loop {
        let heal = heals < HEALS;
        match super::arranged::sewn(&found.candidates,&meetings,&keep,tol,heal).map_err(Unbuilt::Failed)? {
            super::arranged::Sewn::Closed(out) => break out,
            super::arranged::Sewn::Parted(parted) => {
                let cut = super::cuts::between(&ctx,&parted,crate::tolerant::ON_CURVE*tol,CUT_STEPS);
                let given = meetings.len();
                laid_in(&found.read,&found.strips,&found.sheets,&found.candidates,[a,b],tol,&cut,false,&mut meetings);
                if crate::timing() { eprintln!("strips: heal {heals}: {} cells parted, {} cuts traced, {} meetings laid by {:?}",parted.len(),cut.len(),meetings.len()-given,clock.elapsed()) }
                heals = if meetings.len() > given { heals+1 } else { HEALS };
            }
        }
    };
    if crate::timing() { eprintln!("strips: sewn by {:?}",clock.elapsed()) }
    out.check(tol).map_err(Unbuilt::Failed)?;
    let (lo,hi) = out.bounds();
    let grow = 0.1*distance(lo,hi);
    let foot = [0.5*(lo[0]+hi[0]),0.5*(lo[1]+hi[1]),lo[2]-grow];
    let half = 0.5*(hi[0]-lo[0]).max(hi[1]-lo[1])+grow;
    let domain = crate::build::prism(&crate::build::square(foot,[0.,0.,1.],half),0.,hi[2]-lo[2]+2.*grow)?;
    super::closed::judge(&out,&swept,&domain,None,&[],tol)?;
    if crate::timing() { eprintln!("strips: judged by {:?}",clock.elapsed()) }
    Ok(out)
}

/// **A wall's rails on an end's chain** (see the module): where the wall's curve crosses the chain,
/// the roots along it of its group's `g` that lie on the wall (`on_wall`: the root posed, within the
/// fit of the wall's row at that instant), read at stations over the wall's roll and linked from
/// one station to the next in their order along the chain. Where their count changes between two
/// stations the span is halved until it is a hair (`events`): a root lost or found at an end of the
/// chain has its run end there, at the chain's end — the curve leaving through the end's corner — and
/// two lost or found together, side by side, are a **fold**, the curve touching the chain, where the
/// two runs are one: the rail turns back along the fan there, smooth, and is laid through it. Each
/// rail is a curve through its points posed, by their chord length, each span checked at its middle
/// against the meeting's point there (`on_meeting`: projected onto `g = 0` over the instant and the
/// way along the chain, scaled to their speeds) and the point added where it misses.
fn end_rails(read: &Smooth,strip: &Strip,path: &Trajectory,sheet: &Sheet,chain: usize,tol: f64) -> Result<Vec<Curve>,Unbuilt> {
    let group = strip.group;
    let n = read.chains[chain].edges.len() as f64;
    let [s0,s1] = sheet.roll;
    let span = s1-s0;
    let posed = |s: f64,x: f64| -> Option<V> { Some(path.pose(s).ok()?.point(read.chain_at(chain,x))) };
    // the wall's row at an instant, read off the fitted net, and a point's distance from it
    let on_wall = |s: f64,x: f64| -> bool {
        let Some(y) = posed(s,x) else { return false };
        let u = sheet.sheet.rim_inverse(s,y);
        distance(sheet.sheet.rim(u,s).0,y) <= 1e3*tol
    };
    let roots = |s: f64| -> Vec<f64> {
        let Ok(w) = path.at(s).map(Twist::body) else { return Vec::new() };
        let mut out: Vec<f64> = read.roots(chain,&w,16).into_iter().filter(|r| r.0 == group).map(|r| r.1.number()).filter(|&x| on_wall(s,x)).collect();
        out.sort_by(f64::total_cmp);
        out.dedup_by(|p,q| (*p-*q).abs() <= 1e-12*n);
        out
    };
    // the stations, each one's roots; a span whose roots do not follow on in order halved
    const LOOKS: usize = 256;
    let hair = 1e-12*span;
    // how far a root moves along the chain between two stations, at most, read as following on
    let far = 0.1*n;
    // (each run's points, its ends where it ends at a tip or a fold, and the roots live now)
    #[derive(Clone,Copy,Debug)]
    enum End { Tip,Fold(usize) }
    let mut points: Vec<Vec<(f64,f64)>> = Vec::new();
    let mut ends: Vec<[Option<End>;2]> = Vec::new();
    let mut live: Vec<(f64,usize)> = Vec::new();
    let mut folds = 0usize;
    let first = roots(s0);
    for &x in &first { points.push(vec![(s0,x)]); ends.push([None,None]); live.push((x,points.len()-1)) }
    let mut stack: Vec<(f64,f64,Vec<f64>)> = Vec::new();
    let mut sa = s0;
    for i in 1..=LOOKS {
        let sb = if i == LOOKS { s1 } else { s0+span*i as f64/LOOKS as f64 };
        stack.push((sb,sb,roots(sb)));
        // (the spans from `sa`, each halved until its roots follow on from the last, in order)
        while let Some((sx,_,rx)) = stack.pop() {
            let follows = rx.len() == live.len() && rx.iter().zip(&live).all(|(x,(y,_))| (x-y).abs() <= far);
            if follows {
                for (x,l) in rx.iter().zip(live.iter_mut()) { points[l.1].push((sx,*x)); l.0 = *x }
                sa = sx;
                continue
            }
            if sx-sa > hair {
                let mid = 0.5*(sa+sx);
                stack.push((sx,sx,rx));
                stack.push((mid,mid,roots(mid)));
                continue
            }
            // a hair's span: each root before matched to its nearest after; the rest end or start
            let mut taken = vec![false;rx.len()];
            let mut next: Vec<(f64,usize)> = Vec::new();
            let mut lost: Vec<(f64,usize)> = Vec::new();
            for &(y,k) in &live {
                match (0..rx.len()).filter(|&j| !taken[j]).min_by(|&p,&q| (rx[p]-y).abs().total_cmp(&(rx[q]-y).abs())) {
                    Some(j) if (rx[j]-y).abs() <= 1e-4*n => { taken[j] = true; points[k].push((sx,rx[j])); next.push((rx[j],k)) }
                    _ => lost.push((y,k)),
                }
            }
            let found: Vec<f64> = (0..rx.len()).filter(|&j| !taken[j]).map(|j| rx[j]).collect();
            let at_end = |x: f64| x <= 1e-6*n || x >= n*(1.-1e-6);
            let mid = 0.5*(sa+sx);
            let tip = |x: f64| if x < 0.5*n { 0. } else { n };
            // (a root lost or found away from the chain's ends goes with its neighbour: a fold)
            let pair = |xs: &[f64]| -> Result<Vec<(f64,Option<f64>)>,Unbuilt> {
                let mut out = Vec::new();
                let mut inner: Vec<f64> = Vec::new();
                for &x in xs { if at_end(x) { out.push((x,None)) } else { inner.push(x) } }
                inner.sort_by(f64::total_cmp);
                if inner.len()%2 == 1 { return Err(failed(format!("a wall's rail on the end chain {chain} turns nowhere at {mid}: {xs:?}"))) }
                for p in inner.chunks(2) { out.push((p[0],Some(p[1]))) }
                Ok(out)
            };
            for (x,partner) in pair(&lost.iter().map(|l| l.0).collect::<Vec<f64>>())? {
                let k = lost.iter().find(|l| l.0 == x).unwrap().1;
                match partner {
                    None => { points[k].push((mid,tip(x))); ends[k][1] = Some(End::Tip) }
                    Some(y) => {
                        let j = lost.iter().find(|l| l.0 == y).unwrap().1;
                        let fold = (mid,0.5*(x+y));
                        points[k].push(fold);
                        points[j].push(fold);
                        ends[k][1] = Some(End::Fold(folds));
                        ends[j][1] = Some(End::Fold(folds));
                        folds += 1;
                    }
                }
            }
            for (x,partner) in pair(&found)? {
                let mut start = |x: f64,at: (f64,f64),end: End| {
                    points.push(vec![at,(sx,x)]);
                    ends.push([Some(end),None]);
                    next.push((x,points.len()-1));
                };
                match partner {
                    None => start(x,(mid,tip(x)),End::Tip),
                    Some(y) => {
                        let fold = (mid,0.5*(x+y));
                        start(x,fold,End::Fold(folds));
                        start(y,fold,End::Fold(folds));
                        folds += 1;
                    }
                }
            }
            next.sort_by(|p,q| p.0.total_cmp(&q.0));
            live = next;
            sa = sx;
        }
    }
    // the runs joined through their folds, each rail a list of instants and places along the chain
    let mut used = vec![false;points.len()];
    let mut rails: Vec<Vec<(f64,f64)>> = Vec::new();
    let other = |k: usize,f: usize| (0..points.len()).find(|&j| j != k && ends[j].iter().any(|e| matches!(e,Some(End::Fold(g)) if *g == f)));
    for k0 in 0..points.len() {
        if used[k0] { continue }
        // (walked back to an end that is no fold, then forward through each fold)
        let mut k = k0;
        let mut from_start = true;
        let mut seen = 0;
        loop {
            let e = if from_start { ends[k][0] } else { ends[k][1] };
            let Some(End::Fold(f)) = e else { break };
            let Some(j) = other(k,f) else { break };
            if j == k0 || seen > points.len() { break }
            // (the fold joins `j` at its start or its end)
            from_start = !matches!(ends[j][0],Some(End::Fold(g)) if g == f);
            k = j;
            seen += 1;
        }
        let mut rail: Vec<(f64,f64)> = Vec::new();
        let mut forward = from_start;
        loop {
            used[k] = true;
            let run: Vec<(f64,f64)> = if forward { points[k].clone() } else { points[k].iter().rev().copied().collect() };
            let skip = if rail.last().is_some_and(|l| run.first() == Some(l)) { 1 } else { 0 };
            rail.extend(run.into_iter().skip(skip));
            let e = if forward { ends[k][1] } else { ends[k][0] };
            let Some(End::Fold(f)) = e else { break };
            let Some(j) = other(k,f).filter(|&j| !used[j]) else { break };
            forward = matches!(ends[j][0],Some(End::Fold(g)) if g == f);
            k = j;
        }
        if rail.len() >= 2 { rails.push(rail) }
    }
    // each laid as a curve, refined where it misses the meeting
    let speed = {
        let x = 0.5*n;
        let (sm,ds) = (s0+0.5*span,1e-6*span);
        match (posed(sm-ds,x),posed(sm+ds,x)) { (Some(p),Some(q)) => distance(p,q)/(2.*ds),_ => 1. }
    };
    let length = read.lengths[chain][read.chains[chain].edges.len()];
    let scale = [speed.max(1e-300),(length/n).max(1e-300)];
    let g = |s: f64,x: f64| -> Option<f64> { read.chain_g(chain,group,x.clamp(0.,n),&Twist::body(path.at(s).ok()?)) };
    // a point of the meeting near `(s, x)`: Newton's steps onto `g = 0` along its gradient, in the
    // instant and the place each scaled to the distance it moves
    let on_meeting = |(s,x): (f64,f64)| -> Option<(f64,f64)> {
        let (mut s,mut x) = (s,x);
        for _ in 0..30 {
            let v = g(s,x)?;
            let (hs,hx) = (1e-7*span,1e-7*n);
            let gs = (g(s+hs,x)?-g(s-hs,x)?)/(2.*hs)/scale[0];
            let gx = (g(s,(x+hx).min(n))?-g(s,(x-hx).max(0.))?)/((x+hx).min(n)-(x-hx).max(0.))/scale[1];
            let d = gs*gs+gx*gx;
            if !(d > 0.) { return None }
            let (ds,dx) = (v*gs/d,v*gx/d);
            s -= ds/scale[0];
            x = (x-dx/scale[1]).clamp(0.,n);
            if (ds.abs()+dx.abs()) <= 1e-3*tol { break }
        }
        Some((s,x))
    };
    let mut out = Vec::new();
    for mut rail in rails {
        rail.dedup_by(|p,q| (p.0-q.0).abs() <= 1e-15*span && (p.1-q.1).abs() <= 1e-15*n);
        for _ in 0..12 {
            // (points within a millionth of the rail's length of the last dropped, the last point kept
            // in place of the one before it: a fold's or a tip's, met from either side or closed on
            // by halving — the whole turn's rail on its end chain at a tip, its first points 1.4e-10
            // apart and the rest 7e-3, a collocation no solve takes)
            let placed: Vec<V> = rail.iter().map(|&(s,x)| posed(s,x).ok_or_else(|| failed("a wall's rail on an end chain off the roll")))
                .collect::<Result<_,_>>()?;
            let length = placed.windows(2).map(|w| distance(w[0],w[1])).sum::<f64>();
            let close = (1e-6*length).max(1e-3*tol);
            let mut kept: Vec<(f64,f64)> = Vec::with_capacity(rail.len());
            let mut pts: Vec<V> = Vec::with_capacity(rail.len());
            for (i,(&sx,&p)) in rail.iter().zip(&placed).enumerate() {
                if pts.last().is_some_and(|&q| distance(p,q) <= close) {
                    if i+1 < rail.len() || pts.len() < 2 { continue }
                    kept.pop();
                    pts.pop();
                }
                kept.push(sx);
                pts.push(p);
            }
            rail = kept;
            if pts.len() < 2 { break }
            let mut ts = vec![0.];
            for w in pts.windows(2) { ts.push(ts[ts.len()-1]+distance(w[0],w[1]).max(1e-300)) }
            let curve = Curve::BSpline(Arc::new(crate::nurbs::interpolate(&pts,&ts,5.min(pts.len()-1))
                .ok_or_else(|| failed(format!("a wall's rail on the end chain {chain} not laid through {} points",pts.len())))?));
            // (each span's middle: the meeting's point between its ends, against the curve)
            let mut missed: Vec<(usize,(f64,f64))> = Vec::new();
            for i in 0..rail.len()-1 {
                let (a,b) = (rail[i],rail[i+1]);
                let Some(m) = on_meeting((0.5*(a.0+b.0),0.5*(a.1+b.1))) else { continue };
                let Some(p) = posed(m.0,m.1) else { continue };
                let f = curve.inverse(p);
                if distance(curve.point(f),p) > 0.25*tol { missed.push((i,m)) }
            }
            if missed.is_empty() || rail.len() > 4096 { out.push(curve); break }
            for &(i,m) in missed.iter().rev() { rail.insert(i+1,m) }
        }
    }
    Ok(out)
}

/// **The spans of `c`'s parameter where it lies on `s`**: read at 64 places a smooth piece of it, and
/// each end where it leaves the surface closed on by halving — a curve on a continued surface leaves
/// a patch of it at its edge, its distance from the patch growing as it goes on. A stretch shorter
/// than a place's is dropped.
fn on_spans(c: &Curve,s: &Surface,tol: f64) -> Vec<[f64;2]> {
    let near = ON*tol;
    let on = |t: f64| s.implicit(c.point(t)).abs() <= near;
    let Some([t0,t1]) = crate::geom::curve_domain(c) else { return Vec::new() };
    let looks = 64*(c.breaks([t0,t1]).len()+1);
    let ts: Vec<f64> = (0..=looks).map(|i| t0+(t1-t0)*i as f64/looks as f64).collect();
    let flags: Vec<bool> = ts.iter().map(|&t| on(t)).collect();
    // where it changes between two places, halved down to a hair of the domain
    let edge = |mut a: f64,mut b: f64,from: bool| { while b-a > 1e-13*(t1-t0) { let m = 0.5*(a+b); if on(m) == from { a = m } else { b = m } } if from { a } else { b } };
    let mut out = Vec::new();
    let mut i = 0;
    while i < ts.len() {
        if !flags[i] { i += 1; continue }
        let a = if i == 0 { t0 } else { edge(ts[i-1],ts[i],false) };
        let mut j = i;
        while j+1 < ts.len() && flags[j+1] { j += 1 }
        let b = if j+1 == ts.len() { t1 } else { edge(ts[j],ts[j+1],true) };
        if j > i { out.push([a,b]) }
        i = j+1;
    }
    out
}
