//! **The strip of a face between an edge and a chord it is sampled by**, covered by two triangles of
//! the face's parameters, so that the facets' own bound (`stray`) holds it.
//!
//! **What the strip is.** A face is the points its loops go round. Drawing each stretch of a loop to
//! its chord — `c(t)` along a straight line to the chord's point for `t` — takes the loops to the
//! polygon the face was triangulated in, and a point gone round by one and not by the other is
//! crossed on the way: it is on a segment from `c(t)` to the chord, so in any convex set holding
//! the stretch and the chord. That set is a parallelogram on the chord: two of its sides run along
//! it, and two along the parameter the chord crosses.
//!
//! **Where the edge runs in the parameters**, proved over a piece `T` of the stretch about its middle
//! `m`: `c(t) ∈ c₀ + R (t − m) + e` (`Run`), so it is off the chord by the second order in `T`. A
//! line or a curve of its own in the parameters says so itself. An edge inverted onto its surface
//! has no such form, and its rate is read off the surface's: `P J(B)` near `1` over a box `B`, `P`
//! any 2×3 matrix, and
//!
//! ```text
//! P (S(c(t)) − S(c₀)) = P J̃ (c(t) − c₀),  J̃ ∈ J(B),  S(c(t)) = C(t) + ε,
//! ```
//!
//! so `c(t) − c₀` is `(P J̃)⁻¹ P` of `C(t) − S(c₀) + ε`, as long as `c(t)` is in `B`; and where that
//! puts it strictly inside `B` for every `t` of `T`, a curve in `B` at `m` never leaves it.
//!
//! **What is taken and not proved**: that the edge's curve is on the surface to `ε` — the edge's own
//! tolerance (`Edge::tol`), or what it is read to be off where that is more — and that the loop is
//! the branch its pcurve reads.
use crate::enclose::{add3,c3,dot3,sub3,Enclosed,I3};
use crate::geom::{Surface,Uv,V};
use crate::mesh::Chord;
use crate::topo::{Brep,Edge,EdgeCurve,Face,Pcurve};
use crate::util::interval::Iv;
use crate::util::space::{distance,dot,norm};

type I2 = [Iv;2];

/// The pieces a stretch is read in. The edge is off its chord by `κh²/8` and a piece's reading
/// adds `κ(h/2n)²`, an eighth as much again of it.
const PIECES: usize = 8;
/// Halvings of a piece that has no proved enclosure whole: a trace's certificate holds over a short
/// stretch where it does not over a long one, and a surface's rates open with the box.
const HALVED: usize = 5;
/// Boxes tried about an inverted piece, each twice the last or more.
const TRIES: usize = 8;

/// A piece of an edge in the parameters: within `at + rate (t − m)`, `m` its middle.
struct Run { at: I2,rate: I2 }

/// Two triangles of the face's parameters that hold the strip between the chord `c` and its
/// stretch of the edge, or the kind of what has no proved enclosure.
pub(super) fn cover(b: &Brep,f: &Face,c: &Chord) -> Result<[[Uv;3];2],&'static str> {
    let use_ = &f.loops[c.coedge[0]][c.coedge[1]];
    let e = &b.edges()[use_.edge.index()];
    let [p,q] = c.uv;
    // the parameter the chord runs along, by its length in space, and the one it crosses
    let (_,su,sv) = f.surface.d1([0.5*(p[0]+q[0]),0.5*(p[1]+q[1])]);
    let long = |k: usize,d: V| norm(d)*(q[k]-p[k]).abs();
    let (x,y) = if long(0,su) >= long(1,sv) && p[0] != q[0] || p[1] == q[1] { (0,1) } else { (1,0) };
    let slope = if p[x] == q[x] { 0. } else { (q[y]-p[y])/(q[x]-p[x]) };
    // how far across the chord a point is
    let off = |at: I2| (at[y]-Iv::point(p[y]))-(at[x]-Iv::point(p[x])).times(slope);
    let (mut along,mut across) = (Iv::point(p[x]).hull(Iv::point(q[x])),Iv::point(0.).hull(off(q.map(Iv::point))));
    let [t0,t1] = c.t;
    let cut = |i: usize| if i == PIECES { t1 } else { t0+(t1-t0)*(i as f64/PIECES as f64) };
    let mut left: Vec<([f64;2],usize)> = (0..PIECES).map(|i| ([cut(i),cut(i+1)],HALVED)).collect();
    while let Some((t,halvings)) = left.pop() {
        let m = 0.5*(t[0]+t[1]);
        let run = match run(b,f,e,&use_.pcurve,t,m) {
            Ok(run) => run,
            Err(kind) if halvings == 0 => return Err(kind),
            Err(_) => { left.extend([([t[0],m],halvings-1),([m,t[1]],halvings-1)]); continue }
        };
        let dt = Iv::new(t[0],t[1])-Iv::point(m);
        along = along.hull(run.at[x]+run.rate[x]*dt);
        across = across.hull(off(run.at)+(run.rate[y]-run.rate[x].times(slope))*dt);
    }
    // the parallelogram's corners, rounded away from it
    let ([a,z],Some([lo,hi])) = (along.bounds().ok_or("chord")?,across.bounds()) else { return Err("chord") };
    let corner = |s: f64,over: bool| -> Uv {
        let w = if over { hi } else { lo };
        let v = Iv::point(p[y])+(Iv::point(s)-Iv::point(p[x])).times(slope)+Iv::point(w);
        let v = if over { v.hi() } else { v.lo() };
        if x == 0 { [s,v] } else { [v,s] }
    };
    let [k0,k1,k2,k3] = [corner(a,false),corner(z,false),corner(z,true),corner(a,true)];
    if [k0,k1,k2,k3].iter().flatten().any(|v| !v.is_finite()) { return Err("chord") }
    Ok([[k0,k1,k2],[k0,k2,k3]])
}

/// The edge over the piece `t` in the face's parameters.
fn run(b: &Brep,f: &Face,e: &Edge,pcurve: &Pcurve,t: [f64;2],m: f64) -> Result<Run,&'static str> {
    match pcurve {
        Pcurve::Line {a,b} => {
            let (t0,l) = (Iv::point(e.t[0]),Iv::point(e.t[1])-Iv::point(e.t[0]));
            let rate: I2 = std::array::from_fn(|k| (Iv::point(b[k])-Iv::point(a[k]))/l);
            Ok(Run {at:std::array::from_fn(|k| Iv::point(a[k])+rate[k]*(Iv::point(m)-t0)),rate})
        }
        Pcurve::Curve(c) => {
            let (at,over) = (c.enclose([[m,m]]),c.enclose([t]));
            if !at.proved || !over.proved { return Err(c.kind()) }
            Ok(Run {at:[at.at[0],at.at[1]],rate:[over.d[0][0],over.d[0][1]]})
        }
        Pcurve::Inverse {..} => {
            let EdgeCurve::Curve(c) = &e.curve else { return Err(e.curve.kind()) };
            let (at,over) = (c.enclose([[m,m]]),c.enclose([t]));
            if !at.proved || !over.proved { return Err(c.kind()) }
            let foot = pcurve.at(m,e,&f.surface,b.vertices());
            let gap = e.tol().max(distance(f.surface.point(foot),at.at.map(Iv::mid)));
            inverted(&f.surface,foot,at.at,over.d[0],Iv::new(t[0],t[1])-Iv::point(m),gap).ok_or(f.surface.kind())
        }
    }
}

/// The curve `at + rate dt`, within `gap` of `s`, in its parameters about `foot` (the module's).
fn inverted(s: &Surface,foot: Uv,at: I3,rate: I3,dt: Iv,gap: f64) -> Option<Run> {
    let on = s.enclose(foot.map(|x| [x,x]));
    if !on.proved { return None }
    // `P`: the partials' own pseudo-inverse there, as a float reads it
    let [u,v] = on.d.map(|d| d.map(Iv::mid));
    let (uu,uv,vv) = (dot(u,u),dot(u,v),dot(v,v));
    let det = uu*vv-uv*uv;
    let p: [V;2] = [std::array::from_fn(|k| (vv*u[k]-uv*v[k])/det),std::array::from_fn(|k| (uu*v[k]-uv*u[k])/det)];
    if p.iter().flatten().any(|x| !x.is_finite()) { return None }
    let by = |w: I3| -> I2 { p.map(|r| dot3(c3(r),w)) };
    let (slack,rate) = (by(add3(sub3(at,on.at),[Iv::new(-gap,gap);3])),by(rate));
    // `(P J)⁻¹` of a vector over a box
    let solve = |bx: I2| -> Option<Run> {
        let e = s.enclose([bx[0].bounds()?,bx[1].bounds()?]);
        if !e.proved { return None }
        let [a,c] = e.d.map(by);
        let det = a[0]*c[1]-c[0]*a[1];
        if !(det.lo() > 0.) { return None }
        let inv = |w: I2| -> I2 { [(c[1]*w[0]-c[0]*w[1])/det,(a[0]*w[1]-a[1]*w[0])/det] };
        let off = inv(slack);
        Some(Run {at:std::array::from_fn(|k| Iv::point(foot[k])+off[k]),rate:inv(rate)})
    };
    let holds = |r: &Run| -> I2 { std::array::from_fn(|k| r.at[k]+r.rate[k]*dt) };
    // a first box from the surface as it is at the foot, each side of it doubled until it holds what
    // it gives
    let ulp = |k: usize| 64.*f64::EPSILON*(1.+foot[k].abs());
    let grown = |x: I2| -> I2 { std::array::from_fn(|k| {
        let r = 2.*(x[k]-Iv::point(foot[k])).mag()+ulp(k);
        Iv::new(foot[k]-r,foot[k]+r)
    }) };
    let mut bx = grown(holds(&solve(foot.map(Iv::point))?));
    for _ in 0..TRIES {
        let r = solve(bx)?;
        let x = holds(&r);
        let held: [bool;2] = std::array::from_fn(|k| x[k].lo() > bx[k].lo() && x[k].hi() < bx[k].hi());
        if held == [true;2] {
            // (once more over what it was found in, so its rate is as close as the piece allows)
            return solve(x).or(Some(r))
        }
        // (only what is not held yet: what one parameter gives is loosened as the other's box opens,
        // so the two doubled together never close where one of them moves with the other alone)
        let more = grown(std::array::from_fn(|k| x[k].hull(bx[k])));
        bx = std::array::from_fn(|k| if held[k] { bx[k] } else { more[k] });
    }
    None
}
