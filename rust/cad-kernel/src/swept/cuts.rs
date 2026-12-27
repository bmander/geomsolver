//! **A sheet's cuts, traced in the sweep's coordinates** (docs/exact-sheets-plan.md, N2–N3).
//!
//! A sheet `A(u, s₁)` of the sweep — a wall, a fan, a face of the tool posed at an end — is cut
//! where its burial changes (`member::Depth`): beyond the cut another instant holds its
//! points inside the tool, and the cut is where that instant's hold reaches nought. Its witness,
//! the tool's feature nearest there, gives the cut's equations in the tool's own frame, each a
//! closed form of the tool and the motion, with `X = A(u, s₁)` and `Y(σ) = M(σ)⁻¹X`:
//!
//! - a face `S_h(a, b)` at an instant `σ` inside the roll: `S_h(a, b) = Y(σ)` and
//!   `N_h(a, b) · Y′(σ) = 0` (the point on the wall the face sweeps at `σ`);
//! - an edge `C(t)` at `σ`: `C(t) = Y(σ)` (the point on the fan the edge sweeps);
//! - a face at a roll's end `e`: `S_h(a, b) = Y(e)` (the point on the face posed there).
//!
//! A chart boundary or an interior turn supplies a point on a component.
//! Continue along the Jacobian's null vector in both directions, each step
//! pulled back by Newton, until it leaves the sheet's parameters, the witness's face or the roll.
//! The points are on `A` exactly (its own parameters) and on the witness's sheet to the solve:
//! no sheet's distance is read in space.
use crate::geom::{Surface,Uv,V};
use crate::query::{Feature,Located,Place};
use crate::topo::{Brep,EdgeCurve};
use crate::trajectory::{Motion,Pose,Trajectory};
use crate::util::space::{add,distance,dot,norm,scale,sub};
use super::member::{Burial,Depth,Swept};
use super::closed::Unbuilt;
use super::smooth::Smooth;
use super::leaving::Leaving;

mod events;
mod pairs;
mod envelope;

/// **What holds a cut's points on the tool's boundary**: a face swept at an instant inside the
/// roll, an edge swept so, or a face posed at the roll's end `end`.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Witness { Face { face: usize },Edge { edge: usize },End { face: usize,end: f64 } }

/// **Which sheet of the sweep a cut's other side is**, named by what carries it (`smooth::Smooth`):
/// a wall a smooth group of the tool's faces sweeps (which of the group's walls, the instants say:
/// `Cut::instants`), the fan a sharp chain of its edges sweeps, or a face posed at the roll's
/// start (0) or end (1).
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum Partner { Wall { group: usize },Fan { chain: usize },Pose { end: usize,face: usize } }

/// **A cut of a candidate's face** (`cuts`): the face (`(candidate, face)`), the sheet it meets
/// there (`Partner`), its points in space, in the face's parameters and the instants the partner
/// holds them at, in order, and whether it closes. A cut whose witness passes from one sheet onto
/// another is two, sharing the point it passes at.
#[derive(Clone,Debug)]
pub struct Cut { pub sheet: (usize,usize),pub partner: Partner,pub pts: Vec<V>,pub uv: Vec<Uv>,pub instants: Vec<f64>,
    /// The witness's face's own parameters at each point, where it is a face (swept or posed).
    pub faced: Vec<Option<Uv>>,
    pub closed: bool,
    /// **The cut laid as a curve** (`laid`): the cubic through its points with the meeting's own
    /// tangents there, its parameter their chord length, each span halved until its middle stands
    /// within a quarter of the tolerance of the meeting's — read with no sheet evaluated.
    pub curve: Option<crate::geom::Curve>,
    /// Why it ends each way (`End`), its start's first.
    pub ends: [End;2] }

/// **Why a cut's trace ends**: it left the sheet's parameters, the witness's face or edge, or
/// the roll; a face posed at an end stopped bounding the sweep there (`Turn`: the tool, moving on,
/// comes back over its point); a step would not come back to it; the tangent or a reading failed;
/// it closed; or it ran to its count of points. A cut of a sheet by its own carrier at another
/// instant (its meeting with itself) ends where it reaches its own instant (`Fold`: the sheet's
/// fold, where its map from its parameters is singular and the two instants are one).
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum End { Sheet,Witness,Roll,Turn,Fold,Step,Read,Closed,Count }

/// A cut's equations over `z = (u, s₁, witness's unknowns)`: the face's `(a, b, σ)`, the edge's
/// `(t, σ)`, the end's `(a, b)`.
struct Eqs<'a> { tool: &'a Brep,path: &'a Trajectory,a: &'a Surface,w: Witness,roll: [f64;2] }

/// The steps by differences a cut's equations take in the instant and in a face's parameters, as
/// fractions of the roll and of the face's span: central differences' truncation and rounding
/// alike at about the cube root of the rounding.
const STEP: f64 = 1e-6;
/// The step by differences of the motion's own rate its second rate is read at, as a fraction of
/// the roll: a difference of exact rates, its rounding the rate's over the step, its truncation the
/// third rate's over the step squared, both near a part in 10⁹.
const RATE_STEP: f64 = 1e-4;
/// The least a step's motion in space per unit of the unknowns is taken as, of the most seen on
/// the trace: where the cut's point turns back on the sheet (a cusp) the step in the unknowns is
/// kept to that.
const CUSP: f64 = 0.05;
/// How many of a trace's shortest steps a step passing onto the rim of a face the sheet is carried
/// from is shortened to, a quarter each time, before the cut is landed on the rim (`traced`).
const SHORTER: f64 = 64.;
/// The most Newton steps a cut's point is pulled back by.
const PULLS: usize = 12;
/// The most times a Newton step is halved that does not lessen the residual (`pull`).
const HALVINGS: usize = 8;
/// The most points one way along a cut.
const MOST_POINTS: usize = 4000;

impl Eqs<'_> {
    fn unknowns(&self) -> usize { match self.w { Witness::Face {..} => 5,Witness::Edge {..} => 4,Witness::End {..} => 4 } }
    fn pose(&self,s: f64) -> Option<Pose> { self.path.pose(s).ok().map(|p| p.inverse()) }
    /// The pose into the tool's frame at `s` with its rate, the motion's own.
    fn motion(&self,s: f64) -> Option<Motion> { self.path.at(s).ok().map(|m| m.inverse()) }
    /// The residuals and their Jacobian at `z` (rows by unknowns), and the sheet's point there.
    fn read(&self,z: &[f64]) -> Option<(Vec<f64>,Vec<Vec<f64>>,V)> {
        let (x,xu,xs) = self.a.d1([z[0],z[1]]);
        let span = (self.roll[1]-self.roll[0]).abs();
        match self.w {
            Witness::Face {face} | Witness::End {face,..} => {
                let sigma = match self.w { Witness::End {end,..} => end,_ => z[4] };
                let f = &self.tool.faces()[face];
                let uv = [z[2],z[3]];
                let (p,pa,pb) = f.surface.d1(uv);
                let m = self.pose(sigma)?;
                let y = m.point(x);
                let mut r = sub(p,y).to_vec();
                let mut j = vec![vec![0.;self.unknowns()];3];
                let (yu,ys) = (m.vector(xu),m.vector(xs));
                for k in 0..3 { j[k][0] = -yu[k]; j[k][1] = -ys[k]; j[k][2] = pa[k]; j[k][3] = pb[k] }
                if let Witness::Face {..} = self.w {
                    // (the point's rate and its parameters' rates read off the motion's own, its
                    // second rate by differences of the first over a wider step: the contact's row
                    // read to the rounding, where the sheet all but touches the wall its Jacobian
                    // stands within a hair of singular and a coarser row turns its tangent)
                    let mo = self.motion(sigma)?;
                    let still = mo.velocity([0.;3]);
                    let rate = |v: V| sub(mo.velocity(v),still);
                    let dy = mo.velocity(x);
                    for k in 0..3 { j[k][4] = -dy[k] }
                    // the contact: the face's normal square to the point's rate, and its rates
                    let n = |uv: Uv| f.surface.normal(uv);
                    let n0 = n([z[2],z[3]])?;
                    r.push(dot(n0,dy));
                    let mut row = vec![0.;5];
                    row[0] = dot(n0,rate(xu));
                    row[1] = dot(n0,rate(xs));
                    for (k,c) in [(2usize,0usize),(3,1)] {
                        let d = STEP*(1.+z[k].abs());
                        let mut up = [z[2],z[3]];
                        let mut dn = up;
                        up[c] += d; dn[c] -= d;
                        row[k] = dot(sub(n(up)?,n(dn)?),dy)*0.5/d;
                    }
                    let h = RATE_STEP*span;
                    let (vp,vm) = (self.motion(sigma+h)?.velocity(x),self.motion(sigma-h)?.velocity(x));
                    row[4] = dot(n0,scale(sub(vp,vm),0.5/h));
                    j.push(row);
                }
                Some((r,j,x))
            }
            Witness::Edge {edge} => {
                let EdgeCurve::Curve(c) = &self.tool.edges()[edge].curve else { return None };
                let (p,pt,_) = c.d2(z[2]);
                let m = self.motion(z[3])?;
                let y = m.point(x);
                let dy = m.velocity(x);
                let (yu,ys) = (m.vector(xu),m.vector(xs));
                let r = sub(p,y).to_vec();
                let j = (0..3).map(|k| vec![-yu[k],-ys[k],pt[k],-dy[k]]).collect();
                Some((r,j,x))
            }
        }
    }
}

/// `J⁺ r`, the least step clearing `r` under the Jacobian `J` (rows by unknowns, rows fewer or as
/// many): `Jᵀ (J Jᵀ)⁻¹ r`. `None` where `J J ᵀ` is singular.
fn least_step(j: &[Vec<f64>],r: &[f64]) -> Option<Vec<f64>> {
    let (m,n) = (j.len(),j[0].len());
    let mut g = vec![0.;m*m];
    for a in 0..m { for b in 0..m { g[a*m+b] = (0..n).map(|k| j[a][k]*j[b][k]).sum() } }
    let mut y = r.to_vec();
    if !crate::util::linalg::lu_solve(m,&mut g,&mut y) { return None }
    Some((0..n).map(|k| (0..m).map(|a| j[a][k]*y[a]).sum()).collect())
}

/// The determinant of the square `a` (rows), by elimination with partial pivoting.
fn det(mut a: Vec<Vec<f64>>) -> f64 {
    let n = a.len();
    let mut d = 1.;
    for c in 0..n {
        let p = (c..n).max_by(|&x,&y| a[x][c].abs().total_cmp(&a[y][c].abs())).unwrap();
        if a[p][c] == 0. { return 0. }
        if p != c { a.swap(p,c); d = -d }
        d *= a[c][c];
        for r in c+1..n {
            let f = a[r][c]/a[c][c];
            for k in c..n { a[r][k] -= f*a[c][k] }
        }
    }
    d
}

/// The null vector of `J` (one row fewer than unknowns), by its cofactors, unit.
fn tangent(j: &[Vec<f64>]) -> Option<Vec<f64>> {
    let n = j[0].len();
    let t: Vec<f64> = (0..n).map(|i| {
        let minor: Vec<Vec<f64>> = j.iter().map(|row| row.iter().enumerate().filter(|&(k,_)| k != i).map(|(_,&v)| v).collect()).collect();
        if i % 2 == 0 { det(minor) } else { -det(minor) }
    }).collect();
    let l = t.iter().map(|v| v*v).sum::<f64>().sqrt();
    (l > 0. && l.is_finite()).then(|| t.iter().map(|v| v/l).collect())
}

/// Newton from `z` onto the cut, its residual's point part within `tol`: the least step each
/// time (rows fewer than unknowns), with the extra rows `pin` (each a row of the Jacobian and its
/// residual's function) held too. The point and the unknowns.
fn pull(eqs: &Eqs,mut z: Vec<f64>,tol: f64,pin: &dyn Fn(&[f64]) -> Vec<(f64,Vec<f64>)>) -> Option<(Vec<f64>,V)> {
    // (the rows' residual, which the least step descends)
    let size = |z: &[f64]| -> Option<f64> {
        let (r,_,_) = eqs.read(z)?;
        Some(r.iter().chain(pin(z).iter().map(|(pr,_)| pr)).map(|v| v*v).sum::<f64>())
    };
    for _ in 0..PULLS {
        let (mut r,mut j,x) = eqs.read(&z)?;
        for (pr,pj) in pin(&z) { r.push(pr); j.push(pj) }
        let off = norm([r[0],r[1],r[2]]);
        let contact = if r.len() > 3 { r[3].abs() } else { 0. };
        let mut step = least_step(&j,&r)?;
        // (halved while it does not lessen the residual: a full step from a seed off the cut can
        // leap onto another branch of the meeting, the trivial one at the end among them)
        let was: f64 = r.iter().map(|v| v*v).sum();
        for _ in 0..HALVINGS {
            let tried: Vec<f64> = z.iter().zip(&step).map(|(zk,dk)| zk-dk).collect();
            if size(&tried).is_some_and(|s| s < was) || was == 0. { break }
            for d in step.iter_mut() { *d *= 0.5 }
        }
        for (zk,dk) in z.iter_mut().zip(&step) { *zk -= dk }
        if off <= 1e-3*tol && contact <= 1e-3*tol*(1.+norm(x)) && step.iter().map(|v| v.abs()).fold(0.,f64::max) <= 1e-9 {
            let x = eqs.a.point([z[0],z[1]]);
            return Some((z,x))
        }
    }
    let (r,_,x) = eqs.read(&z)?;
    (norm([r[0],r[1],r[2]]) <= tol && pin(&z).iter().all(|(pr,_)| pr.abs() <= tol)).then_some((z,x))
}

/// **The witness's own unknowns at a sheet point held** (`reduced`): from `z`'s, Newton on the
/// foot of the sheet's point `M(σ)⁻¹ x` on the witness — square to its face's two tangents, or to
/// its edge's — and, swept, on the instant its distance is stationary at (the face's normal square
/// to the point's rate, or the edge's foot square to it). Each reading exact, the rows' Jacobian by
/// differences: Newton settles to the rows' rounding whatever its Jacobian's.
fn inner(eqs: &Eqs,z: &[f64]) -> Option<Vec<f64>> {
    let x = eqs.a.point([z[0],z[1]]);
    let span = (eqs.roll[1]-eqs.roll[0]).abs();
    let rows = |w: &[f64]| -> Option<Vec<f64>> {
        Some(match eqs.w {
            Witness::Face {face} => {
                let mo = eqs.motion(w[2])?;
                let (y,dy) = (mo.point(x),mo.velocity(x));
                let f = &eqs.tool.faces()[face];
                let (p,pa,pb) = f.surface.d1([w[0],w[1]]);
                let n = f.surface.normal([w[0],w[1]])?;
                let g = sub(y,p);
                vec![dot(g,pa),dot(g,pb),dot(n,dy)]
            }
            Witness::End {face,end} => {
                let y = eqs.pose(end)?.point(x);
                let (p,pa,pb) = eqs.tool.faces()[face].surface.d1([w[0],w[1]]);
                let g = sub(y,p);
                vec![dot(g,pa),dot(g,pb)]
            }
            Witness::Edge {edge} => {
                let EdgeCurve::Curve(c) = &eqs.tool.edges()[edge].curve else { return None };
                let mo = eqs.motion(w[1])?;
                let (y,dy) = (mo.point(x),mo.velocity(x));
                let (p,pt) = c.d1(w[0]);
                let g = sub(y,p);
                vec![dot(g,pt),dot(g,dy)]
            }
        })
    };
    let instant = instant_at(eqs.w).map(|i| i-2);
    let mut w = z[2..].to_vec();
    let n = w.len();
    let mut last = f64::INFINITY;
    for _ in 0..INNER_PULLS {
        let r = rows(&w)?;
        let size: f64 = r.iter().map(|v| v*v).sum::<f64>().sqrt();
        let mut j = vec![vec![0.;n];n];
        for k in 0..n {
            let d = if Some(k) == instant { RATE_STEP*span } else { STEP*(1.+w[k].abs()) };
            let (mut a,mut b) = (w.clone(),w.clone());
            a[k] += d; b[k] -= d;
            let (ra,rb) = (rows(&a)?,rows(&b)?);
            for i in 0..n { j[i][k] = (ra[i]-rb[i])/(2.*d) }
        }
        let mut g: Vec<f64> = j.iter().flatten().copied().collect();
        let mut step = r.clone();
        if !crate::util::linalg::lu_solve(n,&mut g,&mut step) { return None }
        for (a,b) in w.iter_mut().zip(&step) { *a -= b }
        let moved = step.iter().zip(&w).map(|(d,a)| d.abs()/(1.+a.abs())).fold(0.,f64::max);
        if moved <= 1e-14 || (size >= last && moved <= 1e-11) { break }
        last = size;
    }
    if !w.iter().all(|v| v.is_finite()) { return None }
    let mut out = vec![z[0],z[1]];
    out.extend(w);
    Some(out)
}

/// The most Newton steps the witness's own unknowns are settled by (`inner`).
const INNER_PULLS: usize = 24;

/// **The sheet's signed distance from its witness and its rates in the sheet's parameters** at `z`
/// settled by `inner`: the distance along the witness's normal there (the face's, or an edge's
/// `c' × Ẏ`, square to its fan), and its gradient `m · M(σ)⁻¹ (xᵤ, xᵥ)` — the foot's and the
/// instant's own rates fall out, their rows being nought — exact however near the sheet and the
/// witness lie tangent, where the whole system's Jacobian is all but singular.
fn reduced(eqs: &Eqs,z: &[f64]) -> Option<(f64,[f64;2],V)> {
    let (x,xu,xs) = eqs.a.d1([z[0],z[1]]);
    let (m,y,p) = match eqs.w {
        Witness::Face {face} | Witness::End {face,..} => {
            let sigma = match eqs.w { Witness::End {end,..} => end,_ => z[4] };
            let f = &eqs.tool.faces()[face];
            let pose = eqs.pose(sigma)?;
            let n = f.surface.normal([z[2],z[3]])?;
            (n,(pose.point(x),pose.vector(xu),pose.vector(xs)),eqs.tool.faces()[face].surface.point([z[2],z[3]]))
        }
        Witness::Edge {edge} => {
            let EdgeCurve::Curve(c) = &eqs.tool.edges()[edge].curve else { return None };
            let mo = eqs.motion(z[3])?;
            let (p,pt) = c.d1(z[2]);
            let n = crate::util::space::normalised(crate::util::space::cross(pt,mo.velocity(x)))?;
            (n,(mo.point(x),mo.vector(xu),mo.vector(xs)),p)
        }
    };
    let (y,yu,ys) = y;
    Some((dot(m,sub(y,p)),[dot(m,yu),dot(m,ys)],x))
}

/// **A cut's point pulled by its signed distance** (`reduced`): the witness's unknowns settled at
/// each of the sheet's points (`inner`), the sheet's parameters moved along the distance's
/// gradient, or, held to the line `k · (uv − q) = 0`, to where the line crosses its zero. The
/// pull of a meeting all but tangent, where the whole system's (`pull`) Jacobian is all but
/// singular and its Newton creeps.
fn pull_reduced(eqs: &Eqs,z: &[f64],tol: f64,hold: Option<(Uv,Uv)>) -> Option<(Vec<f64>,V)> {
    let mut z = inner(eqs,z)?;
    for _ in 0..PULLS {
        let (d,g,_) = reduced(eqs,&z)?;
        let step = match hold {
            Some((q,k)) => {
                let c = k[0]*(z[0]-q[0])+k[1]*(z[1]-q[1]);
                let det = g[0]*k[1]-g[1]*k[0];
                if !(det.abs() > 0.) { return None }
                [(d*k[1]-g[1]*c)/det,(g[0]*c-k[0]*d)/det]
            }
            None => {
                let l = g[0]*g[0]+g[1]*g[1];
                if !(l > 0.) { return None }
                [d*g[0]/l,d*g[1]/l]
            }
        };
        let mut next = z.clone();
        next[0] -= step[0]; next[1] -= step[1];
        z = inner(eqs,&next)?;
        if d.abs() <= 1e-3*tol && step[0].abs().max(step[1].abs()) <= 1e-13*(1.+z[0].abs().max(z[1].abs())) { break }
    }
    let (d,_,x) = reduced(eqs,&z)?;
    let (r,_,_) = eqs.read(&z)?;
    (d.abs() <= tol && norm([r[0],r[1],r[2]]) <= tol).then_some((z,x))
}

/// **The way a cut runs at `z` in the sheet's parameters, by its signed distance** (`reduced`):
/// square to the distance's gradient, turned along `toward` (a way in space), and its speed in
/// space per unit of it.
fn reduced_way(eqs: &Eqs,z: &[f64],toward: V) -> Option<(Uv,f64)> {
    let (_,g,_) = reduced(eqs,z)?;
    let (_,xu,xs) = eqs.a.d1([z[0],z[1]]);
    let l = (g[0]*g[0]+g[1]*g[1]).sqrt();
    if !(l > 0.) { return None }
    let mut t = [-g[1]/l,g[0]/l];
    let mut ahead = add(scale(xu,t[0]),scale(xs,t[1]));
    if dot(ahead,toward) < 0. { t = [-t[0],-t[1]]; ahead = scale(ahead,-1.) }
    let speed = norm(ahead);
    (speed > 0.).then_some((t,speed))
}

/// Whether `z`'s unknowns stand within the sheet's parameters `inside`, the witness's face or
/// edge, and the roll.
fn within(eqs: &Eqs,z: &[f64],inside: [Uv;2],read: &Smooth) -> Option<End> {
    let tool = &read.located;
    let [lo,hi] = inside;
    if z[0] < lo[0] || z[0] > hi[0] || z[1] < lo[1] || z[1] > hi[1] { return Some(End::Sheet) }
    let [r0,r1] = [eqs.roll[0].min(eqs.roll[1]),eqs.roll[0].max(eqs.roll[1])];
    match eqs.w {
        Witness::Face {face} | Witness::End {face,..} => {
            if let Witness::Face {..} = eqs.w { if z[4] < r0 || z[4] > r1 { return Some(End::Roll) } }
            let f = &eqs.tool.faces()[face];
            let q = f.surface.point([z[2],z[3]]);
            if tool.face_place(face,q) == Place::Out { return Some(End::Witness) }
            // (a face posed at an end bounds the sweep where the point, held at the end, leaves
            // the tool as the roll runs in from it: its rate along the outward normal outward)
            if let Witness::End {end,..} = eqs.w {
                let inward = if end == eqs.roll[0] { eqs.roll[1]-eqs.roll[0] } else { eqs.roll[0]-eqs.roll[1] };
                let h = STEP*inward;
                let x = eqs.a.point([z[0],z[1]]);
                let (Some(m0),Some(m1)) = (eqs.pose(end),eqs.pose(end+h)) else { return Some(End::Read) };
                let n = f.surface.normal([z[2],z[3]])?;
                let n = if f.reversed { scale(n,-1.) } else { n };
                if dot(n,sub(m1.point(x),m0.point(x))) < 0. { return Some(End::Turn) }
            }
            None
        }
        Witness::Edge {edge} => {
            let e = &eqs.tool.edges()[edge];
            if z[3] < r0 || z[3] > r1 { return Some(End::Roll) }
            if z[2] < e.t[0] || z[2] > e.t[1] { return Some(End::Witness) }
            let [a,b] = read.sides[edge]?;
            let (Some(x),Some(y)) = (edge_rate(eqs,z,read,a),edge_rate(eqs,z,read,b)) else { return Some(End::Read) };
            (x*y > 0.).then_some(End::Turn)
        }
    }
}

/// One point of a trace: the witness its equations are, their unknowns there, and the point.
#[derive(Clone,Debug)]
struct Step { w: Witness,z: Vec<f64>,x: V }

/// **The point two witnesses' cuts meet at**: Newton on both sets of equations at once, over the
/// sheet's parameters they share and each one's own unknowns — as many equations as unknowns
/// whatever the two, the sheet's point on both witnesses' sheets.
fn junction(e1: &Eqs,z1: &[f64],e2: &Eqs,z2: &[f64],tol: f64) -> Option<(Vec<f64>,Vec<f64>,V)> {
    let (n1,n2) = (z1.len(),z2.len());
    let mut z: Vec<f64> = z1.to_vec();
    z.extend_from_slice(&z2[2..]);
    let split = |z: &[f64]| -> (Vec<f64>,Vec<f64>) {
        let a = z[..n1].to_vec();
        let mut b = vec![z[0],z[1]];
        b.extend_from_slice(&z[n1..]);
        (a,b)
    };
    // (both sets' residual, which the step descends)
    let size = |z: &[f64]| -> Option<f64> {
        let (a,b) = split(z);
        Some(e1.read(&a)?.0.iter().chain(e2.read(&b)?.0.iter()).map(|v| v*v).sum())
    };
    for _ in 0..PULLS {
        let (a,b) = split(&z);
        let (r1,j1,_) = e1.read(&a)?;
        let (r2,j2,_) = e2.read(&b)?;
        let n = z.len();
        let mut r = r1.clone();
        r.extend_from_slice(&r2);
        let mut j: Vec<Vec<f64>> = j1.iter().map(|row| { let mut x = row.clone(); x.resize(n,0.); x }).collect();
        for row in &j2 {
            let mut x = vec![0.;n];
            x[0] = row[0]; x[1] = row[1];
            for k in 2..n2 { x[n1+k-2] = row[k] }
            j.push(x);
        }
        if j.len() != n { return None }
        // The simultaneous system is square. Normal equations would
        // square its condition number at a nearly tangent switch.
        let mut matrix: Vec<_> = j.iter().flatten().copied().collect();
        let mut step = r.clone();
        if !crate::util::linalg::lu_solve(n,&mut matrix,&mut step) { return None }
        // (halved while it does not lessen the residual, as `pull`'s: a full step from beside a
        // crossing of two branches leaps onto the other)
        let was: f64 = r.iter().map(|v| v*v).sum();
        for _ in 0..HALVINGS {
            let tried: Vec<f64> = z.iter().zip(&step).map(|(zk,dk)| zk-dk).collect();
            if size(&tried).is_some_and(|s| s < was) || was == 0. { break }
            for d in step.iter_mut() { *d *= 0.5 }
        }
        for (zk,dk) in z.iter_mut().zip(&step) { *zk -= dk }
        if step.iter().map(|v| v.abs()).fold(0.,f64::max) <= 1e-11 { break }
    }
    let (a,b) = split(&z);
    let (r1,_,x) = e1.read(&a)?;
    let (r2,_,_) = e2.read(&b)?;
    let settled = |r: &[f64]| norm([r[0],r[1],r[2]]) <= tol &&
        r.get(3).is_none_or(|g| g.abs() <= tol*(1.+norm(x)));
    (settled(&r1) && settled(&r2)).then_some((a,b,x))
}

/// **Where a witness swept at an instant passes onto a face posed at the roll's end**, either
/// way: the swept one's equations held at the end's instant, the posed one's at the same point of
/// the sheet. (Not `junction`: a face's wall and the face posed at the end meet tangentially, along
/// the face's contact there, so their joint equations meet at a double root.)
fn at_end(e1: &Eqs,z1: &[f64],e2: &Eqs,z2: &[f64],tol: f64) -> Option<(Vec<f64>,Vec<f64>,V)> {
    let swept = |w: Witness| match w { Witness::Face {..} => Some(4),Witness::Edge {..} => Some(3),Witness::End {..} => None };
    let (first,(sw,mut sz),(pw,pz)) = match (swept(e1.w),e2.w) {
        (Some(_),Witness::End {..}) => (true,(e1,z1.to_vec()),(e2,z2.to_vec())),
        (None,_) => (false,(e2,z2.to_vec()),(e1,z1.to_vec())),
        _ => return None,
    };
    let Witness::End {end,..} = pw.w else { return None };
    let i = swept(sw.w)?;
    sz[i] = end;
    let held = |z: &[f64]| { let mut row = vec![0.;z.len()]; row[i] = 1.; vec![(z[i]-end,row)] };
    let (sz,x) = pull(sw,sz,tol,&held)?;
    // (the posed face's parameters at that point: from the swept face's own where it is the same
    // face, else pulled with the sheet's held)
    let pz = match (sw.w,pw.w) {
        (Witness::Face {face:a},Witness::End {face:b,..}) if a == b => vec![sz[0],sz[1],sz[2],sz[3]],
        _ => {
            let (u,s) = (sz[0],sz[1]);
            let hold = |z: &[f64]| {
                let mut a = vec![0.;z.len()]; a[0] = 1.;
                let mut b = vec![0.;z.len()]; b[1] = 1.;
                vec![(z[0]-u,a),(z[1]-s,b)]
            };
            let mut start = pz;
            start[0] = u; start[1] = s;
            pull(pw,start,tol,&hold)?.0
        }
    };
    Some(if first { (sz,pz,x) } else { (pz,sz,x) })
}

/// The tool-frame point and the instant a witness's unknowns stand at.
fn tool_point(eqs: &Eqs,z: &[f64]) -> Option<(V,f64)> {
    match eqs.w {
        Witness::Face {face} => Some((eqs.tool.faces()[face].surface.point([z[2],z[3]]),z[4])),
        Witness::End {face,end} => Some((eqs.tool.faces()[face].surface.point([z[2],z[3]]),end)),
        Witness::Edge {edge} => match &eqs.tool.edges()[edge].curve { EdgeCurve::Curve(c) => Some((c.point(z[2]),z[3])),_ => None },
    }
}

/// The two normal velocities have opposite signs in the active
/// part of a fan. At its rail one vanishes and that face takes over.
fn edge_rate(e: &Eqs,z: &[f64],read: &Smooth,face: usize) -> Option<f64> {
    let (p,t) = tool_point(e,z)?;
    let twist = crate::trajectory::Twist::body(e.path.at(t).ok()?);
    Some(dot(read.located.outward(face,p)?,twist.velocity(p)))
}

/// The fan and the adjacent wall have a common tangent at their
/// junction. Eliminate the wall's foot using the edge and append
/// just its contact equation to the fan's three positional rows.
fn at_rail(e: &Eqs,z: &[f64],read: &Smooth,face: usize,tol: f64) -> Option<(Vec<f64>,Vec<f64>,V)> {
    let g = |z: &[f64]| edge_rate(e,z,read,face).unwrap_or(f64::NAN);
    let contact = |z: &[f64]| {
        let mut row = vec![0.;4];
        for k in [2,3] {
            let h = STEP*(1.+z[k].abs());
            let mut y = z.to_vec();
            y[k] += h;
            let plus = g(&y);
            y[k] -= 2.*h;
            row[k] = (plus-g(&y))/(2.*h);
        }
        vec![(g(z),row)]
    };
    let (ze,x) = pull(e,z.to_vec(),tol,&contact)?;
    let (p,t) = tool_point(e,&ze)?;
    let uv = read.located.uv(face,p);
    if distance(e.tool.faces()[face].surface.point(uv),p) > tol { return None }
    let zf = vec![ze[0],ze[1],uv[0],uv[1],t];
    Some((ze,zf,x))
}

/// Two neighbouring fans share the trajectory of their common
/// vertex at every instant. Their second branch joins it where the
/// velocity lies in the tangent plane of their shared face. Holding
/// both edge coordinates at the vertex leaves just this scalar root.
fn corner(e: &Eqs,own: Option<Partner>,read: &Smooth,z: &[f64],tol: f64) -> Option<Step> {
    let (Some(Partner::Fan {chain}),Witness::Edge {edge}) = (own,e.w) else { return None };
    let (other,_) = read.of_edge[edge]?;
    if other == chain { return None }
    let here = &read.chains[chain];
    let common = *here.groups.iter().find(|g| read.chains[other].groups.contains(g))?;
    let v = &read.brep.edges()[edge];
    let ends = read.chain_ends(chain);
    let i = (0..2).filter(|&i| v.v.contains(&ends[i]))
        .min_by(|&i,&j| (z[0]-i as f64).abs().total_cmp(&(z[0]-j as f64).abs()))?;
    let u = i as f64;
    let t = v.t[usize::from(v.v[1] == ends[i])];
    let g = |s| read.chain_g(chain,common,u*here.edges.len() as f64,&crate::trajectory::Twist::body(e.path.at(s).ok()?));
    let h = RATE_STEP*(e.roll[1]-e.roll[0]).abs();
    let mut s = z[1];
    for _ in 0..PULLS {
        let r = g(s)?;
        if r.abs() <= 1e-3*tol { break }
        let d = (g(s+h)?-g(s-h)?)/(2.*h);
        if d.abs() < 1e-14 { return None }
        s -= r/d;
        if !(e.roll[0] <= s && s <= e.roll[1]) { return None }
    }
    if g(s)?.abs() > tol { return None }
    let at = vec![u,s,t,s];
    let (r,_,x) = e.read(&at)?;
    if norm([r[0],r[1],r[2]]) > tol { return None }
    Some(Step {w:e.w,z:at,x})
}

/// How far the instant of a wall is past the one of the fan it is cut by, at `z`: on the wall the
/// sheet's own less the edge's, on the fan the face's less the sheet's.
fn apart(e: &Eqs,own: Option<Partner>,z: &[f64]) -> f64 {
    let d = instant(e.w,z)-z[1];
    if matches!(own,Some(Partner::Wall {..})) { -d } else { d }
}

/// **The sheet's point `delta` along the branch leaving a rail at `l`** (`leaving`), and the
/// witness's there: the wall cut by the fan's edge, or the fan by the wall's face; at `0` the point
/// itself. None where the sheet is neither, or the branch is off the chain's edge there.
fn leaves(ctx: (&Smooth,&Trajectory,&Surface),own: Option<Partner>,l: &Leaving,delta: f64) -> Option<Step> {
    let (read,path,sheet) = ctx;
    let ([x,s],p) = if delta == 0. { ([l.x,l.s],l.p) } else { (l.branch(delta),l.point(read,path,delta)?) };
    let t = l.edge_at(read,x)?;
    match own? {
        Partner::Wall {group} if group == l.group => {
            let Surface::Defined(_,d) = sheet else { return None };
            let u = d.of::<crate::family::Sheet>()?.rim_inverse(s+delta,p);
            Some(Step {w:Witness::Edge {edge:l.edge},z:vec![u,s+delta,t,s],x:p})
        }
        Partner::Fan {chain} if chain == l.chain => {
            let y = path.pose(s+delta).ok()?.inverse().point(p);
            let uv = if delta == 0. { l.uv } else { read.brep.faces()[l.face].surface.foot_from(y,l.uv)? };
            let u = x/read.chains[chain].edges.len() as f64;
            Some(Step {w:Witness::Face {face:l.face},z:vec![u,s,uv[0],uv[1],s+delta],x:p})
        }
        _ => None,
    }
}

/// **Where a step from `z` to `zn` comes to a point its cut leaves a rail at** (`leaving`): the
/// nearest of the witness's, where the step ends on the trivial branch there or passes it.
fn met<'l>(e: &Eqs,own: Option<Partner>,read: &Smooth,leaving: &'l [Leaving],z: &[f64],zn: &[f64]) -> Option<(&'l Leaving,Step)> {
    if !trivial(own,e.w,zn,read,e.roll) && apart(e,own,z)*apart(e,own,zn) > 0. { return None }
    let x = e.a.point([zn[0],zn[1]]);
    leaving.iter().filter_map(|l| Some((l,leaves((read,e.path,e.a),own,l,0.).filter(|at| at.w == e.w)?)))
        .min_by(|a,b| distance(a.1.x,x).total_cmp(&distance(b.1.x,x)))
}

/// **Seeds either side of every point the cut of sheet `(k, fi)` leaves a rail at** (`leaving`):
/// the branch a little way along, pulled onto the cut with the two instants held that far apart.
/// No event of the sheet's need be on it: over a roll it can start and end between two others.
fn leaving_seeds(ctx: &Tracing,(k,fi): (usize,usize)) -> Vec<Step> {
    let a = &ctx.candidates[k].faces()[fi].surface;
    let own = (ctx.own)(k,fi);
    let inside = ctx.frame((k,fi)).0;
    let span = (ctx.roll[1]-ctx.roll[0]).abs();
    let mut out = Vec::new();
    for l in &ctx.leaving {
        for delta in [-SEED*span,SEED*span] {
            let Some(st) = leaves((ctx.read,ctx.swept.path,a),own,l,delta) else { continue };
            let eqs = Eqs {tool:ctx.read.brep,path:ctx.swept.path,a,w:st.w,roll:ctx.roll};
            if within(&eqs,&st.z,inside,ctx.read).is_some() { continue }
            let i = instant_at(st.w).expect("a face or an edge swept");
            let pin = |z: &[f64]| {
                let mut row = vec![0.;z.len()];
                (row[i],row[1]) = (1.,-1.);
                vec![((z[i]-z[1])-(st.z[i]-st.z[1]),row)]
            };
            let Some((z,x)) = pull(&eqs,st.z.clone(),ctx.tol,&pin) else {
                if crate::debug() { eprintln!("cuts: ({k}, {fi}) not seeded {delta} past where it leaves its rail at {:?}",l.p) }
                continue
            };
            if within(&eqs,&z,inside,ctx.read).is_some() || !l.takes(ctx.read,ctx.swept.path,delta,x) { continue }
            out.push(Step {w:st.w,z,x});
        }
    }
    out
}

/// How far past the fan's own instant, as a part of the roll, a cut leaving a rail is seeded
/// (`leaving_seeds`): twice what is read as the trivial branch.
const SEED: f64 = 2.*TRIVIAL;

/// How a cut passes onto the next witness (`next`): at once, the point pulled onto the next one's
/// equations where the two are one sheet of the sweep; at their junction, both sets solved at once,
/// where they are two; or, a face posed at an end onto its neighbour across an edge parting one
/// surface, on that edge posed (`on_edge`).
#[derive(Clone,Copy,Debug,PartialEq)]
enum Pass { At,Junction,Edge { edge: usize,t: f64 } }

/// **Where a cut passes from a face posed at an end onto its neighbour on the same surface**: the
/// sheet's point on the edge between them posed there (`A(u, s) = M(end) C(t)`, the edge's
/// equations held at the end's instant), each face's parameters then pulled at that point with the
/// sheet's held. Both faces' equations are one surface's, so the junction of the two
/// (`junction`) is singular all along the meeting: on the tapered worm, the meeting of the flank
/// posed at the start with the flank posed at the end passed from one face to the next 0.065 from
/// where the edge between them crosses it, and its pieces on the two faces never met (#1121).
fn on_edge(e1: &Eqs,z1: &[f64],e2: &Eqs,z2: &[f64],(edge,t): (usize,f64),tol: f64) -> Option<(Vec<f64>,Vec<f64>,V)> {
    let Witness::End {end,..} = e1.w else { return None };
    let along = Eqs {w:Witness::Edge {edge},..*e1};
    let held = |z: &[f64]| { let mut row = vec![0.;z.len()]; row[3] = 1.; vec![(z[3]-end,row)] };
    let (ze,x) = pull(&along,vec![z1[0],z1[1],t,end],tol,&held)?;
    let e = &e1.tool.edges()[edge];
    if ze[2] < e.t[0] || ze[2] > e.t[1] { return None }
    let (u,s) = (ze[0],ze[1]);
    let hold = |z: &[f64]| {
        let mut a = vec![0.;z.len()]; a[0] = 1.;
        let mut b = vec![0.;z.len()]; b[1] = 1.;
        vec![(z[0]-u,a),(z[1]-s,b)]
    };
    let posed = |eqs: &Eqs,z: &[f64]| -> Option<Vec<f64>> {
        let mut start = z.to_vec();
        start[0] = u; start[1] = s;
        Some(pull(eqs,start,tol,&hold)?.0)
    };
    Some((posed(e1,z1)?,posed(e2,z2)?,x))
}

/// **The witness a cut passes onto where it leaves its own** (`why`), with its unknowns there: a
/// face swept, across an edge it is smooth along, onto the face beyond, and across a sharp one onto
/// the edge's fan; past the roll's end onto the face posed there; an edge past the roll onto either
/// of its faces posed there; a face posed at an end onto its neighbour posed there.
fn next(eqs: &Eqs,z: &[f64],why: End,read: &Smooth) -> Vec<(Witness,Vec<f64>,Pass)> {
    let Some((p,sigma)) = tool_point(eqs,z) else { return vec![] };
    let (t,tool) = (eqs.tool,&read.located);
    let group = |f: usize| read.of_face[f].0;
    let chain = |e: usize| read.of_edge[e].map(|c| c.0);
    let end_of = |s: f64| if (s-eqs.roll[0]).abs() <= (s-eqs.roll[1]).abs() { eqs.roll[0] } else { eqs.roll[1] };
    // (the edge of face `h` nearest `p`, its place, and the face beyond it)
    let across = |h: usize| -> Option<(usize,f64,Option<usize>)> {
        let f = &t.faces()[h];
        let (e,(te,_)) = f.loops.iter().flatten().map(|c| (c.edge.index(),tool.nearest(c.edge.raw(),p)))
            .min_by(|a,b| a.1.1.total_cmp(&b.1.1))?;
        let beyond = t.faces().iter().enumerate().find(|(g,face)| *g != h && face.loops.iter().flatten().any(|c| c.edge.index() == e)).map(|(g,_)| g);
        Some((e,te,beyond))
    };
    match (eqs.w,why) {
        (Witness::Face {face},End::Witness) => {
            let Some((e,te,beyond)) = across(face) else { return vec![] };
            match beyond {
                Some(g) if group(g) == group(face) => { let uv = tool.uv(g,p); vec![(Witness::Face {face:g},vec![uv[0],uv[1],sigma],Pass::At)] }
                _ => vec![(Witness::Edge {edge:e},vec![te,sigma],Pass::Junction)],
            }
        }
        (Witness::Face {face},End::Roll) => vec![(Witness::End {face,end:end_of(sigma)},vec![z[2],z[3]],Pass::Junction)],
        (Witness::End {face,..},End::Turn) => vec![(Witness::Face {face},vec![z[2],z[3],sigma],Pass::Junction)],
        (Witness::Edge {edge},End::Turn) => read.sides[edge].into_iter().flatten().map(|face| {
            let uv = tool.uv(face,p);
            (Witness::Face {face},vec![uv[0],uv[1],sigma],Pass::Junction)
        }).collect(),
        (Witness::Edge {edge},End::Roll) => t.faces().iter().enumerate().filter(|(_,f)| f.loops.iter().flatten().any(|c| c.edge.index() == edge))
            .map(|(g,_)| { let uv = tool.uv(g,p); (Witness::End {face:g,end:end_of(sigma)},vec![uv[0],uv[1]],Pass::Junction) }).collect(),
        // (a face posed at an end onto its neighbour posed there: across an edge parting one
        // surface, on that edge posed — the two faces' equations are one surface's, and Newton on
        // both at once stops anywhere along the meeting, #1121)
        (Witness::End {face,end},End::Witness) => {
            let Some((e,te,Some(g))) = across(face) else { return vec![] };
            let uv = tool.uv(g,p);
            let pass = if group(g) == group(face) { Pass::Edge {edge:e,t:te} } else { Pass::Junction };
            vec![(Witness::End {face:g,end},vec![uv[0],uv[1]],pass)]
        }
        // (an edge past its end: onto the edges at its vertex, the next of its chain at once and
        // another chain's at their junction)
        (Witness::Edge {edge},End::Witness) => {
            let e = &t.edges()[edge];
            let v = if (z[2]-e.t[0]).abs() <= (z[2]-e.t[1]).abs() { e.v[0] } else { e.v[1] };
            t.edges().iter().enumerate().filter(|&(k,o)| k != edge && o.v.contains(&v) && chain(k).is_some()).filter_map(|(k,o)| {
                let at = if o.v[0] == v { o.t[0] } else { o.t[1] };
                Some((Witness::Edge {edge:k},vec![at,sigma],if chain(k) == chain(edge) { Pass::At } else { Pass::Junction }))
            }).collect()
        }
        _ => vec![],
    }
}

/// How near its own instant, as a part of the roll, a sheet's meeting with its own carrier is the
/// trivial one (each point of the sheet on it there).
pub(crate) const TRIVIAL: f64 = 1e-3;

/// The most witnesses one way along a cut passes onto.
const MOST_SWITCHES: usize = 16;

/// **A cut traced from its point `z0` both ways** (`Step`s): each step along the tangent by a
/// length in space, pulled back by Newton, shortened where it will not come back or the tangent
/// turns past a tenth of a radian, grown where it comes back at once. Where it leaves its
/// witness's face, edge or the roll it passes onto the next witness (`next`), at their junction
/// where the two are different sheets of the sweep; it ends where it leaves the sheet's
/// parameters, where no next witness takes it on, or where it comes back to its start.
fn traced(base: &Eqs,z0: Vec<f64>,inside: [Uv;2],read: &Smooth,own: Option<Partner>,leaving: &[Leaving],tol: f64,size: f64)
    -> (Vec<Step>,bool,[End;2]) {
    let longest = size/64.;
    let shortest = 1e-6*size;
    let none = |_: &[f64]| Vec::new();
    let mut ways: Vec<Vec<Step>> = Vec::new();
    let mut closed = false;
    let mut ends = [End::Count;2];
    for way in [1.,-1.] {
        let side = if way > 0. { 1 } else { 0 };
        let mut eqs = Eqs {w:base.w,..*base};
        let mut steps = vec![Step {w:eqs.w,z:z0.clone(),x:eqs.a.point([z0[0],z0[1]])}];
        let mut h = longest/8.;
        let mut heading: Option<V> = None;
        // (the way taken in the unknowns on the witness in hand, and the most the point has moved
        // in space per unit of them: past a cusp of the cut on the sheet, where its point turns
        // back while the meeting runs on, the way is kept in the unknowns)
        let mut went: Option<Vec<f64>> = None;
        let mut most_along = 0f64;
        let mut switches = 0;
        let mut fresh = false;
        while steps.len() < MOST_POINTS {
            let z = steps.last().unwrap().z.clone();
            let Some((_,j,_)) = eqs.read(&z) else { ends[side] = End::Read; break };
            let Some(mut t) = tangent(&j) else { ends[side] = End::Read; break };
            let (_,xu,xs1) = eqs.a.d1([z[0],z[1]]);
            let mut ahead = add(scale(xu,t[0]),scale(xs1,t[1]));
            let flip = match (&went,heading) { (Some(g),_) => dot_n(&t,g) < 0.,(None,Some(d)) => dot(ahead,d) < 0.,(None,None) => way < 0. };
            if flip { t.iter_mut().for_each(|v| *v = -*v); ahead = scale(ahead,-1.) }
            most_along = most_along.max(norm(ahead));
            let along = norm(ahead).max(CUSP*most_along);
            if !(along > 0.) { ends[side] = End::Read; break }
            let last_x = steps.last().unwrap().x;
            let step = |t: &[f64],h: &mut f64| -> Option<(Vec<f64>,V)> {
                while *h >= shortest {
                    let guess: Vec<f64> = z.iter().zip(t).map(|(a,b)| a+b*(*h)/along).collect();
                    // (held to the hyperplane square to the way through the guess: the least step
                    // alone slides along a meeting ill held in its own direction, back over the
                    // way come)
                    let square = |zz: &[f64]| vec![(zz.iter().zip(&guess).zip(t).map(|((a,g),d)| (a-g)*d).sum::<f64>(),t.to_vec())];
                    if let Some((zn,xn)) = pull(&eqs,guess.clone(),tol,&square) {
                        let turn = eqs.read(&zn).and_then(|(_,jn,_)| tangent(&jn)).map_or(0.,|tn| dot_n(&tn,t).abs());
                        let on = zn.iter().zip(&z).zip(t).map(|((a,b),d)| (a-b)*d).sum::<f64>() > 0.;
                        if turn > 0.995 && on && distance(xn,last_x) < 2.*(*h) { return Some((zn,xn)) }
                    }
                    *h *= 0.5;
                }
                None
            };
            // (else by the signed distance from the witness: the way square to its gradient, each
            // point pulled along it held square to the way — a meeting all but tangent, where the
            // whole system's tangent turns with its rounding and its Newton creeps)
            let toward = heading.unwrap_or(ahead);
            let step_reduced = |h: &mut f64| -> Option<(Vec<f64>,V)> {
                let (way,speed) = reduced_way(&eqs,&z,toward)?;
                let (_,xu,xs) = eqs.a.d1([z[0],z[1]]);
                let ahead = crate::util::space::normalised(add(scale(xu,way[0]),scale(xs,way[1])))?;
                while *h >= shortest {
                    let q = [z[0]+way[0]*(*h)/speed,z[1]+way[1]*(*h)/speed];
                    let mut guess = z.clone();
                    guess[0] = q[0]; guess[1] = q[1];
                    if let Some((zn,xn)) = pull_reduced(&eqs,&guess,tol,Some((q,way))) {
                        let on = (zn[0]-z[0])*way[0]+(zn[1]-z[1])*way[1] > 0.;
                        let turn = reduced_way(&eqs,&zn,ahead).map_or(0.,|(w,_)| {
                            let (_,yu,ys) = eqs.a.d1([zn[0],zn[1]]);
                            crate::util::space::normalised(add(scale(yu,w[0]),scale(ys,w[1]))).map_or(0.,|a| dot(a,ahead))
                        });
                        if turn > 0.995 && on && distance(xn,last_x) < 2.*(*h) { return Some((zn,xn)) }
                    }
                    *h *= 0.5;
                }
                None
            };
            let h0 = h;
            let mut stepped = step(&t,&mut h);
            let mut by_distance = false;
            if stepped.is_none() {
                h = h0;
                stepped = step_reduced(&mut h);
                by_distance = stepped.is_some();
            }
            // (just past a junction, the way that stays on the new witness: the other way along
            // its sheet's meeting runs back over the old one's)
            if fresh {
                fresh = false;
                if stepped.as_ref().is_none_or(|(zn,_)| within(&eqs,zn,inside,read).is_some_and(|w| w != End::Sheet)) {
                    let back: Vec<f64> = t.iter().map(|v| -v).collect();
                    let mut hb = longest/8.;
                    if let Some(found) = step(&back,&mut hb).filter(|(zn,_)| within(&eqs,zn,inside,read).is_none()) {
                        stepped = Some(found); ahead = scale(ahead,-1.); h = hb; t = back;
                    } else if stepped.is_some() { ends[side] = End::Witness; break }
                }
            }
            // (a cut running into the rim of a sheet on a face it is carried from ends where it
            // leaves that rim, landed there exactly)
            let land = |steps: &mut Vec<Step>,z: &[f64]| if let Some(rim) = carried_end(own,eqs.w,z,read,eqs.roll) {
                if let Some((zl,xl)) = landed_from(&eqs,steps,z,rim,own,read,tol) { steps.push(Step {w:eqs.w,z:zl,x:xl}) }
            };
            if stepped.is_none() && crate::debug() {
                let mut hh = longest/8.;
                let sing = |z: &[f64]| -> f64 {
                    let Some((_,j,_)) = eqs.read(z) else { return f64::NAN };
                    let n = j[0].len();
                    let raw: f64 = (0..n).map(|i| {
                        let minor: Vec<Vec<f64>> = j.iter().map(|row| row.iter().enumerate().filter(|&(k,_)| k != i).map(|(_,&v)| v).collect()).collect();
                        det(minor).powi(2)
                    }).sum::<f64>().sqrt();
                    raw/j.iter().map(|r| r.iter().map(|v| v*v).sum::<f64>().sqrt()).product::<f64>()
                };
                let rows = eqs.read(&z).map(|x| x.1);
                let mut lines = format!("cuts: no step on {:?} from {z:?}, tangent {t:?}, along {along:e}, conditioning {:e}, rows {rows:?}\n",eqs.w,sing(&z));
                while hh >= shortest {
                    let guess: Vec<f64> = z.iter().zip(&t).map(|(a,b)| a+b*hh/along).collect();
                    let square = |zz: &[f64]| vec![(zz.iter().zip(&guess).zip(&t).map(|((a,g),d)| (a-g)*d).sum::<f64>(),t.to_vec())];
                    let got = pull(&eqs,guess.clone(),tol,&square);
                    let r0 = eqs.read(&guess).map(|x| x.0);
                    match got {
                        None => lines += &format!("cuts:   h {hh:e}: no pull (residual at guess {r0:?})\n"),
                        Some((zn,xn)) => {
                            let turn = eqs.read(&zn).and_then(|(_,jn,_)| tangent(&jn)).map_or(0.,|tn| dot_n(&tn,&t).abs());
                            let on = zn.iter().zip(&z).zip(&t).map(|((a,b),d)| (a-b)*d).sum::<f64>();
                            lines += &format!("cuts:   h {hh:e}: turn {turn:.6} on {on:e} moved {:e} conditioning {:e}\n",distance(xn,last_x),sing(&zn));
                        }
                    }
                    hh *= 0.25;
                }
                eprint!("{lines}");
            }
            let Some((zn,xn)) = stepped else {
                // (a meeting with itself runs into the sheet's fold, where a step finds no way on)
                let near = trivial(own,eqs.w,&z,read,eqs.roll);
                if near { land(&mut steps,&z) }
                ends[side] = if near { End::Fold } else { End::Step };
                break
            };
            // (the wall's cut by its own fan, coming to where it leaves their rail, ends there:
            // seen where the step reaches its own instant or passes it, from no farther than the
            // branch's leading terms hold, the step shortened till they do)
            if let Some((l,at)) = met(&eqs,own,read,leaving,&z,&zn).filter(|(_,at)| distance(at.x,last_x) <= 4.*h) {
                if l.takes(read,eqs.path,apart(&eqs,own,&z),last_x) {
                    steps.push(at);
                    ends[side] = End::Fold;
                    break
                }
                if h > SHORTER*shortest { h *= 0.25; continue }
            }
            // (a step across the end at once, its band all within one step, lands too)
            let across = carried(own,eqs.w,read,eqs.roll).filter(|&(end,i,_)| (z[i]-end)*(zn[i]-end) <= 0.);
            if let Some(rim) = across {
                if let Some((zl,xl)) = landed_from(&eqs,&steps,&z,rim,own,read,tol) { steps.push(Step {w:eqs.w,z:zl,x:xl}) }
                ends[side] = End::Fold;
                break
            }
            if trivial(own,eqs.w,&zn,read,eqs.roll) {
                if let Some(at) = corner(&eqs,own,read,&zn,tol).filter(|p| distance(p.x,last_x) <= 2.*h+tol) {
                    steps.push(at)
                } else { land(&mut steps,&zn) }
                ends[side] = End::Fold;
                break
            }
            heading = Some(ahead);
            if let Some(why) = within(&eqs,&zn,inside,read) {
                // (a cut leaving the sheet's parameters is landed on their bound, held there: the
                // bound stands past the sheet's edges, so the cut crosses them, and no gap a step
                // long is left between its last point and the edge it runs to)
                if why == End::Sheet {
                    // When both fans run out at the same vertex, the
                    // padded bound can be beyond the partner edge too.
                    // Land on the common rail while both images exist.
                    if let Some(at) = corner(&eqs,own,read,&zn,tol).filter(|p|
                        (zn[0]-p.z[0])*(z[0]-p.z[0]) <= 0. && distance(p.x,last_x) <= 2.*h+tol) {
                        steps.push(at);
                        ends[side] = End::Fold;
                        break
                    }
                    if let Some(at) = bound_landed(&eqs,&z,&zn,inside,tol) { steps.push(at) }
                }
                if why == End::Sheet || switches >= MOST_SWITCHES { ends[side] = why; break }
                // (onto the next witness: at once where it is the same sheet, else at the junction)
                let mut passed = false;
                let mut folded = false;
                let mut retry = false;
                let mut ended: Option<Step> = None;
                for (w2,wz,pass) in next(&eqs,&zn,why,read) {
                    let same = pass == Pass::At;
                    let e2 = Eqs {w:w2,..*base};
                    let mut z2 = vec![zn[0],zn[1]];
                    z2.extend(wz);
                    if trivial(own,w2,&z2,read,eqs.roll) {
                        // (a face posed at an end, its cut by a swept witness run to that end: the
                        // witness there is another face of the same pose, which meets this one only
                        // on their shared edge — the cut ends there, landed at the end's instant, not
                        // a step short of it, #1121)
                        let posed = matches!((own,w2),(Some(Partner::Pose {..}),Witness::End {..}));
                        if why == End::Roll && posed && ended.is_none() {
                            if let Some((za,_,xj)) = at_end(&eqs,&zn,&e2,&z2,tol) { ended = Some(Step {w:eqs.w,z:za,x:xj}) }
                        }
                        continue
                    }
                    // (a junction on the rim of a sheet on a face it is carried from — the trivial
                    // branch there, which the cut reaches where it leaves it — is not the cut's: the
                    // cut is landed on that rim from the next witness instead)
                    let onto_rim = |zb: &[f64]| carried_end(own,w2,zb,read,eqs.roll).is_some();
                    if let Some(rim) = carried(own,w2,read,eqs.roll) {
                        let reached = match (why,pass) {
                            (End::Roll | End::Turn,_) => at_end(&eqs,&zn,&e2,&z2,tol).map(|(_,zb,_)| zb),
                            (_,Pass::At) => pull(&e2,z2.clone(),tol,&none).map(|(zb,_)| zb),
                            (_,Pass::Edge {edge,t}) => on_edge(&eqs,&zn,&e2,&z2,(edge,t),tol).map(|(_,zb,_)| zb),
                            _ => junction(&eqs,&zn,&e2,&z2,tol).map(|(_,zb,_)| zb),
                        };
                        if reached.as_deref().is_some_and(onto_rim) {
                            // (first the step again, shorter: one passing the witness's end beside the
                            // rim seeds the junction nearer the rim's branch than the cut's)
                            if h > SHORTER*shortest { h *= 0.25; retry = true; break }
                            if let Some((zl,xl)) = landed(&e2,&z2,rim,tol) { steps.push(Step {w:w2,z:zl,x:xl}) }
                            folded = true;
                            break
                        }
                    }
                    if let (Witness::Edge {..},Witness::Face {face}) = (eqs.w,w2) {
                        let (Some(a),Some(b)) = (edge_rate(&eqs,&z,read,face),edge_rate(&eqs,&zn,read,face)) else { continue };
                        if a*b > 0. { continue }
                        let Some((za,zb,xj)) = at_rail(&eqs,&zn,read,face,tol) else { continue };
                        steps.push(Step {w:eqs.w,z:za,x:xj});
                        steps.push(Step {w:w2,z:zb,x:xj});
                    } else if let (Witness::Face {face},Witness::Edge {..}) = (eqs.w,w2) {
                        let Some((zb,za,xj)) = at_rail(&e2,&z2,read,face,tol) else { continue };
                        steps.push(Step {w:eqs.w,z:za,x:xj});
                        steps.push(Step {w:w2,z:zb,x:xj});
                    } else if matches!(why,End::Roll | End::Turn) {
                        let Some((za,zb,xj)) = at_end(&eqs,&zn,&e2,&z2,tol) else { continue };
                        steps.push(Step {w:eqs.w,z:za,x:xj});
                        steps.push(Step {w:w2,z:zb,x:xj});
                    } else if same {
                        let Some((z2,x2)) = pull(&e2,z2,tol,&none) else { continue };
                        steps.push(Step {w:w2,z:z2,x:x2});
                    } else if let Pass::Edge {edge,t} = pass {
                        let Some((za,zb,xj)) = on_edge(&eqs,&zn,&e2,&z2,(edge,t),tol) else { continue };
                        steps.push(Step {w:eqs.w,z:za,x:xj});
                        steps.push(Step {w:w2,z:zb,x:xj});
                    } else {
                        let Some((za,zb,xj)) = junction(&eqs,&zn,&e2,&z2,tol) else { continue };
                        steps.push(Step {w:eqs.w,z:za,x:xj});
                        steps.push(Step {w:w2,z:zb,x:xj});
                    }
                    eqs = e2;
                    went = None;
                    passed = true;
                    fresh = !same;
                    switches += 1;
                    h = longest/8.;
                    break
                }
                if retry { continue }
                if folded { ends[side] = End::Fold; break }
                if !passed {
                    if let Some(at) = ended { steps.push(at) }
                    ends[side] = why; break
                }
                continue
            }
            // (back where it began, round a closed cut)
            if way > 0. && steps.len() > 3 && distance(xn,steps[0].x) < 0.75*h {
                closed = true; ends = [End::Closed;2];
                let first = steps[0].clone();
                steps.push(first);
                break
            }
            if by_distance { heading = Some(sub(xn,last_x)) }
            steps.push(Step {w:eqs.w,z:zn,x:xn});
            went = if by_distance { None } else { Some(t) };
            h = (h*1.5).min(longest);
        }
        ways.push(steps);
        if closed { break }
    }
    let mut steps = ways.remove(0);
    if let Some(mut back) = ways.pop() {
        back.reverse();
        back.pop();
        back.extend(steps);
        steps = back;
    }
    if !closed { cornered(base,own,read,&mut steps,&mut ends,tol) }
    (steps,closed,ends)
}

/// **A cut of two fans held to the corner they share** (#1121, `corner`): the trace's box is wider
/// than the sheet, and one run past the corner by less than that margin, or seeded there, crossed
/// the rails that meet at the corner again beside it (4e-4 past, on the tapered worm from 1.3 to
/// 3.3). What of it lies past the fan's own end is dropped, and it ends at the corner.
fn cornered(base: &Eqs,own: Option<Partner>,read: &Smooth,steps: &mut Vec<Step>,ends: &mut [End;2],tol: f64) {
    if !matches!(own,Some(Partner::Fan {..})) { return }
    let on = |s: &Step| (0. ..=1.).contains(&s.z[0]);
    for side in 0..2 {
        if side == 1 { steps.reverse() }
        if let Some(i) = steps.iter().position(on).filter(|&i| i > 0) {
            let (out,first) = (&steps[i-1],&steps[i]);
            let at = corner(&Eqs {w:first.w,..*base},own,read,&out.z,tol)
                .filter(|at| out.w == first.w && distance(at.x,out.x).max(distance(at.x,first.x)) <= distance(out.x,first.x)+tol);
            if let Some(at) = at {
                steps.splice(..i,[at]);
                ends[side] = End::Fold;
            }
        }
        if side == 1 { steps.reverse() }
    }
}

/// **A cut's step across the sheet's parameters' bound landed on it** (`traced`): the
/// unknown that crossed first along the step from `z` to `zn` held at the bound it crossed, the
/// rest pulled from the step's point there. None where that point does not settle within the
/// witness's own bounds.
fn bound_landed(eqs: &Eqs,z: &[f64],zn: &[f64],inside: [Uv;2],tol: f64) -> Option<Step> {
    let [lo,hi] = inside;
    // (the first of the two crossed along the step, and where)
    let (k,bound,f) = (0..2).filter_map(|k| {
        let bound = if zn[k] < lo[k] { lo[k] } else if zn[k] > hi[k] { hi[k] } else { return None };
        let d = zn[k]-z[k];
        (d != 0.).then(|| (k,bound,((bound-z[k])/d).clamp(0.,1.)))
    }).min_by(|a,b| a.2.total_cmp(&b.2))?;
    let start: Vec<f64> = z.iter().zip(zn).map(|(a,b)| a+(b-a)*f).collect();
    let held = |zz: &[f64]| { let mut row = vec![0.;zz.len()]; row[k] = 1.; vec![(zz[k]-bound,row)] };
    let (zl,xl) = pull(eqs,start,tol,&held)?;
    // (still on the witness, the roll and the other parameter)
    let other = 1-k;
    if zl[other] < lo[other] || zl[other] > hi[other] { return None }
    let r0 = eqs.roll[0].min(eqs.roll[1]);
    let r1 = eqs.roll[0].max(eqs.roll[1]);
    if let Some(i) = instant_at(eqs.w) { if zl[i] < r0 || zl[i] > r1 { return None } }
    Some(Step {w:eqs.w,z:zl,x:xl})
}

/// The sheet of the sweep a witness's cut meets.
fn partner(w: Witness,read: &Smooth,roll: [f64;2]) -> Partner {
    match w {
        Witness::Face {face} => Partner::Wall {group:read.of_face[face].0},
        // (an edge's witness is a sharp one's: `witness_of` reads a smooth one as its face)
        Witness::Edge {edge} => Partner::Fan {chain:read.of_edge[edge].map_or(usize::MAX,|c| c.0)},
        Witness::End {face,end} => Partner::Pose {end:usize::from(end != roll[0]),face},
    }
}

/// Whether the witness `w` at `z` is the sheet's trivial meeting with itself (`cuts`' `own`): a
/// face of the tool posed at its own end (the tool's faces meet only on its own edges), its own
/// carrier or one beside it (`beside`) at its own instant, or a face it is carried from posed at an
/// end it stands at (`carried_end`).
fn trivial(own: Option<Partner>,w: Witness,z: &[f64],read: &Smooth,roll: [f64;2]) -> bool {
    let span = (roll[1]-roll[0]).abs();
    carried_end(own,w,z,read,roll).is_some() || match (own,partner(w,read,roll)) {
        // (faces of one solid posed once meet only on its own edges, whatever their groups)
        (Some(Partner::Pose {end,..}),Partner::Pose {end:e2,..}) => end == e2,
        (Some(m),key) => (m == key || beside(m,key,read)) && (instant(w,z)-z[1]).abs() <= TRIVIAL*span,
        _ => false,
    }
}

/// **Whether a wall's meeting with itself is one contact read twice** (#1121): the tool's face
/// stands within `tol` of the point at its own instant, at the witness's, and all the way between
/// them. Two contacts of one group are two only where the tool leaves the point between them: about
/// a contact the distance is `bδ²/2`, so along a wall whose `F″` is small a second instant holds
/// both equations to the tolerance at any gap up to `(tol/b)^½`, a `TRIVIAL` part of the roll or
/// not.
fn one_contact(e: &Eqs,st: &Step,read: &Smooth,tol: f64) -> bool {
    let Witness::Face {face} = st.w else { return false };
    let (s,t) = (st.z[1],instant(st.w,&st.z));
    [0.25,0.5,0.75].iter().all(|&f| {
        let Ok(pose) = e.path.pose(s+(t-s)*f) else { return false };
        let q = pose.inverse().point(st.x);
        distance(q,e.tool.faces()[face].surface.point(read.located.uv(face,q))) <= tol
    })
}

/// Whether two sheets are carried from features of the tool side by side — a group and a chain
/// bounding it, two chains sharing a vertex — so at one instant they share a curve the strip road
/// gives by construction (a rail, a fan's corner), their trivial meeting.
fn beside(m: Partner,key: Partner,read: &Smooth) -> bool {
    let bounds = |c: usize,g: usize| read.chains.get(c).is_some_and(|ch| ch.groups.contains(&g));
    match (m,key) {
        (Partner::Wall {group},Partner::Fan {chain}) | (Partner::Fan {chain},Partner::Wall {group}) => bounds(chain,group),
        (Partner::Fan {chain:a},Partner::Fan {chain:b}) => a != b && a < read.chains.len() && b < read.chains.len() && {
            let (x,y) = (read.chain_ends(a),read.chain_ends(b));
            x.iter().any(|v| y.contains(v))
        },
        _ => false,
    }
}

/// **A sheet against what it is carried from, posed at an end of the roll** (`trivial`): a wall
/// or a fan against a face of the wall's group or bounded by the fan's chain posed at that end, its
/// own instant `z[1]` within `TRIVIAL` of it; or a face posed at an end against a face of its group
/// or a sharp edge bounding it, the witness's instant within `TRIVIAL` of that end. There the two
/// lie on one another all along a rim (the wall's contact, the chain, the posed face's own edge
/// carried), a branch of their meeting every cut beside it runs into; a cut leaves that branch only
/// where the posed face's normal is square to the rate of the point carried (`landed`). The end,
/// which unknown holds the instant, and whether the face posed is the sheet itself.
fn carried_end(own: Option<Partner>,w: Witness,z: &[f64],read: &Smooth,roll: [f64;2]) -> Option<(f64,usize,bool)> {
    let span = (roll[1]-roll[0]).abs();
    carried(own,w,read,roll).filter(|&(end,i,_)| (z[i]-end).abs() <= TRIVIAL*span)
}

/// Whether the sheet is carried from what witness `w` is, posed at an end (`carried_end`, its
/// instant anywhere): the end, which unknown holds the instant, and whether the face posed is the
/// sheet itself.
fn carried(own: Option<Partner>,w: Witness,read: &Smooth,roll: [f64;2]) -> Option<(f64,usize,bool)> {
    let bounds = |chain: usize,group: usize| read.chains.get(chain).is_some_and(|c| c.groups.contains(&group));
    let (end,i,sheet) = match (own?,w) {
        (Partner::Wall {group},Witness::End {face,end}) if read.of_face[face].0 == group => (end,1,false),
        (Partner::Fan {chain},Witness::End {face,end}) if bounds(chain,read.of_face[face].0) => (end,1,false),
        (Partner::Pose {end,face},Witness::Face {face:f}) if read.of_face[f].0 == read.of_face[face].0 => (roll[end.min(1)],4,true),
        (Partner::Pose {end,face},Witness::Edge {edge}) if read.of_edge[edge].is_some_and(|(c,_)| bounds(c,read.of_face[face].0)) => (roll[end.min(1)],3,true),
        _ => return None,
    };
    Some((end,i,sheet))
}

/// **Whether the rim a sheet shares with what witness `w` is, posed at an end, is the contact
/// itself** (`carried`): a wall against a face of its own group posed at the end, or a face posed
/// at an end against its own group swept. There the posed face's normal is square to the rate of
/// the point carried all along the rim — the rim is where it is — so that condition (`landed`) holds
/// the cut nowhere along it; the cut's own branch crosses the rim's at an instant of its own,
/// passing the end at a slant in the rim's parameter and the instant (#1121).
fn contact_rim(own: Option<Partner>,w: Witness,read: &Smooth) -> bool {
    match (own,w) {
        (Some(Partner::Wall {group}),Witness::End {face,..}) => read.of_face[face].0 == group,
        (Some(Partner::Pose {face,..}),Witness::Face {face:f}) => read.of_face[f].0 == read.of_face[face].0,
        _ => false,
    }
}

/// **A cut landed on the rim it runs into** (`carried_end`), from its point at `z` and the steps
/// it took to it: where the rim is the contact itself (`contact_rim`) the branch followed to the end
/// (`landed_on_contact`), else where the posed face's normal is square to the rate (`landed`).
fn landed_from(eqs: &Eqs,steps: &[Step],z: &[f64],rim: (f64,usize,bool),own: Option<Partner>,read: &Smooth,tol: f64)
    -> Option<(Vec<f64>,V)> {
    if contact_rim(own,eqs.w,read) {
        let prev = steps.iter().rev().find(|s| s.w == eqs.w && s.z.as_slice() != z);
        if let Some(found) = prev.and_then(|p| landed_on_contact(eqs,&p.z,z,rim,tol)) { return Some(found) }
    }
    landed(eqs,z,rim,tol)
}

/// **A cut landed on a rim that is the contact itself** (`contact_rim`), from two of its points `a`
/// and `b` on its branch: the branch followed toward the end, its instant `z[i]` halved toward it
/// while it is more than `TRIVIAL` of the roll off it (each point pulled with the instant held,
/// from the line through the last two), then the line through the last two carried to the end;
/// and from there along the rim, the instant held at the end and the sheet's parameter the branch
/// moves most in stepped by the secant, to **where the point's distance from the face has no second
/// rate** (`second_rate`): a point `δ` of the roll from its own instant stands `F″δ²/2 + F‴δ³/6`
/// off the face posed at the end, nought at the rim twice over and once more at `δ = −3F″/F‴`, so
/// the branch meets the rim where `F″` is nought, which is the wall's fold — the end of the fold's
/// own rail (the tapered worm's landed by the line alone up to 9e-5 of the rim off it, the fold and
/// the cut left crossing at no vertex, #1121). Where the secant does not settle, the line's point.
fn landed_on_contact(eqs: &Eqs,a: &[f64],b: &[f64],(end,i,_): (f64,usize,bool),tol: f64) -> Option<(Vec<f64>,V)> {
    let span = (eqs.roll[1]-eqs.roll[0]).abs();
    let toward = |a: &[f64],b: &[f64],at: f64| -> Option<Vec<f64>> {
        let d = b[i]-a[i];
        if !(d.abs() > 0.) { return None }
        let f = (at-b[i])/d;
        Some(b.iter().zip(a).map(|(y,x)| y+(y-x)*f).collect())
    };
    let held = |k: usize,at: f64| move |z: &[f64]| -> (f64,Vec<f64>) {
        let mut row = vec![0.;z.len()];
        row[k] = 1.;
        (z[k]-at,row)
    };
    let came = eqs.a.point([b[0],b[1]]);
    let (mut a,mut b) = (a.to_vec(),b.to_vec());
    if !((b[i]-end).abs() < (a[i]-end).abs()) { return None }
    while (b[i]-end).abs() > TRIVIAL*span {
        let at = end+0.5*(b[i]-end);
        let Some(guess) = toward(&a,&b,at) else { break };
        let pin = held(i,at);
        let Some((zn,_)) = pull(eqs,guess,tol,&|z: &[f64]| vec![pin(z)]) else { break };
        a = std::mem::replace(&mut b,zn);
    }
    let guess = toward(&a,&b,end)?;
    let k = [0usize,1].into_iter().filter(|&k| k != i).max_by(|&x,&y| (b[x]-a[x]).abs().total_cmp(&(b[y]-a[y]).abs()))?;
    let pi = held(i,end);
    let at = |c: f64,from: &[f64]| -> Option<(Vec<f64>,V)> {
        let pk = held(k,c);
        let mut from = from.to_vec();
        from[k] = c;
        pull(eqs,from,tol,&|z: &[f64]| vec![pi(z),pk(z)]).filter(|(z,_)| (z[i]-end).abs() <= tol)
    };
    let (z0,x0) = at(guess[k],&guess)?;
    // (the secant from there, each trial no farther from the line's point than the trace's own was:
    // beside the end the face posed there stands within the tolerance of the sheet either side of the
    // branch, and the points halved toward it say no more where along the rim it goes)
    let far = distance(came,x0)+tol;
    let fold = || -> Option<(Vec<f64>,V)> {
        let read = |z: &[f64],x: V| second_rate(eqs,z,x,end);
        let (mut c0,mut h0) = (z0[k],read(&z0,x0)?);
        let mut c1 = c0+0.125*(c0-b[k]);
        if c1 == c0 { return None }
        let (mut zl,mut xl) = at(c1,&z0)?;
        let mut h1 = read(&zl,xl)?;
        for _ in 0..30 {
            if h1 == h0 { return None }
            let c2 = c1-h1*(c1-c0)/(h1-h0);
            let (z2,x2) = at(c2,&zl)?;
            if distance(x2,x0) > far { return None }
            let moved = distance(x2,xl);
            (c0,h0,c1,h1) = (c1,h1,c2,read(&z2,x2)?);
            (zl,xl) = (z2,x2);
            if moved <= 0.1*tol { return Some((zl,xl)) }
        }
        None
    };
    Some(fold().unwrap_or((z0,x0)))
}

/// The second rate, along the roll at `end`, of the distance of the sheet's point `x` (held in
/// space) from the witness's face: its first rate, the face's normal at the point's foot against
/// the point's velocity in the tool's frame, differenced either side of the end, the foot moved by
/// that velocity on the face's own partials (a foot past the face's edge, on its neighbour's part of
/// one surface, is not brought back to it).
fn second_rate(eqs: &Eqs,z: &[f64],x: V,end: f64) -> Option<f64> {
    let (Witness::Face {face} | Witness::End {face,..}) = eqs.w else { return None };
    let surface = &eqs.tool.faces()[face].surface;
    let h = RATE_STEP*(eqs.roll[1]-eqs.roll[0]).abs();
    let (_,pa,pb) = surface.d1([z[2],z[3]]);
    let d = crate::geom::solved(pa,pb,eqs.motion(end)?.velocity(x));
    let rate = |h: f64| -> Option<f64> {
        Some(dot(surface.normal([z[2]+h*d[0],z[3]+h*d[1]])?,eqs.motion(end+h)?.velocity(x)))
    };
    Some((rate(h)?-rate(-h)?)/(2.*h))
}

/// **A cut landed where it leaves a rim it shares with what it is carried from** (`carried_end`):
/// from `z`, the instant `z[i]` held at the end and the posed face's normal (the witness's face, or
/// the sheet itself where it is the face posed) held square to the rate of the sheet's point in
/// the tool's frame there — the one place the cut's own branch meets the rim's, a junction the
/// wall's rail and rim reach by construction. None where the pull does not settle.
fn landed(eqs: &Eqs,z: &[f64],(end,i,sheet): (f64,usize,bool),tol: f64) -> Option<(Vec<f64>,V)> {
    let span = (eqs.roll[1]-eqs.roll[0]).abs();
    let m = eqs.motion(end)?;
    let square = |z: &[f64]| -> Option<f64> {
        let (x,xu,xs) = eqs.a.d1([z[0],z[1]]);
        let rate = m.velocity(x);
        let n = if sheet { crate::util::space::normalised(m.vector(crate::util::space::cross(xu,xs)))? } else {
            let Witness::End {face,..} = eqs.w else { return None };
            eqs.tool.faces()[face].surface.normal([z[2],z[3]])?
        };
        Some(dot(n,rate))
    };
    let pins = |z: &[f64]| -> Vec<(f64,Vec<f64>)> {
        let mut held = vec![0.;z.len()];
        held[i] = 1.;
        let mut out = vec![(z[i]-end,held)];
        // (the rate's row by central differences, each unknown by its own step)
        let Some(here) = square(z) else { return out };
        let mut row = vec![0.;z.len()];
        for k in 0..z.len() {
            let d = STEP*if k == i { span } else { 1.+z[k].abs() };
            let (mut a,mut b) = (z.to_vec(),z.to_vec());
            a[k] += d; b[k] -= d;
            if let (Some(fa),Some(fb)) = (square(&a),square(&b)) { row[k] = (fa-fb)/(2.*d) }
        }
        out.push((here,row));
        out
    };
    let mut start = z.to_vec();
    start[i] = end;
    let (zl,xl) = pull(eqs,start,tol,&pins)?;
    (square(&zl)?.abs() <= tol && (zl[i]-end).abs() <= tol).then_some((zl,xl))
}

/// **How far a point stands off a cut's meeting** (`laid`): from the cut's point at `z`, the
/// farther of `q`'s distances from the sheet and from the witness posed at `z`'s instant (a face's
/// surface, or a sharp edge's fan there), each read at the foot one Gauss–Newton step from `z`'s
/// parameters, the surface evaluated there. An edge within the tolerance of both surfaces is what
/// the tolerance asks of it; a meeting all but tangent places its points along the common tangent
/// plane only to its equations' rounding over the sine between the two, which no curve laid through
/// them can follow, and need not.
fn off_meeting(eqs: &Eqs,z: &[f64],q: V) -> Option<f64> {
    let (x,xu,xs) = eqs.a.d1([z[0],z[1]]);
    let d = crate::geom::solved(xu,xs,sub(q,x));
    let on_sheet = distance(eqs.a.point([z[0]+d[0],z[1]+d[1]]),q);
    let partner = match eqs.w {
        Witness::Face {face} | Witness::End {face,..} => {
            let sigma = match eqs.w { Witness::End {end,..} => end,_ => z[4] };
            let f = &eqs.tool.faces()[face];
            let y = eqs.pose(sigma)?.point(q);
            let (p,pa,pb) = f.surface.d1([z[2],z[3]]);
            let d = crate::geom::solved(pa,pb,sub(y,p));
            distance(f.surface.point([z[2]+d[0],z[3]+d[1]]),y)
        }
        Witness::Edge {edge} => {
            let EdgeCurve::Curve(c) = &eqs.tool.edges()[edge].curve else { return None };
            // (the fan `M(σ)⁻¹`-posed: in the tool's frame, the edge's point against the point's
            // own rate, at the cut's parameter and instant)
            let span = (eqs.roll[1]-eqs.roll[0]).abs();
            let h = STEP*span;
            let at = |t: f64,sigma: f64| -> Option<V> { Some(eqs.path.pose(sigma).ok()?.point(c.point(t))) };
            let (p,pt) = (at(z[2],z[3])?,eqs.path.pose(z[3]).ok()?.vector(c.d1(z[2]).1));
            let ps = scale(sub(at(z[2],z[3]+h)?,at(z[2],z[3]-h)?),0.5/h);
            let d = crate::geom::solved(pt,ps,sub(q,p));
            distance(at(z[2]+d[0],z[3]+d[1])?,q)
        }
    };
    Some(on_sheet.max(partner))
}

/// The most times a span of a laid cut is halved.
const MOST_HALVINGS: usize = 12;

/// **A cut's steps laid as a curve** (`Cut::curve`): each step's unit tangent, the meeting's own
/// (its equations' null vector carried to space by the sheet's rates), turned the way the steps
/// run; each span's middle pulled onto the meeting from the middle of its ends' sheet parameters, held
/// square to the span in the sheet's parameters, and the span halved there where the cubic through
/// its ends stands off it by more than a quarter of `tol` and off the sheet or the witness by more
/// (`off_meeting`); then the C¹ cubic B-spline through them (each interior knot doubled, the inner poles a
/// third of each chord along the tangents). The steps with those added, and the curve; none where
/// two steps coincide or a tangent is not read.
fn laid(base: &Eqs,steps: Vec<Step>,ends: [End;2],leaving: &[Leaving],tol: f64) -> (Vec<Step>,Option<crate::geom::Curve>) {
    let eqs = |w: Witness| Eqs {w,..*base};
    let unit = |st: &Step| -> Option<V> {
        let e = eqs(st.w);
        let (_,j,_) = e.read(&st.z)?;
        let t = tangent(&j)?;
        let (_,xu,xs) = e.a.d1([st.z[0],st.z[1]]);
        crate::util::space::normalised(add(scale(xu,t[0]),scale(xs,t[1])))
    };
    let mut steps = steps;
    let mut tangents: Vec<Option<V>> = steps.iter().map(unit).collect();
    // (where the meeting's own tangent is not read — a cut landed where it leaves a rim, two
    // branches crossing there — the parabola's through the step and its two nearest, by chord
    // length, read again as steps are added beside it; and wherever a cut was landed on a rim, since
    // the equations' rates are dependent there only to rounding, and what is read as their null vector
    // is as good as any way: the worm's fans' cuts were laid from their corners across the walls'
    // rails, crossing them again 1.7e-4 of the roll on, #1121)
    let n = steps.len();
    let landed = |i: usize| i == 0 && ends[0] == End::Fold || i+1 == n && ends[1] == End::Fold;
    let read: Vec<bool> = tangents.iter().enumerate().map(|(i,t)| t.is_some() && !landed(i)).collect();
    let mut estimated: Vec<bool> = read.iter().map(|r| !r).collect();
    let parabola = |steps: &[Step],i: usize| -> Option<V> {
        if steps.len() < 3 { return (steps.len() == 2).then(|| crate::util::space::normalised(sub(steps[1].x,steps[0].x))).flatten() }
        let k = i.clamp(1,steps.len()-2);
        let (p0,p1,p2) = (steps[k-1].x,steps[k].x,steps[k+1].x);
        let (d1,d2) = (distance(p0,p1),distance(p1,p2));
        if !(d1 > 0. && d2 > 0.) { return None }
        let at = if i < k { 0. } else if i > k { d1+d2 } else { d1 };
        // (the derivative at `at` of the quadratic through the three at 0, d1 and d1 + d2)
        let (w0,w1,w2) = ((2.*at-d1-(d1+d2))/(d1*(d1+d2)),(2.*at-(d1+d2))/(-d1*d2),(2.*at-d1)/((d1+d2)*d2));
        let mut t = [0.;3];
        for c in 0..3 { t[c] = w0*p0[c]+w1*p1[c]+w2*p2[c] }
        crate::util::space::normalised(t)
    };
    for i in 0..steps.len() { if estimated[i] { tangents[i] = parabola(&steps,i) } }
    // (where it leaves a rail, the way the rail and the wall's fold run there too)
    for i in [0,n-1] {
        let Some(l) = leaving.iter().find(|l| l.p == steps[i].x) else { continue };
        tangents[i] = Some(l.way);
        estimated[i] = false;
    }
    let orient = |tangents: &mut [Option<V>],steps: &[Step]| for i in 0..steps.len() {
        let chord = if i+1 < steps.len() { sub(steps[i+1].x,steps[i].x) } else { sub(steps[i].x,steps[i-1].x) };
        if let Some(t) = tangents[i].as_mut() { if dot(*t,chord) < 0. { *t = scale(*t,-1.) } }
    };
    orient(&mut tangents,&steps);
    let cubic = |a: V,ta: V,b: V,tb: V,f: f64| -> V {
        let h = distance(a,b);
        let (p1,p2) = (add(a,scale(ta,h/3.)),sub(b,scale(tb,h/3.)));
        let g = 1.-f;
        let mut out = [0.;3];
        for k in 0..3 { out[k] = g*g*g*a[k]+3.*g*g*f*p1[k]+3.*g*f*f*p2[k]+f*f*f*b[k] }
        out
    };
    // (each span halved at the meeting's middle while the cubic stands off it)
    let mut i = 0;
    let mut halvings = vec![0usize;steps.len()];
    while i+1 < steps.len() {
        let (a,b) = (&steps[i],&steps[i+1]);
        let (Some(ta),Some(tb)) = (tangents[i],tangents[i+1]) else { i += 1; continue };
        if a.w != b.w || a.z.len() != b.z.len() || halvings[i] >= MOST_HALVINGS { i += 1; continue }
        // (the sheet's parameters and the witness's instant halfway, the witness's own from the
        // span's start: a face's own may run across its seam between the two)
        let mut mid = a.z.clone();
        let mut along: Vec<usize> = vec![0,1];
        if let Some(k) = instant_at(a.w) { along.push(k) }
        for &k in &along { mid[k] = 0.5*(a.z[k]+b.z[k]) }
        // The edge parameter is single valued within this piece.
        // Seeding it from one end can jump to the other side of a
        // sharp chain when the neighbouring two sections are close.
        if matches!(a.w,Witness::Edge {..}) { mid[2] = 0.5*(a.z[2]+b.z[2]) }
        let e = eqs(a.w);
        // (held to the hyperplane through the middle square to the span in those, so it stays
        // between the span's ends: where two branches of the meeting cross at an end — a cut
        // landed where it leaves a rim, the rim's branch the trivial one at the end's instant —
        // the instant keeps it off the other)
        let d: Vec<f64> = along.iter().map(|&k| b.z[k]-a.z[k]).collect();
        let centre = mid.clone();
        // (from where it leaves a rail, by how far apart the two instants are: the rail, the
        // trivial branch, is tangent to it there and crosses that plane too, 3e-8 off, but on it
        // the two are one, #1121)
        let parted = instant_at(a.w).filter(|_| leaving.iter().any(|l| l.p == a.x || l.p == b.x));
        let held = |z: &[f64]| {
            let mut row = vec![0.;z.len()];
            if let Some(k) = parted {
                (row[k],row[1]) = (1.,-1.);
                return vec![((z[k]-z[1])-(centre[k]-centre[1]),row)]
            }
            for (&k,&dk) in along.iter().zip(&d) { row[k] = dk }
            vec![(along.iter().zip(&d).map(|(&k,&dk)| (z[k]-centre[k])*dk).sum::<f64>(),row)]
        };
        let h = cubic(a.x,ta,b.x,tb,0.5);
        // Refinement must stay local to the two continuation steps.
        // A different root on the same normal plane can be many
        // millimetres away even when the span is only microns long.
        let local = |(_,x): &(Vec<f64>,V)| distance(*x,h) <= 2.*distance(a.x,b.x)+tol;
        let Some((zm,xm)) = pull(&e,mid.clone(),tol,&held).filter(local).or_else(|| {
            mid[2..].copy_from_slice(&b.z[2..]);
            for &k in &along { mid[k] = centre[k] }
            pull(&e,mid.clone(),tol,&held).filter(local)
        }).or_else(|| {
            // (and from halfway in all of them, where neither end's own parameters of the witness
            // lead there: a blend's, a quarter of a millimetre from either, #1121)
            for (k,m) in mid.iter_mut().enumerate() { *m = 0.5*(a.z[k]+b.z[k]) }
            for &k in &along { mid[k] = centre[k] }
            pull(&e,mid.clone(),tol,&held).filter(local)
        }) else { i += 1; continue };
        if distance(h,xm) <= 0.25*tol || off_meeting(&e,&zm,h).is_some_and(|d| d <= 0.25*tol) { i += 1; continue }
        let st = Step {w:a.w,z:zm,x:xm};
        let t = unit(&st).map(|t| if dot(t,ta) < 0. { scale(t,-1.) } else { t });
        let n = halvings[i]+1;
        steps.insert(i+1,st);
        tangents.insert(i+1,t);
        estimated.insert(i+1,false);
        halvings[i] = n;
        halvings.insert(i+1,n);
        // (an estimated tangent beside the new step read again, turned as it was)
        for k in [i,i+2] {
            if k < steps.len() && estimated[k] {
                let was = tangents[k];
                tangents[k] = parabola(&steps,k).map(|t| if was.is_some_and(|w| dot(t,w) < 0.) { scale(t,-1.) } else { t });
            }
        }
    }
    let Some(tangents) = tangents.into_iter().collect::<Option<Vec<V>>>() else { return (steps,None) };
    // (the B-spline: its knots the chord lengths run, each inside one doubled)
    let mut run = vec![0.];
    for w in steps.windows(2) { run.push(run[run.len()-1]+distance(w[0].x,w[1].x)) }
    if run.windows(2).any(|w| !(w[1] > w[0])) { return (steps,None) }
    let n = steps.len();
    let mut knots = vec![run[0];4];
    for &t in &run[1..n-1] { knots.extend([t,t]) }
    knots.extend([run[n-1];4]);
    let mut poles = vec![steps[0].x];
    for i in 0..n-1 {
        let h = run[i+1]-run[i];
        poles.push(add(steps[i].x,scale(tangents[i],h/3.)));
        poles.push(sub(steps[i+1].x,scale(tangents[i+1],h/3.)));
    }
    poles.push(steps[n-1].x);
    let curve = crate::nurbs::BSpline::new(3,knots,poles).ok().map(|b| crate::geom::Curve::BSpline(std::sync::Arc::new(b)));
    (steps,curve)
}

/// The instant a witness's unknowns hold its point at.
/// Which of a witness's unknowns is its instant (none for a face posed at an end).
fn instant_at(w: Witness) -> Option<usize> { match w { Witness::Face {..} => Some(4),Witness::Edge {..} => Some(3),Witness::End {..} => None } }

fn instant(w: Witness,z: &[f64]) -> f64 { match w { Witness::Face {..} => z[4],Witness::Edge {..} => z[3],Witness::End {end,..} => end } }

fn dot_n(a: &[f64],b: &[f64]) -> f64 { a.iter().zip(b).map(|(x,y)| x*y).sum() }

/// The witnesses a burial names, and their unknowns there: a face at an instant inside the roll
/// or at its end (within `STEP` of the roll), a sharp edge inside it; a smooth edge read as either
/// of its faces, and a sharp one at the roll's end as either of its faces posed there (the cut is
/// on whichever lands).
fn witnesses_of(b: &Burial,read: &Smooth,roll: [f64;2]) -> Vec<(Witness,Vec<f64>)> {
    let span = (roll[1]-roll[0]).abs();
    let end = roll.iter().copied().find(|&e| (b.at-e).abs() <= STEP*span);
    let face = |face: usize,uv: Uv| match end {
        Some(e) => (Witness::End {face,end:e},vec![uv[0],uv[1]]),
        None => (Witness::Face {face},vec![uv[0],uv[1],b.at]),
    };
    match b.nearest.feature {
        // (and inside the roll the face's sharp edges, nearest first: a point entering the tool
        // past a sharp edge reads the face beside it as nearest, the edge's fan the meeting)
        Feature::Face {face:f,uv} if end.is_none() => {
            let tool = read.brep;
            let p = tool.faces()[f].surface.point(uv);
            let mut edges: Vec<(f64,Witness,Vec<f64>)> = tool.faces()[f].loops.iter().flatten()
                .map(|u| u.edge.index()).filter(|&e| read.of_edge[e].is_some())
                .filter_map(|e| {
                    let edge = &tool.edges()[e];
                    let EdgeCurve::Curve(_) = &edge.curve else { return None };
                    // (on the turn the edge runs over: a circle's own reading of the point may be a
                    // turn short of it, and held to the edge there stands at its far end)
                    let (t,d) = crate::topo::nearest_on(&edge.curve,edge.t,p,p);
                    Some((d,Witness::Edge {edge:e},vec![t,b.at]))
                }).collect();
            edges.sort_by(|x,y| x.0.total_cmp(&y.0));
            std::iter::once(face(f,uv)).chain(edges.into_iter().take(1).map(|(_,w,z)| (w,z))).collect()
        }
        Feature::Face {face:f,uv} => vec![face(f,uv)],
        Feature::Edge {edge,t} if end.is_none() && read.of_edge[edge].is_some() => vec![(Witness::Edge {edge},vec![t,b.at])],
        Feature::Edge {edge,t} => {
            let tool = read.brep;
            let EdgeCurve::Curve(c) = &tool.edges()[edge].curve else { return vec![] };
            let p = c.point(t);
            tool.faces().iter().enumerate().filter(|(_,f)| f.loops.iter().flatten().any(|u| u.edge.index() == edge))
                .map(|(f,_)| face(f,read.located.uv(f,p))).collect()
        }
    }
}

/// Deduplicate seeds against the local trace chords. Use the chord
/// length for the interpolation error, with a small floor for short
/// chords. Using the face diameter alone merges neighbouring loops.
pub(super) fn on_cut(pts: &[V],x: V,size: f64) -> bool {
    pts.windows(2).any(|s| {
        let (a,b) = (s[0],s[1]);
        let ab = sub(b,a);
        let t = (dot(sub(x,a),ab)/dot(ab,ab).max(1e-300)).clamp(0.,1.);
        distance(x,add(a,scale(ab,t))) <= 2e-2*norm(ab)+1e-5*size
    })
}

/// What a face's cuts are traced against: the tool read, its sweep over the roll, the candidates
/// and where each lies, the tolerance, and what each candidate face is (`cuts`' `own`).
pub struct Tracing<'a> {
    pub read: &'a Smooth<'a>,pub swept: &'a Swept<'a>,pub roll: [f64;2],pub candidates: &'a [Brep],
    pub located: Vec<Located<'a>>,pub tol: f64,pub own: &'a (dyn Fn(usize,usize) -> Option<Partner> + Sync),
    /// Where the walls' cuts by their own fans leave their rails (`leaving`), given by the strip
    /// road.
    pub(crate) leaving: Vec<Leaving> }

impl<'a> Tracing<'a> {
    pub fn new(read: &'a Smooth<'a>,swept: &'a Swept<'a>,roll: [f64;2],candidates: &'a [Brep],tol: f64,
        own: &'a (dyn Fn(usize,usize) -> Option<Partner> + Sync)) -> Self {
        Tracing {read,swept,roll,candidates,located:candidates.iter().map(|c| Located::new(c,tol)).collect(),tol,own,leaving:Vec::new()}
    }

    /// The sheet's identity only applies to its own carrier at its
    /// own instant. Another turn of the same group can still bury it.
    pub(super) fn depth(&self,state: &mut Depth,(k,fi): (usize,usize),uv: Uv,eps: f64,samples: usize)
        -> Result<Option<Burial>,Unbuilt> {
        let own = (self.own)(k,fi);
        let at = match own {
            Some(Partner::Pose {end,..}) => self.roll[end],
            _ => uv[1],
        };
        let carrier = |feature| match (own,feature) {
            (Some(Partner::Wall {group}),Feature::Face {face,..}) => self.read.of_face[face].0 == group,
            (Some(Partner::Pose {face,..}),Feature::Face {face:f,..}) => face == f,
            (Some(Partner::Fan {chain}),Feature::Edge {edge,..}) => self.read.of_edge[edge].is_some_and(|(c,_)| c == chain),
            _ => false,
        };
        let p = self.candidates[k].faces()[fi].surface.point(uv);
        state.cut(self.swept,p,samples,eps,(at,&carrier))
            .map_err(|e| Unbuilt::failed(format!("cut depth on ({k}, {fi}) at {uv:?}: {e:?}")))
    }

    /// Face `fi` of candidate `k`'s parameter box grown by a thousandth each way (a trace leaving it
    /// has left the face), and its size in space (a corner's distance from the one across).
    fn frame(&self,(k,fi): (usize,usize)) -> ([Uv;2],f64) {
        let f = &self.candidates[k].faces()[fi];
        let [lo,hi] = self.located[k].parameter_box(fi);
        let p = [[lo[0],lo[1]],[hi[0],lo[1]],[lo[0],hi[1]],[hi[0],hi[1]]].map(|uv| f.surface.point(uv));
        let size = distance(p[0],p[3]).max(distance(p[1],p[2])).max(self.tol);
        let g = [(hi[0]-lo[0])*1e-3,(hi[1]-lo[1])*1e-3];
        ([[lo[0]-g[0],lo[1]-g[1]],[hi[0]+g[0],hi[1]+g[1]]],size)
    }
}

/// Land a depth event on its carrier, holding it to the bracket.
fn landed_seed(ctx: &Tracing,(k,fi): (usize,usize),[u0,u1]: [Uv;2],b: &Burial,inside: [Uv;2])
    -> Option<Step> {
    let (read,roll,tol) = (ctx.read,ctx.roll,ctx.tol);
    let f = &ctx.candidates[k].faces()[fi];
    let mine = (ctx.own)(k,fi);
    // (held to the segment: its cross product with the segment nought)
    let d = [u1[0]-u0[0],u1[1]-u0[1]];
    let pin = |z: &[f64]| -> Vec<(f64,Vec<f64>)> {
        let mut row = vec![0.;z.len()];
        row[0] = d[1]; row[1] = -d[0];
        vec![((z[0]-u0[0])*d[1]-(z[1]-u0[1])*d[0],row)]
    };
    for (w,wz) in witnesses_of(b,read,roll) {
        let eqs = Eqs {tool:read.brep,path:ctx.swept.path,a:&f.surface,w,roll};
        let mut z0 = vec![0.5*(u0[0]+u1[0]),0.5*(u0[1]+u1[1])];
        z0.extend(wz);
        let key = partner(w,read,roll);
        if trivial(mine,w,&z0,read,roll) && matches!(key,Partner::Pose {..}) { continue }
        // (else by its signed distance, held to the segment: a meeting all but tangent)
        let root = pull(&eqs,z0.clone(),tol,&pin)
            .or_else(|| pull_reduced(&eqs,&z0,tol,Some((u0,[d[1],-d[0]]))));
        let Some((z,x)) = root else { continue };
        if within(&eqs,&z,inside,read).is_some() || trivial(mine,w,&z,read,roll) { continue }
        return Some(Step {w,z,x})
    }
    None
}

/// Trace the carrier from each independent event and each new witness
/// reached by the lower envelope. Keep the raw paths for duplicate
/// detection, including the arcs subsequently found to be hidden.
fn contour(ctx: &Tracing,(k,fi): (usize,usize),seeds: Vec<Step>,eps: f64,select: bool,
    took: &mut [f64;3],points: &mut [usize;2],clock: &crate::util::clock::Instant) -> Result<Vec<Cut>,Unbuilt> {
    let (read,roll,tol) = (ctx.read,ctx.roll,ctx.tol);
    let mine = (ctx.own)(k,fi);
    let (inside,size) = ctx.frame((k,fi));
    let mut arcs: Vec<(Partner,envelope::Arc)> = Vec::new();
    let mut pending = std::collections::VecDeque::from(seeds);
    let mut paths = Vec::<(Partner,Vec<V>)>::new();
    while let Some(Step {w,z,x}) = pending.pop_front() {
        let key = partner(w,read,roll);
        if paths.iter().any(|(p,pts)| *p == key && on_cut(pts,x,size)) { continue }
        let eqs = Eqs {tool:read.brep,path:ctx.swept.path,a:&ctx.candidates[k].faces()[fi].surface,w,roll};
        took[0] += clock.elapsed().as_secs_f64()-took.iter().sum::<f64>();
        let (steps,closed,ends) = traced(&eqs,z,inside,read,mine,&ctx.leaving,tol,size);
        took[1] += clock.elapsed().as_secs_f64()-took.iter().sum::<f64>();
        if steps.len() < 2 { continue }
        // (one cut a sheet met, the junction ending one and starting the next)
        let mut piece: Vec<Step> = Vec::new();
        let mut pieces: Vec<(Partner,Vec<Step>)> = Vec::new();
        for st in steps {
            let key = partner(st.w,read,roll);
            if let Some(last) = piece.last() {
                if partner(last.w,read,roll) != key { pieces.push((partner(last.w,read,roll),std::mem::take(&mut piece))) }
            }
            piece.push(st);
        }
        if let Some(last) = piece.last() { pieces.push((partner(last.w,read,roll),piece)) }
        let whole = pieces.len() == 1;
        let n = pieces.len();
        for (i,(key,mut ps)) in pieces.into_iter().enumerate() {
            // (a step on the last, as a junction's pair or a closure's, is one point)
            ps.dedup_by(|b,a| distance(a.x,b.x) <= 1e-3*tol);
            if ps.len() < 2 { continue }
            // (a wall's own contact seen again at an instant beside it: no other sheet)
            if mine == Some(key) && ps.iter().all(|st| one_contact(&Eqs {w:st.w,..eqs},st,read,tol)) { continue }
            // (a piece traced already from another seed: two traces running into one junction
            // and on past it along the same cut)
            let mid = ps[ps.len()/2].x;
            if paths.iter().any(|(p,pts)| *p == key && [ps[0].x,mid,ps[ps.len()-1].x].iter().all(|&x| on_cut(pts,x,size))) { continue }
            paths.push((key,ps.iter().map(|s| s.x).collect()));
            let e = [if i == 0 { ends[0] } else { End::Witness },if i+1 == n { ends[1] } else { End::Witness }];
            let raw = envelope::Arc {steps:ps,ends:e,closed:closed && whole};
            let mut starts = Vec::new();
            let visible = if select { envelope::visible(ctx,(k,fi),raw,eps,&mut starts)? } else { vec![raw] };
            pending.extend(starts);
            took[0] += clock.elapsed().as_secs_f64()-took.iter().sum::<f64>();
            for mut arc in visible {
                arc.steps.dedup_by(|b,a| distance(a.x,b.x) <= 1e-3*tol);
                if arc.steps.len() >= 2 { arcs.push((key,arc)) }
            }
        }
    }
    let base = Eqs {tool:read.brep,path:ctx.swept.path,a:&ctx.candidates[k].faces()[fi].surface,w:Witness::Edge {edge:0},roll};
    envelope::united(&base,&mut arcs,size,tol);
    let mut out: Vec<Cut> = Vec::new();
    for (key,envelope::Arc {steps:ps,ends,closed}) in arcs {
        let fit = Eqs {w:ps[0].w,..base};
        points[0] += ps.len();
        let (ps,curve) = laid(&fit,ps,ends,&ctx.leaving,tol);
        points[1] += ps.len();
        out.push(Cut {sheet:(k,fi),partner:key,uv:ps.iter().map(|s| [s.z[0],s.z[1]]).collect(),pts:ps.iter().map(|s| s.x).collect(),
            instants:ps.iter().map(|s| instant(s.w,&s.z)).collect(),
            faced:ps.iter().map(|s| matches!(s.w,Witness::Face {..} | Witness::End {..}).then(|| [s.z[2],s.z[3]])).collect(),
            closed,ends,curve});
    }
    took[2] += clock.elapsed().as_secs_f64()-took.iter().sum::<f64>();
    // A trace started from a second extremum may complete a partial
    // run on the same carrier. Prefer the entire run in either order.
    let length = |c: &Cut| c.pts.windows(2).map(|w| distance(w[0],w[1])).sum::<f64>();
    out.sort_by(|a,b| length(b).total_cmp(&length(a)));
    let mut distinct: Vec<Cut> = Vec::new();
    for c in out {
        if !distinct.iter().any(|d| c.partner == d.partner &&
            c.pts.iter().all(|&x| on_cut(&d.pts,x,size))) { distinct.push(c) }
    }
    Ok(distinct)
}

/// A non-crossing contact. The two endpoint images correspond by
/// index. A single point has equal endpoints. The second image lives
/// on the tool face before applying the pose at the given instant.
#[derive(Debug,Clone)]
pub struct Touch {
    pub sheet: (usize,usize),
    pub uv: [Uv;2],
    pub face: usize,
    pub foot: [Uv;2],
    pub instants: [f64;2],
}

#[derive(Debug,Default)]
pub struct Contours {
    pub cuts: Vec<Cut>,
    pub touches: Vec<Touch>,
}

/// Resolve crossings and touches separately. Only crossings subdivide
/// the sheet. The capacity hint is passed to the adaptive depth search.
pub fn contours(ctx: &Tracing,eps: f64,samples: usize,skip: &(dyn Fn(usize,usize) -> bool + Sync)) -> Result<Contours,Unbuilt> {
    Ok(timed(ctx,eps,samples,skip,true,&[])?.0)
}

/// Crossing curves only. The old grid resolution is accepted for source
/// compatibility. Component events are independent of it.
pub fn cuts(ctx: &Tracing,eps: f64,_grid: usize,samples: usize,skip: &(dyn Fn(usize,usize) -> bool + Sync)) -> Result<Vec<Cut>,Unbuilt> {
    Ok(contours(ctx,eps,samples,skip)?.cuts)
}

/// Per-face time in trim bracketing and visibility tests. Excludes
/// chart construction, continuation and fitting.
pub(super) fn timed(ctx: &Tracing,eps: f64,samples: usize,skip: &(dyn Fn(usize,usize) -> bool + Sync),select: bool,
    limits: &[super::arranged::Meeting])
    -> Result<(Contours,f64),Unbuilt> {
    let jobs: Vec<(usize,usize)> = ctx.candidates.iter().enumerate().flat_map(|(k,c)| (0..c.faces().len()).map(move |f| (k,f)))
        .collect();
    let mut charts = crate::util::par::indices(jobs.len(),|j| pairs::Chart::new(ctx,jobs[j]));
    // An independent section (e.g. a floor) need not come with the
    // sweep's own end candidates. Include their charts as witnesses
    // only, without adding faces to the work list.
    let mut posed = Vec::new();
    if jobs.iter().all(|&(k,f)| (ctx.own)(k,f).is_none()) {
        for s in ctx.roll {
            let m = ctx.swept.path.pose(s)?;
            posed.push(ctx.read.brep.moved(&crate::geom::Rigid {r:m.r,t:m.p}));
        }
    }
    for (end,body) in posed.iter().enumerate() {
        let located = Located::new(body,ctx.tol);
        for (face,f) in body.faces().iter().enumerate() {
            let [lo,hi] = located.parameter_box(face);
            charts.push(pairs::Chart::over((ctx.candidates.len()+end,face),Some(Partner::Pose {end,face}),
                &f.surface,[0,1].map(|i| [lo[i],hi[i]])));
        }
    }
    // (each face's cuts its own: read and traced apart, all at once)
    let per = crate::util::par::indices(jobs.len(),|j| {
        let (k,fi) = jobs[j];
        if skip(k,fi) { return Ok((Contours::default(),[0.;3],[0;2])) }
        let mut seeds = Vec::new();
        // (what the face's read cost: its burials, its traces, their laying)
        let mut took = [0f64;3];
        // (and how many points the traces gave, and how many their laying)
        let mut points = [0usize;2];
        let clock = crate::util::clock::Instant::now();
        if (ctx.own)(k,fi).is_none() {
            if let Some(cuts) = events::axial(ctx,(k,fi)) { return Ok((Contours {cuts,touches:vec![]},took,points)) }
        }
        let mut touches = Vec::new();
        if let Some(events) = events::ball(ctx,(k,fi),&mut touches)? {
            let frame = ctx.frame((k,fi));
            for (a,b,w) in events {
                seeds.extend(landed_seed(ctx,(k,fi),[a,b],&w,frame.0));
            }
        } else {
            seeds = events::trims(ctx,(k,fi),eps,samples,limits)?;
            took[0] = clock.elapsed().as_secs_f64();
            let events = charts[j].events(ctx,&charts);
            if crate::debug() { eprintln!("events: ({k}, {fi}) {} trim, {} paired",seeds.len(),events.len()) }
            seeds.extend(events);
            seeds.extend(leaving_seeds(ctx,(k,fi)));
            took[1] = clock.elapsed().as_secs_f64()-took[0];
        }
        let cuts = contour(ctx,(k,fi),seeds,eps,select,&mut took,&mut points,&clock)?;
        Ok((Contours {cuts,touches},took,points))
    }).into_iter().collect::<Result<Vec<_>,Unbuilt>>()?;
    let sum = |i: usize| per.iter().map(|(_,t,_)| t[i]).sum::<f64>();
    if crate::timing() {
        let count = |i: usize| per.iter().map(|(.., n)| n[i]).sum::<usize>();
        eprintln!("time: cuts: {} faces read: burials {:.2} s, traces {:.2} s ({} points), laying {:.2} s ({} points) of the cores' time",
            per.len(),sum(0),sum(1),count(0),sum(2),count(1));
    }
    let seconds = sum(0);
    let mut all = Contours::default();
    for (out,..) in per {
        all.cuts.extend(out.cuts);
        all.touches.extend(out.touches);
    }
    Ok((all,seconds))
}
