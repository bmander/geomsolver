//! **The tube road: a torus's sweep as the offset of the surface its core circle sweeps** (#880
//! T1f). A torus is the set of points within its tube `r` of its core circle, so the swept solid
//! is the set of points within `r` of the surface `S(θ, t)` the core circle sweeps — the circle's
//! point at `θ` posed at the roll `t` — and its boundary lies on the offset of `S` at `r`:
//! * **two sheets**, `X±(θ, t) = S ± r N`, `N` the unit normal `S_θ × S_t` normalised: each one
//!   smooth map over the whole `(θ, t)` rectangle (θ periodic) wherever `S` is regular. They are
//!   the two contact branches of every instant, with no pieces: where the ring road (`rings`) reads
//!   a fold the sheet has a cuspidal edge in space — its Jacobian `J` (`Tube::jacobian`) nought,
//!   the map's rank dropping — but stays a smooth map of `(θ, t)`; on the far side of that edge
//!   (`J < 0`) the instants beside a point's own hold it (`depth::Reading::Near`), so only `J > 0`
//!   can bound the sweep, and the edge is no boundary but at isolated points (the swallowtail
//!   points, where the double curve meets it: `swallowtails`);
//! * where `S` is singular (a meridian touched whole for an instant: a pinch, `Ring::touched_once`)
//!   a collar chart replaces both sheets about it (`rings::Collar`; not yet entered here);
//! * the two end poses' tori.
//!
//! **A face is the part of a chart no other instant covers**: a point's exact depth is the least
//! over the roll of its distance to the posed core circle, less `r`; on a sheet the point's own
//! instant reads nought, so what is read is the least past its own contact (`depth::cover`), and the
//! trim curves are that depth's zero set on each sheet (`Depth`, a `zero_set::Field`) — double
//! curves, each point with its covering instant and the covering sheet's point, so both faces'
//! parameters come by construction. Nothing here is cut into pieces, stretches or bridges.
//!
//! (The peer kernel cadrs, MIT OR Apache-2.0, `crates/cadrs_kernel/src/native/sweep_tube.rs`, builds
//! these sweeps from the same charts: offset sheets, pipe and pinch charts trimmed by membership.
//! Its idea is taken, none of its code: its trims are marching squares on fixed grids; here every
//! curve is traced to the tolerance from events found exactly.)

pub mod band;
pub(crate) mod cover;
pub mod faces;
pub mod membership;
mod trace;

use crate::KernelError;
use super::closed::Unbuilt;
use super::depth::{Cover,Reading};
use super::patches::Element;
use super::rings::{Collar,Ring};
use crate::trajectory::Trajectory;
use crate::util::fmath::{Det,HALF_READ,THIRD_READ};
use crate::util::space::{add,cross,dot,norm,scale,sub};
use crate::zero_set::{Field,Value};
use std::f64::consts::TAU;

type V = [f64;3];

/// How many certified covers the road has read under this thread's context (`Tube::cover`,
/// `Counts::covers`), counted for its profile.
pub fn covers_read() -> u64 { crate::util::context::current().counts().covers() }

/// **A torus under a motion, read as its core circle's sweep and its tube**: the ring (its frame,
/// for depth), the motion and its roll, the core circle's radius and height in the ring's frame,
/// and the tube.
pub struct Tube<'a> { pub ring: &'a Ring,pub path: &'a Trajectory,pub roll: [f64;2],pub radius: f64,pub height: f64,pub r: f64,
    pub rates: Option<Rates>,
    /// The pinches the collars chart, where the core circle's sweep is singular (`Tube::pinched`), in
    /// order along the roll, their holes clear of one another.
    pub pinches: Vec<Pinch<'a>>,
    /// The bands about its near misses of a whole-touch, where a tube is built round them
    /// (`Tube::banded`; none otherwise).
    pub bands: Vec<band::Band>,
    /// The near misses its sheets' nets are stretched across (`Tube::align_rows`; none otherwise).
    pub stretches: Vec<band::Band>,
    /// Whether each chart's depth is held to the grid at the feature (`seams`'s `unexplained`), the
    /// crossings no piece crosses seeding its trace again: asked where a build's faces were not held
    /// to the sweep's boundary (`faces::held`, `closed`'s `tube_road`).
    pub completed: bool }

/// **How fast the motion carries the core circle over the roll**, bounded: its rotation's spin
/// (`Trajectory::spin_bound`) and the first four rates of the circle's points
/// (`Trajectory::point_jet_bound_over`, forward over the circle's box). None where the motion
/// gives no such bound.
#[derive(Clone,Copy,Debug)]
pub struct Rates { pub spin: f64,pub jet: [f64;4] }

/// **The spine's point and its rates at `(θ, t)`**: `S`, `S_θ`, `S_t`, `S_θθ`, `S_θt`, `S_tt`.
#[derive(Clone,Copy,Debug)]
pub struct Spine { pub s: V,pub s_th: V,pub s_t: V,pub s_thth: V,pub s_tht: V,pub s_tt: V }

/// **A sheet's point and its two rates at `(θ, t)`**, its spine's unit normal, and the spine's
/// area factor `|S_θ × S_t|`.
#[derive(Clone,Copy,Debug)]
pub struct Point { pub x: V,pub x_th: V,pub x_t: V,pub n: V,pub area: f64 }

impl<'a> Tube<'a> {
    /// **The tool read as a tube**: a ring whose meridian is one whole circle (a torus), its core
    /// circle about the ring's axis. Refused by name otherwise.
    pub fn new(ring: &'a Ring,path: &'a Trajectory,roll: [f64;2]) -> Result<Tube<'a>,Unbuilt> {
        let [Element::Arc {c,r,sweep,..}] = ring.elements[..] else {
            return Err(Unbuilt::failed("the tube road: a tool whose meridian is not one circle"))
        };
        // (a whole turn of the meridian: its sweep a full turn to the rounding of an angle)
        if (sweep.abs()-TAU).abs() > 16.*f64::EPSILON*TAU || !(c[0] > r) {
            return Err(Unbuilt::failed("the tube road: a tool whose meridian is not one circle clear of its axis"))
        }
        let [a,b] = roll;
        let roll = [a.min(b),a.max(b)];
        // (the circle's box: its centre and, along each axis, its radius times its plane's reach)
        let f = &ring.frame;
        let centre = f.at([0.,0.,c[1]]);
        let rates = (|| {
            let domain = crate::util::interval::Interval::new(roll[0],roll[1]).ok()?;
            let boxed: [crate::util::interval::Interval;3] = std::array::from_fn(|k| {
                let reach = c[0]*f.x[k].dhypot(f.y[k]);
                crate::util::interval::Interval::new(centre[k]-reach,centre[k]+reach)
            }).map(|i| i.ok()).map(|i| i.unwrap_or(crate::util::interval::Interval::ZERO));
            Some(Rates {spin:path.spin_bound().ok()?,jet:path.point_jet_bound_over(boxed,domain,true).ok()?})
        })();
        Ok(Tube {ring,path,roll,radius:c[0],height:c[1],r,rates,pinches:Vec::new(),bands:Vec::new(),stretches:Vec::new(),completed:false})
    }

    /// The core circle's point at `θ` in the tool's coordinates, and its first and second rates.
    fn circle(&self,theta: f64) -> [V;3] {
        let (s,c) = theta.dsin_cos();
        let (f,rr,h) = (&self.ring.frame,self.radius,self.height);
        [f.at([rr*c,rr*s,h]),f.dir([-rr*s,rr*c,0.]),f.dir([-rr*c,-rr*s,0.])]
    }

    /// **The spine at `(θ, t)`**: the motion's pose and rate read in closed form for `S`, `S_θ`,
    /// `S_t`, `S_θθ` and `S_θt`; `S_tt`, the rate's rate, by a central difference of `S_t` a cube
    /// root of the rounding of the roll apart (where its rounding and truncation balance).
    pub fn spine(&self,theta: f64,t: f64) -> Option<Spine> {
        let [c,c1,c2] = self.circle(theta);
        let m = self.path.at(t).ok()?;
        let o = m.velocity([0.;3]);
        let h = THIRD_READ*(self.roll[1]-self.roll[0]);
        let (later,earlier) = (self.path.at(t+h).ok()?.velocity(c),self.path.at(t-h).ok()?.velocity(c));
        Some(Spine {s:m.point(c),s_th:m.vector(c1),s_t:m.velocity(c),s_thth:m.vector(c2),s_tht:sub(m.velocity(c1),o),
            s_tt:scale(sub(later,earlier),0.5/h)})
    }

    /// Common normal test for a sheet point and its position-only fit.
    fn normal(th: V,t: V) -> Option<(V,f64)> {
        let n = cross(th,t);
        let area = norm(n);
        if !(area > HALF_READ*norm(th)*norm(t)) { return None }
        Some((scale(n,1./area),area))
    }

    /// A row at fixed roll needs only S, Sθ and St. Keep the full
    /// spine's pose availability checks once per row. The special
    /// filling inside a pinch or band still belongs to net_point.
    fn net_row(&self,side: f64,t: f64) -> impl Fn(f64) -> Option<V> + '_ {
        let h = THIRD_READ*(self.roll[1]-self.roll[0]);
        let m = self.path.at(t).ok().filter(|_| self.path.at(t+h).is_ok() && self.path.at(t-h).is_ok());
        move |theta| {
            if self.pinch_holding([theta,t]).is_some()
                || self.band_holding([theta,t]).is_some() {
                return self.net_point(side,theta,t)
            }
            let m = m.as_ref()?;
            let [c,c1,_] = self.circle(theta);
            let (u,_) = Self::normal(m.vector(c1),m.velocity(c))?;
            Some(add(m.point(c),scale(u,side*self.r)))
        }
    }

    /// **The sheet on `side` (±1) at `(θ, t)`**, `S + side · r N`, with its rates in closed form
    /// from the spine's: `N_x = (n_x − N (N · n_x)) / |n|`, `n = S_θ × S_t`. None where the spine is
    /// singular — its area factor within the half digits of its rates' product (a pinch, which the
    /// collar charts).
    pub fn point(&self,side: f64,theta: f64,t: f64) -> Option<Point> {
        let sp = self.spine(theta,t)?;
        let (u,area) = Self::normal(sp.s_th,sp.s_t)?;
        let n_th = add(cross(sp.s_thth,sp.s_t),cross(sp.s_th,sp.s_tht));
        let n_t = add(cross(sp.s_tht,sp.s_t),cross(sp.s_th,sp.s_tt));
        let rate = |nx: V| scale(sub(nx,scale(u,dot(u,nx))),1./area);
        let k = side*self.r;
        Some(Point {x:add(sp.s,scale(u,k)),x_th:add(sp.s_th,scale(rate(n_th),k)),x_t:add(sp.s_t,scale(rate(n_t),k)),n:u,area})
    }

    /// **The sheet's Jacobian at `(θ, t)`** against its spine's: `(X_θ × X_t) · N / |S_θ × S_t|`,
    /// `1 − 2 r H + r² K` with the spine's curvatures read on the side — one where the tube is
    /// thin, nought on the cuspidal edge, below nought beyond it (where the sheet runs backwards
    /// and the neighbouring instants hold it).
    pub fn jacobian(&self,side: f64,theta: f64,t: f64) -> Option<f64> {
        let p = self.point(side,theta,t)?;
        Some(dot(cross(p.x_th,p.x_t),p.n)/p.area)
    }

    /// The direction in `(θ, t)` along which the sheet's rates cancel (its kernel, where they are
    /// parallel), unit in the parameters: `(|X_t|², −X_θ · X_t)` or `(−X_θ · X_t, |X_θ|²)`,
    /// whichever is longer.
    pub fn kernel(&self,side: f64,theta: f64,t: f64) -> Option<[f64;2]> {
        let p = self.point(side,theta,t)?;
        let (a,b,c) = (dot(p.x_th,p.x_th),dot(p.x_th,p.x_t),dot(p.x_t,p.x_t));
        let k = if c >= a { [c,-b] } else { [-b,a] };
        let l = k[0].dhypot(k[1]);
        (l > 0.).then(|| [k[0]/l,k[1]/l])
    }

    /// The Jacobian's gradient in `(θ, t)`, by central differences a cube root of the rounding of
    /// an angle and of the roll apart.
    pub fn jacobian_gradient(&self,side: f64,theta: f64,t: f64) -> Option<[f64;2]> {
        let (h,ht) = (THIRD_READ,THIRD_READ*(self.roll[1]-self.roll[0]));
        let j = |a: f64,b: f64| self.jacobian(side,a,b);
        Some([(j(theta+h,t)?-j(theta-h,t)?)/(2.*h),(j(theta,t+ht)?-j(theta,t-ht)?)/(2.*ht)])
    }

    /// **The tool's depth at the point `x` at the roll `τ`** in closed form — its distance from the
    /// posed core circle less the tube — and that distance's gradient in space (the unit direction
    /// from the circle's nearest point). None on the core circle's axis, where no point is nearest.
    #[inline]
    pub fn depth_at(&self,x: V,tau: f64) -> Option<(f64,V)> {
        self.depth_and_point(x,tau).map(|(d,g,_)| (d,g))
    }

    #[inline]
    fn depth_and_point(&self,x: V,tau: f64) -> Option<(f64,V,V)> {
        let pose = self.path.pose(tau).ok()?;
        let q = pose.inverse().point(x);
        let l = self.ring.frame.local(q);
        let rho = l[0].dhypot(l[1]);
        if !(rho > 0.) { return None }
        let near = [self.radius*l[0]/rho,self.radius*l[1]/rho,self.height];
        let d = sub(l,near);
        let dist = norm(d);
        if !(dist > 0.) { return None }
        Some((dist-self.r,pose.vector(self.ring.frame.dir(scale(d,1./dist))),q))
    }

    /// **How the sheet's point at `(θ, t)` stands under the sweep** (`depth::cover`, the certified
    /// march, to `within`).
    pub fn reading(&self,side: f64,theta: f64,t: f64,within: f64) -> Option<Reading> {
        let p = self.point(side,theta,t)?;
        self.cover(p.x,t,within)
    }

    /// **How the point `x`, its own instant `own`, stands under the sweep**, to `within`.
    pub fn cover(&self,x: V,own: f64,within: f64) -> Option<Reading> {
        crate::util::context::count(crate::util::context::Count::Covers,1);
        if let Some(r) = self.certified(x,own,within) { return Some(r) }
        super::depth::cover(self.ring,self.path,self.roll,x,own,0.,within).ok()
    }
}

/// **A chart's rates over a cell** (`Depth::rates_over`): its two rates at the middle, the cell's half
/// widths, the second order's bound on what the chart's spine (or the end pose's torus) bends away
/// over the cell, the sheet's normal's turn over it (nought on an end pose: its point is its own),
/// and the cell's reach in space.
struct Over { rates: [V;2],h: [f64;2],second: f64,turn: f64,reach: f64 }

impl Over {
    /// What `n · (x(u) − x(m))` may stand from nought over the cell for the unit `n`: its spine's
    /// first order at the middle, the bend, and on a sheet the tube's normal's turn `δ`,
    /// `r (min_± |n ∓ N| δ + δ²/2)` (`N(m) · (N(u) − N(m)) = −|N(u) − N(m)|²/2`).
    fn lambda(&self,n: V,normal: V,r: f64) -> f64 {
        let side = norm(sub(n,normal)).min(norm(add(n,normal)));
        dot(n,self.rates[0]).abs()*self.h[0]+dot(n,self.rates[1]).abs()*self.h[1]+self.second
            +r*(side*self.turn+0.5*self.turn*self.turn)
    }
}

/// **A chart of the tube road**: a sheet `X±` over `(θ, t)` (`Sheet(±1)`), the tool posed at an
/// end of the roll over `(θ, ψ)` (`End(0)` the start, `End(1)` the end), `ψ` round its tube from
/// the outward way about the ring's axis toward its own, or the collar about the pinch over
/// `(ψ, ρ)` (`Collar`, `Pinch`), or a band about a near miss of a whole-touch over `(τ, η)`, the
/// sheet on `side` read over it (`Band(k, side)`, the tube's band `k`: `band::Band`).
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Chart { Sheet(f64),End(usize),Collar(usize),Band(usize,f64) }

impl Tube<'_> {
    /// The chart's rectangle of parameters.
    pub fn rect(&self,c: Chart) -> crate::zero_set::Rect {
        match c {
            Chart::Sheet(_) => [[0.,TAU],self.roll],Chart::End(_) => [[0.,TAU],[0.,TAU]],
            Chart::Collar(k) => { let r = self.pinches[k].rho; [[0.,TAU],[-r,r]] }
            Chart::Band(k,_) => self.bands[k].rect(),
        }
    }

    /// The instant a chart's point is its own at.
    pub fn own(&self,c: Chart,uv: [f64;2]) -> f64 {
        match c {
            Chart::Sheet(_) => uv[1],Chart::End(k) => self.roll[k],
            Chart::Collar(k) => self.pinches[k].collar.place(uv[0],uv[1]).map_or(f64::NAN,|p| p[1]),
            Chart::Band(k,_) => self.bands[k].place(uv)[1],
        }
    }

    /// **The chart's point at `uv`**, its two rates and a unit normal: a sheet's (`point`, its
    /// spine's normal), the posed tool's in closed form (its outward normal), or the collar's
    /// (`collar_at`).
    pub fn at(&self,c: Chart,uv: [f64;2]) -> Option<Point> {
        match c {
            Chart::Sheet(side) => self.point(side,uv[0],uv[1]),
            Chart::End(k) => {
                let m = self.path.at(self.roll[k]).ok()?;
                let ((s,co),(sp,cp)) = (uv[0].dsin_cos(),uv[1].dsin_cos());
                let f = &self.ring.frame;
                let (er,et,ez) = (f.dir([co,s,0.]),f.dir([-s,co,0.]),f.z);
                let n = add(scale(er,cp),scale(ez,sp));
                let x = add(f.at([self.radius*co,self.radius*s,self.height]),scale(n,self.r));
                Some(Point {x:m.point(x),x_th:m.vector(scale(et,self.radius+self.r*cp)),
                    x_t:m.vector(scale(add(scale(er,-sp),scale(ez,cp)),self.r)),n:m.vector(n),area:1.})
            }
            Chart::Collar(k) => self.collar_at(k,uv[0],uv[1]),
            Chart::Band(k,side) => self.band_at(&self.bands[k],side,uv),
        }
    }

    fn sheet_side(&self,uv: [f64;2],at: impl FnOnce() -> Option<Point>) -> Option<f64> {
        if self.pinches.iter().any(|p| p.deep(uv)) { return None }
        if self.band_holding(uv).is_some_and(|(b,q)| b.deep(q)) { return None }
        let p = at()?;
        Some(dot(cross(p.x_th,p.x_t),p.n)/p.area)
    }

    /// **Which side of a chart can bound the sweep**, positive there: on a sheet its Jacobian `J`
    /// (beyond its cuspidal edge the instants beside hold it); on an end pose the part moving out
    /// of the sweep — at the start the part the motion leaves behind (`n · v < 0`), at the end the
    /// part leading (`n · v > 0`), read against the point's speed — the rest held by the instants
    /// inside the roll. Nought on its contact circles, the sheets' rims. A sheet's points deep in
    /// the pinch's hole (`Pinch::deep`) are the collar's, not the sheet's (none): it is read on
    /// across the hole's rim, which as an inner edge stops the tracer, so its exit there is settled
    /// on the field; on the collar its own side (`collar_side`).
    pub fn side(&self,c: Chart,uv: [f64;2]) -> Option<f64> {
        match c {
            Chart::Sheet(side) => {
                self.sheet_side(uv,|| self.point(side,uv[0],uv[1]))
            }
            Chart::Collar(k) => self.collar_side(k,uv[0],uv[1]),
            // (a band's chart read inside its seam alone: `Band::beyond`)
            Chart::Band(k,side) => {
                let b = &self.bands[k];
                if b.beyond(uv) { return None }
                self.band_side(b,side,uv)
            }
            Chart::End(k) => {
                let m = self.path.at(self.roll[k]).ok()?;
                let p = self.at(c,uv)?;
                let q = m.inverse().point(p.x);
                let v = m.velocity(q);
                let speed = norm(v);
                (speed > 0.).then(|| if k == 0 { -1. } else { 1. }*dot(p.n,v)/speed)
            }
        }
    }
}

/// **The far cover's depth over a chart, as a field** (`zero_set::Field`): the chart's points by
/// their parameters, each read by `depth::cover` to `within` against its own instant — the value the
/// far cover's depth, what it was read at its `Cover` (the covering instant and the tool's point
/// there). Not defined where the chart cannot bound the sweep (`Tube::side` at or below nought),
/// where the neighbours hold it (`Near`), or where nothing else covers it (`Alone`). Its gradient
/// is the envelope theorem's: the covering instant's distance gradient against the chart's rates,
/// each in closed form.
pub struct Depth<'a> { pub tube: &'a Tube<'a>,pub chart: Chart,pub within: f64,pub holes: &'a [Disc] }

impl Depth<'_> {
    /// The chart's point where it can bound the sweep, with its rates.
    fn kept(&self,uv: [f64;2]) -> Option<Point> {
        if self.holes.iter().any(|d| d.side(uv) <= 0.) { return None }
        let p = self.tube.at(self.chart,uv)?;
        let side = match self.chart {
            Chart::Sheet(_) => self.tube.sheet_side(uv,|| Some(p)),
            _ => self.tube.side(self.chart,uv),
        };
        (side? > 0.).then_some(p)
    }

    /// The least of the tool's depth at the point about the covering instant `from` names: over the
    /// stretch of the roll a quarter of the ring's thickness long in the point's motion either side
    /// of it (the feature `cover` steps by), within the roll and short of the point's own instant
    /// by half the way to it (its own contact, nought there, is no cover) — `depth::Covered`'s.
    fn along_point(&self,uv: [f64;2],p: &Point,from: &Cover) -> Option<Value<Cover>> {
        let [a,b] = self.tube.roll;
        let domain = crate::util::interval::Interval::new(a,b).ok()?;
        let speed = self.tube.path.inverse_point_speed_bound(p.x,domain).ok()?;
        let reach = if speed > 0. { 0.25*self.tube.ring.thickness/speed } else { b-a };
        let (mut lo,mut hi) = ((from.at-reach).max(a),(from.at+reach).min(b));
        let own = self.tube.own(self.chart,uv);
        // (the stretch's end cut toward the own instant, if it is)
        let mut cut = None;
        if own >= lo && own <= hi { if from.at > own { lo = 0.5*(own+from.at); cut = Some(lo) } else { hi = 0.5*(own+from.at); cut = Some(hi) } }
        let d = |t: f64| self.tube.depth_at(p.x,t).map_or(f64::INFINITY,|r| r.0);
        let mut t = if hi > lo {
            super::torus::Orbit::new(self.tube,p.x).and_then(|o| o.minimum(lo,hi))
                .unwrap_or_else(|| golden(&d,lo,hi))
        } else { from.at };
        // (a least at that cut, to the rounding of the roll, is no basin of another instant: `d`
        // falls there toward the own instant, its own contact's slope. The cover continued has
        // closed on the point's own instant — the double curve's two instants meeting, its end —
        // and it ends; read on, each corrector's pass would halve the way again, and the far cover
        // slide into the own contact, nought everywhere on the sheet: a phantom branch)
        if cut.is_some_and(|c| (t-c).abs() <= HALF_READ*(b-a)) { return None }
        // (an end of the roll the stretch reaches read there too — the pose there may hold the
        // least, on its boundary: past the point's own contact, climbing toward that end, `d` is
        // no single basin over the stretch, and the golden section may settle on the climb)
        for e in [a,b] { if (e == lo || e == hi) && d(e) <= d(t) { t = e } }
        self.value(p,t)
    }

    /// **A cover's own least**, continued to the point `uv` from `from`: the least of the depth
    /// within `reach` of `from`'s instant — where it is a basin's, at the roll's end or inside that
    /// stretch, and not the slope toward another at its edge (none then). What `along` reads over its
    /// feature's stretch may hold two basins, and gives the deeper: at a triple point the two are
    /// alike, and either cover was read as the other.
    pub(crate) fn within_reach(&self,uv: [f64;2],from: &Cover,reach: f64) -> Option<Value<Cover>> {
        let p = self.kept(uv)?;
        let [a,b] = self.tube.roll;
        let (mut lo,mut hi) = ((from.at-reach).max(a),(from.at+reach).min(b));
        // (short of the point's own instant by half the way, as `along` stops: its own contact is no cover)
        let own = self.tube.own(self.chart,uv);
        if own >= lo && own <= hi { if from.at > own { lo = 0.5*(own+from.at) } else { hi = 0.5*(own+from.at) } }
        let d = |t: f64| self.tube.depth_at(p.x,t).map_or(f64::INFINITY,|r| r.0);
        let mut t = super::torus::Orbit::new(self.tube,p.x).and_then(|o| o.minimum(lo,hi)).unwrap_or_else(|| golden(&d,lo,hi));
        for e in [a,b] { if (e == lo || e == hi) && d(e) <= d(t) { t = e } }
        let edge = |e: f64| (t-e).abs() <= THIRD_READ*(b-a);
        if edge(lo) && lo > a || edge(hi) && hi < b { return None }
        self.value(&p,t)
    }

    fn value(&self,p: &Point,at: f64) -> Option<Value<Cover>> {
        let (depth,g,point) = self.tube.depth_and_point(p.x,at)?;
        Some(Value {f:depth,grad:Some([dot(g,p.x_th),dot(g,p.x_t)]),at:Cover {depth,at,point,piece:0}})
    }

    /// **A chart's rates over a cell, bounded** (`second_order`'s, and `Depth::bound`'s reach): the
    /// cell's reach in space from its middle, and what `n · Δ` may lose over it for a unit `n`
    /// (`lambda(n)`, its parts). None off a sheet or an end pose, inside the pinch's hole or a
    /// band's, or where the motion gives no rates.
    fn rates_over(&self,c: crate::zero_set::Rect) -> Option<Over> {
        let tube = self.tube;
        if !tube.pinches.is_empty() || !tube.bands.is_empty() || !self.holes.is_empty() { return None }
        let Rates {spin:o,jet:[v,a,j3,j4]} = tube.rates?;
        let (rr,r) = (tube.radius,tube.r);
        let mid = [0.5*(c[0][0]+c[0][1]),0.5*(c[1][0]+c[1][1])];
        let (dth,dt) = (0.5*(c[0][1]-c[0][0]),0.5*(c[1][1]-c[1][0]));
        match self.chart {
            Chart::Sheet(_) => {
                let sp = tube.spine(mid[0],mid[1])?;
                // (the spine's normal `n` and its rates over the cell, as `jacobian_bound` reads them:
                // `|S_t|` and `|S_tt|` over the cell from the middle's by their own rates, the
                // middle's `S_tt` a difference, its truncation and rounding added)
                let h = THIRD_READ*(tube.roll[1]-tube.roll[0]);
                let off = h*h*j4/6.+16.*f64::EPSILON*v/h;
                let vs = (norm(sp.s_t)+o*rr*dth+a*dt).min(v);
                let acc = (norm(sp.s_tt)+off+o*o*rr*dth+j3*dt).min(a);
                let w = norm(cross(sp.s_th,sp.s_t));
                let (nth,nt) = (rr*vs+o*rr*rr,o*rr*vs+rr*acc);
                let wlo = w-nth*dth-nt*dt;
                if !(wlo > 0.) { return None }
                Some(Over {rates:[sp.s_th,sp.s_t],h:[dth,dt],second:0.5*(rr*dth*dth+2.*o*rr*dth*dt+acc*dt*dt),
                    turn:(nth*dth+nt*dt)/wlo,reach:(rr+r*nth/wlo)*dth+(vs+r*nt/wlo)*dt})
            }
            // (an end pose's torus over `(θ, ψ)`: `|X_θ| ≤ R + r`, `|X_ψ| = r`, `|X_θθ| ≤ R + r`,
            // `|X_θψ| ≤ r`, `|X_ψψ| = r`)
            Chart::End(_) => {
                let p = tube.at(self.chart,mid)?;
                Some(Over {rates:[p.x_th,p.x_t],h:[dth,dt],second:0.5*((rr+r)*dth*dth+2.*r*dth*dt+r*dt*dt),turn:0.,
                    reach:(rr+r)*dth+r*dt})
            }
            _ => None,
        }
    }

    /// A cell beside a near miss can be much wider than the gap. At the covering
    /// instant, keeping the middle's closest core point gives an upper bound on
    /// the distance anywhere on the cell. With displacement Δ and normal n,
    /// g_new² ≤ g² + 2g n·Δ + |Δ|², hence g_new ≤ g + λ + reach²/(2g).
    /// For the other direction, bound the whole cell jointly with each time
    /// interval on the middle's far stretches (see cover and lean/GlobalTrim.lean).
    fn second_order(&self,c: crate::zero_set::Rect,over: &Over,pm: &Point,cv: Cover) -> Option<(f64,f64)> {
        let tube = self.tube;
        let mid = [0.5*(c[0][0]+c[0][1]),0.5*(c[1][0]+c[1][1])];
        let (_,nc) = tube.depth_at(pm.x,cv.at)?;
        let rounding = 16.*f64::EPSILON*(norm(pm.x)+tube.ring.size);
        let g = cv.depth+tube.r;
        if !(g > 0.) { return None }
        let ceiling = cv.depth+over.lambda(nc,pm.n,tube.r)+0.5*over.reach*over.reach/g+rounding;
        if ceiling < 0. { return Some((f64::MIN,ceiling)) }
        let own = tube.own(self.chart,mid);
        let out = tube.far_floor(pm,own,self.within,over)?-rounding;
        Some((out,f64::MAX))
    }

    /// How the chart's point at `uv` stands under the sweep (`depth::cover`).
    pub fn reading(&self,uv: [f64;2]) -> Option<(Point,Reading)> {
        let p = self.kept(uv)?;
        // On a band the sheet turns through nearly a half circle in a
        // narrow interval. A shallow second basin can end on the rim of
        // a swallowtail disc. Reserve three quarters of the tolerance
        // for tracing that crossing instead of spending it on depth.
        let within = if matches!(self.chart,Chart::Band(..)) { 0.25*self.within } else { self.within };
        let r = self.tube.cover(p.x,self.tube.own(self.chart,uv),within)?;
        Some((p,r))
    }
}

impl Field for Depth<'_> {
    type At = Cover;
    /// The far cover's least: `depth::cover`'s reading, or, where that reading's error over the
    /// depth's slope in space would stand its zero past `within`, the basin the reading names
    /// settled as `along` settles a branch. `cover` reads the least only to `within`, its instant
    /// anywhere the depth is within that of the least, and the zero set is read in space, `f` over
    /// its slope: where the cover meets the chart at a grazing angle the slope is small, and the
    /// reading stands its zero off by its error over the slope — the near-orthogonal tumble's end
    /// torus, 8.8e-4 a unit from parallel to the start torus, read at the roll's end where the
    /// least lies 3.9e-5 short of it and 1.7e-8 deeper, stood its zero on the rim 1.9e-5 off the
    /// branch the march follows, and no step left it. Elsewhere the reading stands: settled
    /// everywhere, a least within the rounding of the roll's end read as an instant just inside
    /// it, the cover passing from the end pose to a sheet there, and the half turn's switch beside
    /// its rim read on the wrong side of it.
    fn least(&self,uv: [f64;2]) -> Option<Value<Cover>> {
        match self.reading(uv)? {
            (p,Reading::Far(c)) => {
                let read = self.value(&p,c.at)?;
                let Some(v) = self.along_point(uv,&p,&c).filter(|v| v.f < read.f) else { return Some(read) };
                // (the slope in space, `√(∇ᵀ G⁻¹ ∇)`, the lesser of the two readings')
                let (e,f,g) = (dot(p.x_th,p.x_th),dot(p.x_th,p.x_t),dot(p.x_t,p.x_t));
                let det = e*g-f*f;
                let slope = |d: Option<[f64;2]>| d.map_or(0.,|d| ((g*d[0]*d[0]-2.*f*d[0]*d[1]+e*d[1]*d[1])/det).max(0.).sqrt());
                let s = slope(read.grad).min(slope(v.grad));
                if det > 0. && read.f-v.f > self.within*s { Some(v) } else { Some(read) }
            }
            _ => None,
        }
    }

    fn along(&self,uv: [f64;2],from: &Cover) -> Option<Value<Cover>> {
        self.along_point(uv,&self.kept(uv)?,from)
    }

    /// The chart's point and rates; on a sheet inside the pinch's hole the net's (`Tube::net_point`,
    /// its rates by differences): the sheet's own map is a cone point at the pinch, where a cell
    /// holding it keeps a reach of the tube's size however it is halved, and the search asked four
    /// million cells of the forward member.
    fn surface(&self,uv: [f64;2]) -> (V,V,V) {
        if let Chart::Sheet(side) = self.chart {
            if self.tube.pinch_holding(uv).is_some() || self.tube.band_holding(uv).is_some() {
                let [h,k] = self.tube.steps(self.chart);
                let x = |a: f64,b: f64| self.tube.net_point(side,a,b).unwrap_or([f64::NAN;3]);
                let d = |a: V,b: V,e: f64| scale(sub(a,b),0.5/e);
                return (x(uv[0],uv[1]),d(x(uv[0]+h,uv[1]),x(uv[0]-h,uv[1]),h),d(x(uv[0],uv[1]+k),x(uv[0],uv[1]-k),k))
            }
        }
        match self.tube.at(self.chart,uv) { Some(p) => (p.x,p.x_th,p.x_t),None => ([f64::NAN;3],[f64::NAN;3],[f64::NAN;3]) }
    }

    /// **The depth's bound over a cell**: the tool's depth at each instant is 1-Lipschitz in space,
    /// so where the same basins of the roll cover the cell the far cover's depth lies within the
    /// cell's reach of its value at its middle: the middle's far cover less the reach (the greatest
    /// distance from the middle's point to the corners' and sides' middles', as `zero_set` reads a
    /// reach), one certified cover a cell where nine were read — the half turn's sheet `−` traced in
    /// 13.6 s, not 32.7. Where nothing else covers the middle (`Alone`) there is no far cover to
    /// bound from: the nine are read, their least far cover less their spread, all nine `Alone` read
    /// clear — sampled evidence, not proof: a cover born and dying between the nine is missed, as the
    /// search's sampling would miss it. Above, where the middle is covered deeper than the reach,
    /// the middle's far cover plus the reach (its covering instant holds the whole cell, so it is
    /// past each point's own contact): so a run of a rim or a cell covered through is cleared, where
    /// the full turn's rim at its start, covered for a stretch, was halved to the tolerance and every
    /// piece of it touched. None where a point is not kept or the middle's neighbours hold it (the
    /// cell meets the chart's edge).
    fn bound(&self,c: crate::zero_set::Rect) -> Option<crate::zero_set::Bound> {
        // (a band's cell wider than `BAND_BOUNDED` of `τ` is not bounded: across the line the sheet
        // swings half round the tube within a few of `τ`, between the nine points the reach is read
        // at — the reverse's whole chart was cleared at once, its middle covered deeper than that)
        if let Chart::Band(..) = self.chart { if c[0][1]-c[0][0] > BAND_BOUNDED { return None } }
        // (the middle's cover read, the others' points only for the reach)
        let mid = [0.5*(c[0][0]+c[0][1]),0.5*(c[1][0]+c[1][1])];
        let (pm,rm) = self.reading(mid)?;
        let mut xs = Vec::with_capacity(9);
        for i in 0..3 { for j in 0..3 {
            let uv = [c[0][0]+(c[0][1]-c[0][0])*i as f64/2.,c[1][0]+(c[1][1]-c[1][0])*j as f64/2.];
            xs.push(self.kept(uv)?.x);
        } }
        // (read at the nine points, and where the chart's rates bound it, no less than that bound:
        // the nine's chords fall short of the cell's arcs)
        let reach = xs.iter().map(|x| crate::util::space::distance(*x,pm.x)).fold(0.,f64::max);
        let over = self.rates_over(c);
        let reach = over.as_ref().map_or(reach,|r| reach.max(r.reach));
        // (where the middle is held below nought deeper than the reach, the covering instant holds
        // every point of the cell: its depth there, 1-Lipschitz, is below nought, so that instant
        // lies past each point's own contact and the far cover is at most it)
        let mut hi = match rm { Reading::Far(cv) if cv.depth+reach < 0. => cv.depth+reach,_ => f64::MAX };
        let lo = match rm {
            // (the reading is the least to `within` only: the least may lie that far below it)
            Reading::Far(cv) if cv.depth-self.within-reach > 0. || hi < 0. => cv.depth-self.within-reach,
            // (else, on a sheet, the depth's second order along it: `second_order`)
            Reading::Far(cv) => {
                let lipschitz = cv.depth-self.within-reach;
                match over.as_ref().and_then(|o| self.second_order(c,o,&pm,cv)) {
                    Some((l,h)) => { hi = hi.min(h); l.max(lipschitz) }
                    None => lipschitz,
                }
            }
            Reading::Near => return None,
            // (nothing else covers the middle: the nine read, as evidence)
            Reading::Alone => {
                let mut least = f64::INFINITY;
                for i in 0..3 { for j in 0..3 {
                    let uv = [c[0][0]+(c[0][1]-c[0][0])*i as f64/2.,c[1][0]+(c[1][1]-c[1][0])*j as f64/2.];
                    match self.reading(uv)?.1 { Reading::Far(cv) => least = least.min(cv.depth),Reading::Alone => {},Reading::Near => return None }
                } }
                let all = xs.iter().flat_map(|x| xs.iter().map(move |y| crate::util::space::distance(*x,*y))).fold(0.,f64::max);
                if least.is_finite() { least-all } else { all }
            }
        };
        Some(crate::zero_set::Bound {value:crate::util::interval::Iv::new(lo,hi),grad:None})
    }
}

/// **Where a chart stops bounding the sweep, as a field**: `Tube::side` over its parameters — on a
/// sheet its cuspidal edge, on an end pose its contact circles. Its metric on a sheet is the
/// spine's (the sheet's own is singular on the edge), its gradient by differences.
pub struct Edge<'a> { pub tube: &'a Tube<'a>,pub chart: Chart }

impl Field for Edge<'_> {
    type At = ();
    fn least(&self,uv: [f64;2]) -> Option<Value<()>> {
        let grad = match self.chart {
            Chart::Sheet(side) => self.tube.jacobian_gradient(side,uv[0],uv[1]),Chart::End(_) => None,
            Chart::Collar(_) | Chart::Band(..) => self.tube.side_gradient(self.chart,uv),
        };
        Some(Value {f:self.tube.side(self.chart,uv)?,grad,at:()})
    }
    fn along(&self,uv: [f64;2],_: &()) -> Option<Value<()>> { self.least(uv) }
    fn bound(&self,c: crate::zero_set::Rect) -> Option<crate::zero_set::Bound> {
        match self.chart {
            Chart::Sheet(side) => self.tube.jacobian_bound(side,c),Chart::End(k) => self.tube.contact_bound(k,c),
            Chart::Collar(_) | Chart::Band(..) => None,
        }
    }
    fn surface(&self,uv: [f64;2]) -> (V,V,V) {
        let s = match self.chart {
            Chart::Sheet(_) | Chart::Band(..) => self.tube.spine_on(self.chart,uv),
            Chart::End(_) => self.tube.at(self.chart,uv).map(|p| (p.x,p.x_th,p.x_t)),
            Chart::Collar(k) => self.tube.collar_metric(k,uv[0],uv[1]),
        };
        s.unwrap_or(([f64::NAN;3],[f64::NAN;3],[f64::NAN;3]))
    }
}

impl Tube<'_> {
    /// **The sign of a sheet's Jacobian over a cell of its parameters, proved** (the cuspidal edges'
    /// bound, `Edge::bound`): `J = det(I − s r II)/det I` (`I`, `II` the spine's fundamental forms,
    /// `s` the side), so with `n = S_θ × S_t`, `w = |n|`, and `II'` the second form read against `n`
    /// (`S_θθ · n`, `S_θt · n`, `S_tt · n`), `J = det Q / w⁴` for the symmetric
    /// `Q = w I − s r II'`. At the cell's middle `Q` is read, and each entry's rates over the cell are
    /// bounded by the core circle's (`R` its radius; `Ω`, `V`, `A`, `J₃` the motion's spin and the
    /// circle's speed, acceleration and jerk, `Rates`): `|S_θ| = |S_θθ| = |S_θθθ| = R`,
    /// `|S_θt|, |S_θθt| ≤ ΩR`, `|S_θtt| ≤ Ω²R`, `|S_t| ≤ V`, `|S_tt| ≤ A`, `|S_ttt| ≤ J₃`, and so
    /// `|n| ≤ RV`, `|n_θ| ≤ RV + ΩR²`, `|n_t| ≤ ΩRV + RA`, each product's rate by the product rule.
    /// Each entry then moves over the cell by at most its rates times the cell's half widths, and
    /// `Q`'s eigenvalues by at most that change's Frobenius norm `δ` (Weyl): where the middle's
    /// least eigenvalue stands above `δ`, `Q` is definite over the cell and `J > 0`; where its least
    /// stands below `−δ` and its greatest above `δ`, `Q` is indefinite and `J < 0` — each with `J`'s
    /// enclosure from `w`'s over the cell. (The middle's `S_tt`, a central difference, is off by at
    /// most its truncation `h² J₄/6` and its rounding: both added to `δ`.) None where neither is
    /// proved, the spine may be singular over the cell, or the motion gives no bound.
    pub fn jacobian_bound(&self,side: f64,c: crate::zero_set::Rect) -> Option<crate::zero_set::Bound> {
        let Rates {spin:o,jet:[v,a,j3,j4]} = self.rates?;
        let (rr,r) = (self.radius,self.r);
        let mid = [0.5*(c[0][0]+c[0][1]),0.5*(c[1][0]+c[1][1])];
        let (dth,dt) = (0.5*(c[0][1]-c[0][0]),0.5*(c[1][1]-c[1][0]));
        let sp = self.spine(mid[0],mid[1])?;
        let n = cross(sp.s_th,sp.s_t);
        let w = norm(n);
        let (e,f,g) = (dot(sp.s_th,sp.s_th),dot(sp.s_th,sp.s_t),dot(sp.s_t,sp.s_t));
        let k = side*r;
        let q = [w*e-k*dot(sp.s_thth,n),w*f-k*dot(sp.s_tht,n),w*g-k*dot(sp.s_tt,n)];
        // (the middle's `S_tt`'s difference: `spine`'s step, its truncation and its rounding)
        let h = THIRD_READ*(self.roll[1]-self.roll[0]);
        let off = h*h*j4/6.+16.*f64::EPSILON*v/h;
        // the rates over the cell, each bounded from the middle's value by its own rates
        let st = norm(sp.s_t);
        let vs = (st+o*rr*dth+a*dt).min(v);
        let acc = (norm(sp.s_tt)+off+o*o*rr*dth+j3*dt).min(a);
        let (nth,nt) = (rr*vs+o*rr*rr,o*rr*vs+rr*acc);
        let (wlo,whi) = (w-nth*dth-nt*dt,(w+nth*dth+nt*dt).min(rr*vs));
        if !(wlo > 0. && st > 0.) { return None }
        let nb = whi;
        let (fth,ft) = (rr*vs+o*rr*rr,o*rr*vs+rr*acc);
        let (gth,gt) = (2.*o*rr*vs,2.*acc*vs);
        let d11 = (nth*rr*rr+r*(rr*nb+rr*nth))*dth+(nt*rr*rr+r*(o*rr*nb+rr*nt))*dt;
        let d12 = (nth*rr*vs+nb*fth+r*(o*rr*nb+o*rr*nth))*dth+(nt*rr*vs+nb*ft+r*(o*o*rr*nb+o*rr*nt))*dt;
        let d22 = (nth*vs*vs+nb*gth+r*(o*o*rr*nb+acc*nth))*dth+(nt*vs*vs+nb*gt+r*(j3*nb+acc*nt))*dt+r*off*nb;
        // where the tube is thin beside the spine's bending, the plainer test: `I ⪰ λ Id` with
        // `λ ≥ W/(E + G)` (`λ λ' = W`, `λ' ≤ E + G`), so `P = I − (s r/w) II'` is definite where
        // `λ > r |II'|/w` over the cell, `|II'|` its Frobenius norm, each entry bounded from the
        // middle's by its rates (`Q`'s own less the first form's); and `J = det P / W ≥ m²/w²`
        if r > 0. {
            let (l,m,nn) = (dot(sp.s_thth,n).abs(),dot(sp.s_tht,n).abs(),dot(sp.s_tt,n).abs());
            let dl = (rr*nb+rr*nth)*dth+(o*rr*nb+rr*nt)*dt;
            let dm = (o*rr*nb+o*rr*nth)*dth+(o*o*rr*nb+o*rr*nt)*dt;
            let dn = (o*o*rr*nb+acc*nth)*dth+(j3*nb+acc*nt)*dt+off*nb;
            let second = ((l+dl).powi(2)+2.*(m+dm).powi(2)+(nn+dn).powi(2)).sqrt();
            let margin = wlo*wlo/(rr*rr+vs*vs)-r*second/wlo;
            if margin > 0. {
                return Some(crate::zero_set::Bound {value:crate::util::interval::Iv::new(margin*margin/(whi*whi),f64::MAX),grad:None})
            }
        }
        // (read in the parameters scaled by the middle's rates, `diag(1/R, 1/|S_t|)`: a congruence,
        // so definiteness is kept, and `Q`'s two ways weighed alike)
        let (u1,u2) = (1./rr,1./st);
        let q = [q[0]*u1*u1,q[1]*u1*u2,q[2]*u2*u2];
        let (d11,d12,d22) = (d11*u1*u1,d12*u1*u2,d22*u2*u2);
        let delta = (d11*d11+2.*d12*d12+d22*d22).sqrt();
        let half = 0.5*(q[0]+q[2]);
        let spread = (0.5*(q[0]-q[2])).dhypot(q[1]);
        let (least,most) = (half-spread,half+spread);
        // (`J = det Q / w⁴`, `det Q` the scaled one's times `R² |S_t|²`)
        let scale = rr*rr*st*st/whi.powi(4);
        let value = if least > delta {
            let l = least-delta;
            crate::util::interval::Iv::new(l*l*scale,f64::MAX)
        } else if least < -delta && most > delta {
            crate::util::interval::Iv::new(-f64::MAX,(least+delta)*(most-delta)*scale)
        } else { return None };
        Some(crate::zero_set::Bound {value,grad:None})
    }
}

impl Tube<'_> {
    /// **The sign of an end pose's `Tube::side` over a cell of its `(θ, ψ)`, proved** (its contact
    /// circles' bound): the side is `± n · v / |v|`, `n` the posed tool's unit normal and `v` the
    /// motion's velocity at its point, so its sign is `g = ± n · v`'s. Over the cell `g` moves from
    /// the middle's by at most its rates times the half widths: `|n_θ| ≤ 1`, `|n_ψ| = 1`,
    /// `|x_θ| ≤ R + r`, `|x_ψ| = r`, and `v`, affine in the point, turns with it by the motion's spin
    /// `Ω` at most (`|v_θ| ≤ Ω (R + r)`, `|v_ψ| ≤ Ω r`), `|v|` over the cell at most the middle's
    /// plus those. Where `g` keeps its sign the side is enclosed (`g` over the greatest `|v|`). None
    /// where it is not proved or the motion gives no bound.
    pub fn contact_bound(&self,k: usize,c: crate::zero_set::Rect) -> Option<crate::zero_set::Bound> {
        let o = self.rates?.spin;
        let mid = [0.5*(c[0][0]+c[0][1]),0.5*(c[1][0]+c[1][1])];
        let (dth,dps) = (0.5*(c[0][1]-c[0][0]),0.5*(c[1][1]-c[1][0]));
        let m = self.path.at(self.roll[k]).ok()?;
        let p = self.at(Chart::End(k),mid)?;
        let v = m.velocity(m.inverse().point(p.x));
        let g = if k == 0 { -1. } else { 1. }*dot(p.n,v);
        let (big,r) = (self.radius+self.r,self.r);
        let vmax = norm(v)+o*big*dth+o*r*dps;
        let spread = (vmax+o*big)*dth+(vmax+o*r)*dps;
        let value = if g > spread { crate::util::interval::Iv::new((g-spread)/vmax,f64::MAX) }
            else if g < -spread { crate::util::interval::Iv::new(-f64::MAX,(g+spread)/vmax) } else { return None };
        Some(crate::zero_set::Bound {value,grad:None})
    }
}

/// The golden-section least of `f` over `[lo, hi]`, to the rounding of the roll.
fn golden(f: &dyn Fn(f64) -> f64,mut lo: f64,mut hi: f64) -> f64 {
    let g = 0.5*(5f64.sqrt()-1.);
    // Golden section retains one interior site in exact arithmetic.
    // Recomputing its parameter sometimes rounds differently. Reuse
    // the expensive depth only when the bits actually match.
    let mut saved = None;
    loop {
        let (x1,x2) = (hi-g*(hi-lo),lo+g*(hi-lo));
        if !(x1 > lo && x2 < hi && x1 < x2) { break }
        let read = |x: f64| match saved {
            Some((bits,d)) if bits == x.to_bits() => d,
            _ => f(x),
        };
        let (d1,d2) = (read(x1),read(x2));
        if d1 < d2 { hi = x2; saved = Some((x1.to_bits(),d1)) }
        else { lo = x1; saved = Some((x2.to_bits(),d2)) }
    }
    0.5*(lo+hi)
}

/// **A field's zero set over a chart's whole rectangle**: traced over the rectangle cut in two
/// across each parameter that runs a whole turn (`periodic`), each part searched for closed curves
/// too (`zero_set::trace`; its search once read a cell's longer way between its sides' ends, which
/// over a whole turn are one point, and is mended, the halves kept for their seeds across the cuts)
/// — and the pieces of every part
/// returned (a curve across a cut in two, each ending on the rim there), with each part's search.
/// Inner edges (`edges`, polylines in the parameters) are given to each part as their runs inside
/// it, each with its own side function (`sides`, one an edge: a march's exit across an edge is
/// solved on that edge's side alone — on the least of them all, a step from the pinch's rim that
/// passed the fold beside it was read as leaving across the rim where it began, and the forward
/// member's sliver run beside its fold never left the rim); seeds to the part holding them, each
/// brought into the turn.
#[allow(clippy::too_many_arguments,clippy::type_complexity)]
pub(crate) fn round<F: Field>(field: &F,rect: crate::zero_set::Rect,periodic: [bool;2],seeds: &[[f64;2]],edges: &[Vec<[f64;2]>],
    sides: &[&dyn Fn([f64;2]) -> f64],tol: f64,feature: f64) -> Result<(Vec<crate::zero_set::Piece<F::At>>,Vec<crate::zero_set::Search>),KernelError> {
    let cut = |k: usize| -> Vec<[f64;2]> {
        let [a,b] = rect[k];
        if periodic[k] { vec![[a,0.5*(a+b)],[0.5*(a+b),b]] } else { vec![[a,b]] }
    };
    let wrap = |s: [f64;2]| std::array::from_fn::<f64,2,_>(|k| if periodic[k] { rect[k][0]+(s[k]-rect[k][0]).rem_euclid(rect[k][1]-rect[k][0]) } else { s[k] });
    let parts: Vec<crate::zero_set::Rect> = cut(0).into_iter().flat_map(|wu| cut(1).into_iter().map(move |wv| [wu,wv])).collect();
    let part = |[wu,wv]: crate::zero_set::Rect,seeds: &[[f64;2]]| {
        let inside = |s: &[f64;2]| s[0] >= wu[0] && s[0] <= wu[1] && s[1] >= wv[0] && s[1] <= wv[1];
        // (a seed standing in the part as it is, on the turn's end `2π`, is not brought to its start)
        let mine: Vec<[f64;2]> = seeds.iter().map(|&s| if inside(&s) { s } else { wrap(s) }).filter(inside).collect();
        // (each inner edge's runs inside the part, its points brought into the turn, each run a
        // polyline read at a fraction of its points' count)
        let mut lines: Vec<(Vec<[f64;2]>,usize)> = Vec::new();
        for (i,e) in edges.iter().enumerate() {
            let mut run: Vec<[f64;2]> = Vec::new();
            for &q in e {
                let q = wrap(q);
                if inside(&q) { run.push(q) } else { if run.len() >= 2 { lines.push((std::mem::take(&mut run),i)) } run.clear() }
            }
            if run.len() >= 2 { lines.push((run,i)) }
        }
        let ats: Vec<Box<dyn Fn(f64) -> [f64;2]>> = lines.iter().map(|(e,_)| {
            let e: &Vec<[f64;2]> = e;
            Box::new(move |f: f64| {
                let x = f.clamp(0.,1.)*(e.len()-1) as f64;
                let k = (x.floor() as usize).min(e.len()-2);
                let g = x-k as f64;
                [e[k][0]+(e[k+1][0]-e[k][0])*g,e[k][1]+(e[k+1][1]-e[k][1])*g]
            }) as Box<dyn Fn(f64) -> [f64;2]>
        }).collect();
        let inner: Vec<crate::zero_set::Edge> = ats.iter().zip(&lines).map(|(at,(_,i))| crate::zero_set::Edge {at:&**at,side:sides[*i]}).collect();
        crate::zero_set::trace(field,&crate::zero_set::Question {rect:[wu,wv],edges:&inner,seeds:&mine,tol,feature})
    };
    // (each part traced; a piece leaving a part across a cut seeds the parts beside it — beside a
    // seam the far cover may be read on one side only, so the cut's own sign changes miss it — and
    // a part given new seeds traced again, until none is)
    let mut given: Vec<Vec<[f64;2]>> = vec![seeds.to_vec();parts.len()];
    let mut traced: Vec<Option<crate::zero_set::Traced<F::At>>> = (0..parts.len()).map(|_| None).collect();
    let mut asked: Vec<bool> = vec![true;parts.len()];
    while let Some(k) = asked.iter().position(|&a| a) {
        asked[k] = false;
        let t = part(parts[k],&given[k])?;
        for p in &t.pieces {
            for (uv,end) in [(p.uv[0],p.ends[0]),(p.uv[p.uv.len()-1],p.ends[1])] {
                if end != crate::zero_set::End::Rim { continue }
                for (j,r) in parts.iter().enumerate() {
                    if j == k { continue }
                    let mut w = wrap(uv);
                    // (on a cut, the side of the part beside it: within the rounding of the cut)
                    let on = |x: f64,[a,b]: [f64;2]| x >= a-HALF_READ*(b-a) && x <= b+HALF_READ*(b-a);
                    let cut_k = |i: usize| periodic[i] && (uv[i] == parts[k][i][0] || uv[i] == parts[k][i][1]);
                    if !(cut_k(0) || cut_k(1)) { continue }
                    // (a turn's start is its end: a run leaving the first part at `θ = 0` goes on in the
                    // last at `2π`. Asked at nought alone, it was handed on across `π` and never across
                    // the start: seed 73 of #880's rings, a run ended there at no event)
                    for i in 0..2 { if cut_k(i) && !on(w[i],r[i]) && on(w[i]+rect[i][1]-rect[i][0],r[i]) { w[i] += rect[i][1]-rect[i][0] } }
                    if !(on(w[0],r[0]) && on(w[1],r[1])) { continue }
                    let w = [w[0].clamp(r[0][0],r[0][1]),w[1].clamp(r[1][0],r[1][1])];
                    let w = std::array::from_fn::<f64,2,_>(|i| if cut_k(i) && (w[i]-r[i][0]).abs() > (w[i]-r[i][1]).abs() { r[i][1] }
                        else if cut_k(i) { r[i][0] } else { w[i] });
                    if given[j].iter().any(|g| *g == w) { continue }
                    given[j].push(w);
                    if traced[j].is_some() { asked[j] = true }
                }
            }
        }
        traced[k] = Some(t);
    }
    let (mut pieces,mut searches) = (Vec::new(),Vec::new());
    for t in traced.into_iter().flatten() { pieces.extend(t.pieces); searches.push(t.search); }
    Ok((pieces,searches))
}

/// **Where a chart stops bounding the sweep**: `Tube::side`'s zero set over the chart's whole
/// rectangle (`round`) to `tol` in space (a sheet's spine's), `feature` its longest step — on a
/// sheet its cuspidal edges, on an end pose its contact circles.
pub fn edges(tube: &Tube,chart: Chart,tol: f64,feature: f64) -> Result<(Vec<crate::zero_set::Piece<()>>,Vec<crate::zero_set::Search>),Unbuilt> {
    let periodic = tube.periodic(chart);
    let hole = tube.hole(chart)?;
    let rims: Vec<Box<dyn Fn([f64;2]) -> f64>> = (0..hole.len()).map(|k| Box::new(move |uv: [f64;2]| tube.hole_side(chart,k,uv)) as Box<dyn Fn([f64;2]) -> f64>).collect();
    let sides: Vec<&dyn Fn([f64;2]) -> f64> = rims.iter().map(|s| &**s).collect();
    round(&trace::Saved::new(&Edge {tube,chart}),tube.rect(chart),periodic,&[],&hole,&sides,tol,feature)
        .map_err(|why| Unbuilt::Failed(why.saying(|why| format!("the tube road's chart {chart:?}: where it stops bounding the sweep: {why}"))))
}

/// **A disc of a chart's parameters about a swallowtail point**, cut from the depth's domain: an
/// ellipse in the parameters, the points within `radius` of the centre in the metric `metric` (the
/// spine's there, so `radius` is a length in space).
#[derive(Clone,Copy,Debug)]
pub struct Disc { pub at: [f64;2],pub metric: [[f64;2];2],pub radius: f64 }

impl Disc {
    /// Positive outside the disc, nought on its rim.
    pub(crate) fn side(&self,uv: [f64;2]) -> f64 {
        let d = [uv[0]-self.at[0],uv[1]-self.at[1]];
        let m = self.metric;
        (d[0]*(m[0][0]*d[0]+m[0][1]*d[1])+d[1]*(m[1][0]*d[0]+m[1][1]*d[1])).max(0.).sqrt()-self.radius
    }

    /// The rim's point at the fraction `f` of a turn: `radius L⁻ᵀ (cos, sin)`, `M = L Lᵀ`.
    pub fn rim(&self,f: f64) -> [f64;2] {
        let m = self.metric;
        let l11 = m[0][0].sqrt();
        let l21 = m[1][0]/l11;
        let l22 = (m[1][1]-l21*l21).max(0.).sqrt();
        let (s,c) = (TAU*f).dsin_cos();
        let (x,y) = (self.radius*c,self.radius*s);
        // (Lᵀ d = (x, y), Lᵀ upper triangular)
        let d1 = y/l22;
        let d0 = (x-l21*d1)/l11;
        [self.at[0]+d0,self.at[1]+d1]
    }

    /// The rim as a closed polyline of `n` chords.
    pub(crate) fn polygon(&self,n: usize) -> Vec<[f64;2]> { (0..=n).map(|k| self.rim(k as f64/n as f64)).collect() }
}

/// The widest band cell in `τ` the depth's bound is read over (`Depth::bound`): within one of `τ` the
/// sheet's swing across the line is read at its quarters by the nine points.
const BAND_BOUNDED: f64 = 1.;

/// The most grid lines a side `unexplained` reads a chart on.
const GRID_MOST: usize = 256;
/// How many times a grid edge's crossing is halved (`unexplained`): to a part in 2⁴⁰ of the edge.
const GRID_HALVINGS: usize = 40;

/// Chords a disc's rim is read in: a turn in 64, each a 64th of the disc's girth (structural: the
/// rim is an edge of the depth's domain, sampled as `zero_set` samples an inner edge).
const RIM: usize = 64;

/// **The disc about a swallowtail point `at` of a chart** inside which the depth is read as
/// nought: within it the far cover's depth is within the tolerance everywhere the rim shows — the
/// double curve's two leaves and the tail between them within the tolerance of the sheet beyond (a
/// cover clear above nought from an instant outside the disc's span of the roll is another
/// basin's, not counted), so the trim may run to the point along any path in it — its radius halved
/// from the feature size until every far cover read on its rim (`RIM` points) is within `tol`, no
/// point of the rim is farther than the feature from `at` on the sheet and it stands clear of the
/// chart's holes, by its radius where a wider one met one; refused where that asks a disc under the
/// tolerance. None where another instant holds the point inside.
pub(crate) fn disc(tube: &Tube,chart: Chart,at: [f64;2],tol: f64,feature: f64) -> Result<Option<Disc>,Unbuilt> {
    let rims = tube.hole(chart)?;
    let unread = || Unbuilt::failed(format!("the tube road: no spine at the swallowtail point {at:?}"));
    let (_,su,sv) = tube.spine_on(chart,at).ok_or_else(unread)?;
    let metric = [[dot(su,su),dot(su,sv)],[dot(su,sv),dot(sv,sv)]];
    let x = tube.at(chart,at).ok_or_else(unread)?.x;
    let field = Depth {tube,chart,within:tol,holes:&[]};
    let (mut radius,mut met) = (feature,false);
    while radius >= tol {
        let d = Disc {at,metric,radius};
        // (**no wider on the sheet than the feature**: the sheet is `S ± r N`, and beside a pinch the
        // normal turns half round while the spine, whose metric the disc is cut in, hardly moves — a
        // disc 1.9e-3 by the spine reached 0.99 along the sheet, seed 41 of #880's rings, a trim about
        // the pinch taken for one that ends at the point)
        let far = |f: f64| tube.at(chart,d.rim(f)).is_some_and(|p| crate::util::space::distance(p.x,x) > feature);
        if (0..RIM).any(|k| far(k as f64/RIM as f64)) { radius *= 0.5; continue }
        let read: Vec<Option<(Point,Reading)>> = (0..RIM).map(|k| field.reading(d.rim(k as f64/RIM as f64))).collect();
        // (**held inside by another instant** — wherever on the rim the chart can bound the sweep, a far
        // cover below nought by more than the tolerance — the point bounds nothing: the double curve it
        // ends is covered through and no trim comes near it. The rim's part past the cuspidal edge
        // bounds nothing whatever covers it, and it is there on every disc: asked of the whole rim, no
        // point was ever held, and seven of #880's rings were refused by points 0.012 to 0.4 deep)
        let bounds = |k: usize| tube.side(chart,d.rim(k as f64/RIM as f64)).is_none_or(|j| j > 0.);
        let covered = |k: usize| matches!(&read[k],Some((_,Reading::Far(c))) if c.depth < -tol);
        if (0..RIM).any(covered) && (0..RIM).all(|k| covered(k) || !bounds(k)) { return Ok(None) }
        // (clear of the chart's holes, two edges of one domain — past a hole's rim another chart reads
        // the sheet, and a double curve's leaf there has no place on this one to be joined to the point
        // by — and one that met a hole by its own radius: cut back till it only just stood off the rim it
        // left a double curve a stub between the two that ran beside the rim, 1.1e-4 long and 2e-5 from
        // it, seed 114 of #880's rings, the two sewn as one edge of three faces. A disc that never met
        // one is as wide as its depth asks)
        let off = |d: Disc| (0..RIM).all(|i| (0..rims.len()).all(|k| tube.hole_side(chart,k,d.rim(i as f64/RIM as f64)) > 0.))
            && rims.iter().flatten().all(|&q| d.side(if tube.periodic(chart)[0] { [at[0]+(q[0]-at[0]+std::f64::consts::PI).rem_euclid(TAU)-std::f64::consts::PI,q[1]] } else { q }) > 0.);
        met |= !off(d);
        if met && !off(Disc {radius:2.*radius,..d}) { radius *= 0.5; continue }
        // (a cover standing clear above nought from an instant outside the disc's own span of the
        // roll is another basin's — an end pose's, far off — not the swallowtail's lens, whose two
        // leaves pair points of the disc: it does not count)
        let span = (0..RIM).map(|k| d.rim(k as f64/RIM as f64)[1]).fold([f64::INFINITY,f64::NEG_INFINITY],|s,t| [s[0].min(t),s[1].max(t)]);
        let deep = (0..RIM).any(|k| matches!(&read[k],Some((_,Reading::Far(c)))
            if c.depth < -tol || c.depth > tol && c.at >= span[0] && c.at <= span[1]));
        // (on a band's chart a disc half as wide again: beside the band's line the normal form the
        // double curve is joined to its point by holds to the tolerance only nearer the point — the
        // reverse member's band's point at (6.61, 0.027) joined with its leaves 4.6e-6 apart from
        // the rim the depth alone asks, in either chart's parameters)
        if !deep { return Ok(Some(if let Chart::Band(..) = chart { Disc {radius:0.5*radius,..d} } else { d })) }
        radius *= 0.5;
    }
    Err(Unbuilt::failed(format!("the tube road: the depth about the swallowtail point {at:?} is not within the tolerance on any disc")))
}

/// **The depth's zero set over a chart** (`Depth`, `round`) to `tol`, `feature` its longest step,
/// the chart's own edges (`edges`) given as inner edges, a disc about each swallowtail point
/// (`tails`, `disc`) cut from its domain with its rim an inner edge too, `seeds` traced as well: the
/// curves where another instant's cover of the chart begins, each point with its covering instant,
/// and the discs.
#[allow(clippy::type_complexity)]
pub fn seams(tube: &Tube,chart: Chart,edges: &[Vec<[f64;2]>],tails: &[[f64;2]],seeds: &[[f64;2]],tol: f64,feature: f64)
    -> Result<(Vec<crate::zero_set::Piece<Cover>>,Vec<crate::zero_set::Search>,Vec<Disc>),Unbuilt> {
    let periodic = tube.periodic(chart);
    let holes: Vec<Disc> = tails.iter().filter_map(|&at| disc(tube,chart,at,tol,feature).transpose()).collect::<Result<_,_>>()?;
    let (inner,boxed) = inner_edges(tube,chart,edges,&holes)?;
    let sides: Vec<&dyn Fn([f64;2]) -> f64> = boxed.iter().map(|b| &**b as &dyn Fn([f64;2]) -> f64).collect();
    let mut seeds = seeds.to_vec();
    seeds.extend(beside_edges(tube,chart,edges,tol,feature));
    let clock = crate::util::clock::Instant::now();
    let field = Depth {tube,chart,within:tol,holes:&holes};
    let saved = trace::Saved::new(&field);
    let traced = |seeds: &[[f64;2]]| round(&saved,tube.rect(chart),periodic,seeds,&inner,&sides,tol,feature)
        .map_err(|why| Unbuilt::Failed(why.saying(|why| format!("the tube road's chart {chart:?}: its depth's zero set: {why}"))));
    let (mut pieces,mut search) = traced(&seeds)?;
    // (the search's answer held to the grid at the feature: each crossing between a covered place and
    // a clear one that no piece crosses seeds the chart's trace again — a cell nothing else covers is
    // cleared by its nine readings, evidence a cover between them escapes, and a pocket beside a fold
    // hanging from a rim was missed whole, the folded sheet kept, 0.15 inside the solid)
    // (a crossing no piece of this chart crosses may be bounded all the same — a sliver beside a fold
    // whose double curve is traced on its other preimage, a partner's — so the grid is read only
    // where a build's faces were not held to the boundary, and seeds, never refuses)
    let missed = if tube.completed { unexplained(&field,tube.rect(chart),&pieces,feature) } else { Vec::new() };
    if !missed.is_empty() {
        if crate::util::context::says(crate::util::context::Say::Tube) { eprintln!("seams of {chart:?}: {} crossings no piece crosses, traced again from them: {:?}",missed.len(),&missed[..missed.len().min(6)]) }
        seeds.extend(missed);
        (pieces,search) = traced(&seeds)?;
    }
    if crate::util::context::says(crate::util::context::Say::Tube) {
        eprintln!("seams of {chart:?}: {} pieces ({:?} points) in {:?}, {} covers so far; searched {:?}",pieces.len(),
            pieces.iter().map(|p| p.uv.len()).collect::<Vec<_>>(),clock.elapsed(),covers_read(),
            search.iter().map(|s| (s.free,s.monotone,s.beside,s.sampled,s.unresolved.len())).collect::<Vec<_>>())
    }
    Ok((pieces,search,holes))
}

/// A side of a chart's inner edge: positive on the side the chart is read.
pub(crate) type Side<'t> = Box<dyn Fn([f64;2]) -> f64 + Sync + 't>;

/// **A chart's inner edges, each with its side** (`seams`, `membership::stretches`): its folds (the
/// chart's `side`), its swallowtail points' discs (`holes`, their rims) and its holes' rims (`hole`,
/// the pinch's and a band's seam), in that order.
pub(crate) fn inner_edges<'t>(tube: &'t Tube<'_>,chart: Chart,folds: &[Vec<[f64;2]>],holes: &[Disc]) -> Result<(Vec<Vec<[f64;2]>>,Vec<Side<'t>>),Unbuilt> {
    let mut inner: Vec<Vec<[f64;2]>> = folds.to_vec();
    inner.extend(holes.iter().map(|d| d.polygon(RIM)));
    let rim = tube.hole(chart)?;
    let rims = rim.len();
    inner.extend(rim);
    // (a fold's side where the chart is not read: outside it — but beyond a band's seam the seam's
    // own edge says so, and read there first the fold's took every exit past the seam, settled on its
    // jump to 1e-5 of the seam's measure instead of on the seam)
    let mut sides: Vec<Side<'t>> = folds.iter().map(|_| Box::new(move |uv: [f64;2]| tube.side(chart,uv)
        .unwrap_or(match chart { Chart::Band(k,_) if tube.bands[k].beyond(uv) => 1.,_ => -1. })) as Side<'t>).collect();
    sides.extend(holes.iter().map(|&d| Box::new(move |uv: [f64;2]| d.side(uv)) as Side<'t>));
    sides.extend((0..rims).map(|k| Box::new(move |uv: [f64;2]| tube.hole_side(chart,k,uv)) as Side<'t>));
    Ok((inner,sides))
}

/// **The grid's crossings of a chart's depth that no traced piece crosses**, each settled on the
/// zero set: the chart read on a grid of about the feature in space (its lengths along each
/// parameter read on five lines, `GRID_MOST` a side at most), and each grid edge between a place a
/// far cover holds below nought and one clear of it (a far cover above nought, or none: `Alone`)
/// halved to the rounding of the roll toward the zero — where no piece's chord crosses the edge. An
/// edge with an end the chart does not read (past a fold, in a disc, held by its neighbours) is the
/// edges' and discs' to bound, not read.
fn unexplained(field: &Depth,rect: crate::zero_set::Rect,pieces: &[crate::zero_set::Piece<Cover>],feature: f64) -> Vec<[f64;2]> {
    let [[u0,u1],[v0,v1]] = rect;
    let length = |line: &dyn Fn(f64) -> [f64;2]| membership::length(field.tube,field.chart,line);
    let lines = |k: usize| (k as f64+0.5)/5.;
    let lu = (0..5).map(|k| length(&|f: f64| [u0+(u1-u0)*f,v0+(v1-v0)*lines(k)])).fold(0.,f64::max);
    let lv = (0..5).map(|k| length(&|f: f64| [u0+(u1-u0)*lines(k),v0+(v1-v0)*f])).fold(0.,f64::max);
    let count = |l: f64| ((l/feature).ceil() as usize).clamp(8,GRID_MOST);
    let (nu,nv) = (count(lu),count(lv));
    let node = |i: usize,j: usize| [u0+(u1-u0)*i as f64/nu as f64,v0+(v1-v0)*j as f64/nv as f64];
    // (below nought covered; `Alone` clear; none not read — nor inside a hole's rim, the pinch's or
    // a band's seam, where the pieces stop on the rim and another chart reads on)
    let value = |uv: [f64;2]| membership::membership(field,uv).depth();
    let grid: Vec<Vec<Option<f64>>> = crate::util::par::indices(nu+1,|i| (0..=nv).map(|j| value(node(i,j))).collect());
    let crosses = |p: [f64;2],q: [f64;2]| -> bool {
        let orient = |a: [f64;2],b: [f64;2],c: [f64;2]| (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
        let (lo,hi) = ([p[0].min(q[0]),p[1].min(q[1])],[p[0].max(q[0]),p[1].max(q[1])]);
        pieces.iter().any(|piece| piece.uv.windows(2).any(|w| {
            let (a,b) = (w[0],w[1]);
            if a[0].max(b[0]) < lo[0] || a[0].min(b[0]) > hi[0] || a[1].max(b[1]) < lo[1] || a[1].min(b[1]) > hi[1] { return false }
            let (d1,d2) = (orient(p,q,a),orient(p,q,b));
            let (d3,d4) = (orient(a,b,p),orient(a,b,q));
            d1*d2 <= 0. && d3*d4 <= 0.
        }))
    };
    let near = |q: [f64;2],within: f64| pieces.iter().any(|piece| piece.uv.windows(2).any(|w| {
        let (a,b) = (w[0],w[1]);
        let d = [b[0]-a[0],b[1]-a[1]];
        let l = d[0]*d[0]+d[1]*d[1];
        let f = if l > 0. { (((q[0]-a[0])*d[0]+(q[1]-a[1])*d[1])/l).clamp(0.,1.) } else { 0. };
        crate::plane2::dist([a[0]+f*d[0],a[1]+f*d[1]],q) <= within
    }) || piece.uv.len() == 1 && crate::plane2::dist(piece.uv[0],q) <= within);
    let mut out = Vec::new();
    for i in 0..=nu { for j in 0..=nv {
        for (k,l) in [(i+1,j),(i,j+1)] {
            if k > nu || l > nv { continue }
            let (Some(a),Some(b)) = (grid[i][j],grid[k][l]) else { continue };
            if (a < 0.) == (b < 0.) || crosses(node(i,j),node(k,l)) { continue }
            // halved toward the zero, each end kept on its side
            let (mut p,mut q) = if a < 0. { (node(i,j),node(k,l)) } else { (node(k,l),node(i,j)) };
            let mut settled = true;
            for _ in 0..GRID_HALVINGS {
                let m = [0.5*(p[0]+q[0]),0.5*(p[1]+q[1])];
                match value(m) { Some(v) if v < 0. => p = m,Some(_) => q = m,None => { settled = false; break } }
            }
            // (a piece ending on the chart's rim, or a hair short of the edge it crosses, beside the
            // zero settled: within a hundredth of a cell of it, the crossing is that piece's)
            let cell = ((u1-u0)/nu as f64).min((v1-v0)/nv as f64);
            if settled && !near(q,0.01*cell) { out.push(q) }
        }
    } }
    out
}

/// **The swallowtail points on a cuspidal edge** (`edges`' piece `uv`): where the sheet's kernel
/// runs along the edge — the gauge `∇J · k` (`k` the kernel, its sense carried continuously along
/// the edge) changing sign between two of its points — each settled by Newton's method on
/// `(J, ∇J · k) = 0`, its Jacobian by differences, from the chord's root of the gauge, while the
/// steps shrink (to the rounding).
pub fn swallowtails(tube: &Tube,side: f64,uv: &[[f64;2]]) -> Vec<[f64;2]> {
    let gauge = |p: [f64;2],sense: [f64;2]| -> Option<(f64,f64,[f64;2])> {
        let k = tube.kernel(side,p[0],p[1])?;
        let k = if k[0]*sense[0]+k[1]*sense[1] < 0. { [-k[0],-k[1]] } else { k };
        let g = tube.jacobian_gradient(side,p[0],p[1])?;
        Some((tube.jacobian(side,p[0],p[1])?,g[0]*k[0]+g[1]*k[1],k))
    };
    let mut out = Vec::new();
    let mut sense = [1.,0.];
    let mut last: Option<([f64;2],f64)> = None;
    for &p in uv {
        let Some((_,g,k)) = gauge(p,sense) else { last = None; continue };
        sense = k;
        if let Some((q,gq)) = last {
            if (g < 0.) != (gq < 0.) {
                let f = gq/(gq-g);
                let mut x = [q[0]+(p[0]-q[0])*f,q[1]+(p[1]-q[1])*f];
                let (h,ht) = (THIRD_READ,THIRD_READ*(tube.roll[1]-tube.roll[0]));
                let mut prev = f64::INFINITY;
                for _ in 0..32 {
                    let Some((j0,g0,_)) = gauge(x,sense) else { break };
                    let (Some(a),Some(b),Some(c),Some(d)) = (gauge([x[0]+h,x[1]],sense),gauge([x[0]-h,x[1]],sense),
                        gauge([x[0],x[1]+ht],sense),gauge([x[0],x[1]-ht],sense)) else { break };
                    let m = [[(a.0-b.0)/(2.*h),(c.0-d.0)/(2.*ht)],[(a.1-b.1)/(2.*h),(c.1-d.1)/(2.*ht)]];
                    let det = m[0][0]*m[1][1]-m[0][1]*m[1][0];
                    if !(det.abs() > 0.) { break }
                    let dx = [(j0*m[1][1]-g0*m[0][1])/det,(m[0][0]*g0-m[1][0]*j0)/det];
                    let step = dx[0].dhypot(dx[1]);
                    if !(step < prev) { break }
                    prev = step;
                    x = [x[0]-dx[0],x[1]-dx[1]];
                }
                out.push(x);
            }
        }
        last = Some((p,g));
    }
    out
}

/// Chords the pinch's hole's rim is read in as an inner edge of a sheet: a turn of the collar in
/// four times a disc's (structural: the rim is one curve read in three charts, and the tracer's
/// runs end on it where its chord stands; each crossing is then settled on the rim itself).
const HOLE_RIM: usize = 4*RIM;

/// **The pinch** (#880 T1f): where the instant `t*` touches the meridian at `θ*` whole
/// (`Ring::touched_once`), the core circle's sweep `S` is singular — `S_t` along `S_θ`, the sheets'
/// normal undefined there — and the collar (`rings::Collar`) charts both sheets about it as one
/// annulus over `(ψ, ρ)`, `(A, B)(θ, t) = ρ (−sin ψ, cos ψ)`: `ρ > 0` the sheet `+` (`S + r N` with
/// `N = (B e_r − A e_z)/|(A, B)|`, the point `c + r (cos ψ, sin ψ)` round the meridian), `ρ < 0`
/// the sheet `−`, `ρ = 0` the meridian at `t*`. Its hole in the sheets' `(θ, t)` is
/// `|(A, B)| < ρ₀` about the instant (within `reach`, the rim's box doubled: a near miss elsewhere
/// in the roll is no hole), its rim `|(A, B)| = ρ₀` one curve read in three charts — the collar's
/// `ρ = ±ρ₀` and each sheet's `place(ψ, ±ρ₀)` — so one edge by construction. `sense` is the sign
/// of `det ∂(A, B)/∂(θ, t)`, which orients the collar against the sheets.
pub struct Pinch<'a> { pub collar: Collar<'a>,pub rho: f64,pub reach: [f64;2],pub sense: f64 }

impl<'a> Pinch<'a> {
    /// The pinch of radius `rho` about the collar's instant; none where its rim is not read whole.
    pub(crate) fn new(collar: Collar<'a>,rho: f64) -> Option<Pinch<'a>> {
        let [[a,b],[c,d]] = collar.jacobian;
        let mut p = Pinch {collar,rho,reach:[0.;2],sense:(a*d-b*c).signum()};
        p.reach = p.box_of(rho)?;
        Some(p)
    }

    /// The rim's box at `rho` about the instant, read at `HOLE_RIM` points, doubled.
    fn box_of(&self,rho: f64) -> Option<[f64;2]> {
        let (t0,th0) = self.collar.at;
        let mut reach = [0f64;2];
        for i in 0..HOLE_RIM {
            let [th,t] = self.collar.place(TAU*i as f64/HOLE_RIM as f64,rho)?;
            let way = (th-th0+std::f64::consts::PI).rem_euclid(TAU)-std::f64::consts::PI;
            reach = [reach[0].max(2.*way.abs()),reach[1].max(2.*(t-t0).abs())];
        }
        Some(reach)
    }

    /// Whether this pinch's box in the sheets' `(θ, t)` meets `other`'s.
    fn meets(&self,other: &Pinch) -> bool {
        let ((t0,th0),(t1,th1)) = (self.collar.at,other.collar.at);
        let way = (th0-th1+std::f64::consts::PI).rem_euclid(TAU)-std::f64::consts::PI;
        way.abs() <= self.reach[0]+other.reach[0] && (t0-t1).abs() <= self.reach[1]+other.reach[1]
    }

    /// **Which side of the hole's rim a sheet's `(θ, t)` lies**: `|(A, B)| − ρ₀`, nought on the rim,
    /// below inside; outside the hole's reach the radius itself (no hole there).
    pub fn side(&self,uv: [f64;2]) -> f64 {
        let (t0,th0) = self.collar.at;
        let way = (uv[0]-th0+std::f64::consts::PI).rem_euclid(TAU)-std::f64::consts::PI;
        if !(way.abs() <= self.reach[0] && (uv[1]-t0).abs() <= self.reach[1]) { return self.rho }
        self.collar.ab(uv[0],uv[1]).map_or(self.rho,|ab| ab[0].dhypot(ab[1])-self.rho)
    }

    /// **Whether a sheet's `(θ, t)` lies deep in the hole**: `|(A, B)|` under `ρ₀/2`, where the
    /// sheet's net reads its stand-in (`Tube::net_point`) — structural: between it and the rim the
    /// sheet is its own, and read, beyond the rim, as the tracer's exit asks.
    pub fn deep(&self,uv: [f64;2]) -> bool { !(self.side(uv) > -0.5*self.rho) }

    /// The rim's place `(θ, t)` on the sheet `side` at the collar's angle `ψ`.
    pub fn rim(&self,side: f64,psi: f64) -> Option<[f64;2]> { self.collar.place(psi,side*self.rho) }

    /// **The collar's angle at a sheet's `(θ, t)`** about the pinch: `(A, B) = ρ (−sin ψ, cos ψ)`
    /// with `ρ`'s sign the sheet's.
    pub(crate) fn psi(&self,side: f64,uv: [f64;2]) -> Option<f64> {
        let [a,b] = self.collar.ab(uv[0],uv[1])?;
        Some((-side*a).datan2(side*b).rem_euclid(TAU))
    }

    /// The Jacobian of `(A, B)` by `(θ, t)` at a place, by central differences at `ε^(1/3)` of the
    /// angle and of the roll's extent (`THIRD_READ`), as the collar reads its own.
    fn rates(&self,th: f64,t: f64) -> Option<[[f64;2];2]> {
        let c = &self.collar;
        let (ht,hs) = (THIRD_READ,THIRD_READ*(c.roll[1]-c.roll[0]).abs());
        let (p,m) = (c.ab(th+ht,t)?,c.ab(th-ht,t)?);
        let (q,n) = (c.ab(th,t+hs)?,c.ab(th,t-hs)?);
        Some([[(p[0]-m[0])/(2.*ht),(q[0]-n[0])/(2.*hs)],[(p[1]-m[1])/(2.*ht),(q[1]-n[1])/(2.*hs)]])
    }
}

impl<'a> Tube<'a> {
    /// **The tool read as a tube, its pinch charted**: `Tube::new`, and where an instant inside
    /// the roll touches a meridian whole (`Ring::touched_once`) the collar about it, its radius
    /// `ρ₀` by the rule: the collar's reach — the greatest of the terms' scale halved at which its
    /// rim is read whole (beyond it `(A, B)` folds over the roll and the chart ends) — and within
    /// it the collar's own cuspidal edges traced (`edges` on `Chart::Collar`, to `tol`, `feature`
    /// its step) and their swallowtail points (`swallowtails_on`); `ρ₀` half the least `|ρ|` of
    /// those and of the reach, so the collar holds no swallowtail point and its rim stands at most
    /// halfway out to each (the sheets' own reading of them, discs and joins, stays theirs).
    /// Refused by name where a collar is not regular. **Each instant's pinch is its own** (#880): as
    /// many as the roll holds, each with its collar and its radius, and where two holes' boxes
    /// (`Pinch::reach`) would meet the wider of the two is halved until none do — so a sheet's place
    /// lies in one hole at most, and each rim about its own instant alone.
    pub fn pinched(ring: &'a Ring,path: &'a Trajectory,roll: [f64;2],tol: f64,feature: f64) -> Result<Tube<'a>,Unbuilt> {
        let mut tube = Tube::new(ring,path,roll)?;
        for event in ring.touched_once(path,tube.roll)? { tube.pinch(ring,path,event,tol,feature)? }
        loop {
            let n = tube.pinches.len();
            let Some((i,j)) = (0..n).flat_map(|i| (i+1..n).map(move |j| (i,j))).find(|&(i,j)| tube.pinches[i].meets(&tube.pinches[j])) else { break };
            let k = if tube.pinches[i].rho >= tube.pinches[j].rho { i } else { j };
            let p = &tube.pinches[k];
            let (at,rho) = (p.collar.at,0.5*p.rho);
            let reach = if rho > tol { p.box_of(rho) } else { None };
            let reach = reach.ok_or_else(|| Unbuilt::failed(format!("the tube road: the meridians touched whole at {:?} and {:?} stand too near one another for a collar about each",
                tube.pinches[i].collar.at,tube.pinches[j].collar.at)))?;
            if crate::util::context::says(crate::util::context::Say::Tube) { eprintln!("pinch at {at:?}: ρ₀ {rho}, clear of its neighbour's") }
            (tube.pinches[k].rho,tube.pinches[k].reach) = (rho,reach);
        }
        Ok(tube)
    }

    /// The pinch about the meridian touched whole at `event`, its radius by `pinched`'s rule, put last.
    fn pinch(&mut self,ring: &'a Ring,path: &'a Trajectory,event: (f64,f64,usize),tol: f64,feature: f64) -> Result<(),Unbuilt> {
        let collar = Collar::new(ring,path,self.roll,event)
            .ok_or_else(|| Unbuilt::failed(format!("the tube road: the collar about the meridian touched whole at {event:?} is not regular")))?;
        // (the reach: the terms' scale halved until the rim is read whole)
        let whole = |rho: f64| (0..HOLE_RIM).all(|i| { let psi = TAU*i as f64/HOLE_RIM as f64;
            collar.place(psi,rho).is_some() && collar.place(psi,-rho).is_some() });
        let mut reach = collar.size;
        while !whole(reach) {
            reach *= 0.5;
            if !(reach > tol) { return Err(Unbuilt::failed(format!("the tube road: the collar at {event:?} is read whole on no rim"))) }
        }
        let unread = || Unbuilt::failed(format!("the tube road: the collar at {event:?} not read on its rim"));
        let k = self.pinches.len();
        self.pinches.push(Pinch::new(collar,reach).ok_or_else(unread)?);
        let (folds,_) = edges(self,Chart::Collar(k),tol,feature)?;
        let tails: Vec<[f64;2]> = folds.iter().flat_map(|f| swallowtails_on(self,Chart::Collar(k),&f.uv)).collect();
        let least = tails.iter().map(|p| p[1].abs()).fold(reach,f64::min);
        let p = &mut self.pinches[k];
        p.reach = p.box_of(0.5*least).ok_or_else(unread)?;
        p.rho = 0.5*least;
        if crate::util::context::says(crate::util::context::Say::Tube) {
            eprintln!("pinch at {event:?}: reach {reach}, the collar's swallowtail points {tails:?}, ρ₀ {}",0.5*least)
        }
        Ok(())
    }

    /// The pinch whose hole holds a sheet's place `(θ, t)`.
    pub(crate) fn pinch_holding(&self,uv: [f64;2]) -> Option<&Pinch<'a>> { self.pinches.iter().find(|p| p.side(uv) < 0.) }

    /// **The pinch's hole on a chart**, as its inner edges: on a sheet the rim `place(ψ, ±ρ₀)` read
    /// in `HOLE_RIM` chords; none on any other chart or where there is no pinch.
    pub fn hole(&self,chart: Chart) -> Result<Vec<Vec<[f64;2]>>,Unbuilt> {
        // (a band's chart: its seam, from inside)
        if let Chart::Band(k,_) = chart { return Ok(vec![self.bands[k].seam_line(HOLE_RIM)]) }
        let Chart::Sheet(side) = chart else { return Ok(Vec::new()) };
        let mut out = Vec::new();
        for p in &self.pinches {
            let line: Option<Vec<[f64;2]>> = (0..=HOLE_RIM).map(|i| p.rim(side,TAU*i as f64/HOLE_RIM as f64)).collect();
            let mut line = line.ok_or_else(|| Unbuilt::failed("the tube road: the pinch's rim not read"))?;
            for j in 1..line.len() { line[j][0] = line[j-1][0]+(line[j][0]-line[j-1][0]+std::f64::consts::PI).rem_euclid(TAU)-std::f64::consts::PI }
            out.push(line);
        }
        // (and each band's seam, `band::Band::rim`)
        out.extend(self.bands.iter().map(|b| b.rim(HOLE_RIM)));
        Ok(out)
    }

    /// How many rims `hole` lists for `chart`, read without building them: a sheet's pinch's and each
    /// band's seam, a band's chart its own seam.
    pub(crate) fn rims(&self,chart: Chart) -> usize {
        match chart { Chart::Band(..) => 1,Chart::Sheet(_) => self.pinches.len()+self.bands.len(),_ => 0 }
    }

    /// **Which side of the hole's rim `k` (as `hole` lists them) a chart's point lies**: positive on
    /// the side the chart keeps, nought on it — on a sheet the pinch's `Pinch::side` and a band's
    /// `Band::seam`, outside each; on a band's chart its seam's, inside.
    pub fn hole_side(&self,chart: Chart,k: usize,uv: [f64;2]) -> f64 {
        if let Chart::Band(b,_) = chart { return -self.bands[b].seam(uv) }
        if let Some(p) = self.pinches.get(k) { return p.side(uv) }
        let b = &self.bands[k-self.pinches.len()];
        b.seam(b.chart_of(uv))
    }

    /// **The collar's point at `(ψ, ρ)`** with its rates in closed form: its place `(θ, t)`
    /// (`Collar::place`), the tool's point `c + r (cos ψ, sin ψ)` round the meridian at `θ` posed at
    /// `t`, and its rates by the chain rule through the place's — `D ∂(θ, t)/∂ψ = ρ (−cos ψ, −sin ψ)`
    /// and `D ∂(θ, t)/∂ρ = (−sin ψ, cos ψ)`, `D` the Jacobian of `(A, B)` by `(θ, t)`; its normal the
    /// tool's outward one there.
    pub(crate) fn collar_at(&self,k: usize,psi: f64,rho: f64) -> Option<Point> { self.collar_parts(k,psi,rho).map(|p| p.0) }

    /// **A regular metric for the collar's cuspidal edges** (`Edge`'s on the collar, as a sheet's
    /// reads its spine's): the collar's own rates are parallel on its edges, so its point and, for
    /// rates, the tool's own way round its tube there posed and the collar's rate in `ρ`.
    pub(crate) fn collar_metric(&self,k: usize,psi: f64,rho: f64) -> Option<(V,V,V)> {
        self.collar_parts(k,psi,rho).map(|(p,round)| (p.x,round,p.x_t))
    }

    /// The collar's point and rates (`collar_at`), and the tool's own rate round its tube posed.
    fn collar_parts(&self,k: usize,psi: f64,rho: f64) -> Option<(Point,V)> {
        let p = &self.pinches[k];
        let [th,t] = p.collar.place(psi,rho)?;
        let [[d00,d01],[d10,d11]] = p.rates(th,t)?;
        let det = d00*d11-d01*d10;
        if !(det != 0.) { return None }
        let solve = |b0: f64,b1: f64| [(d11*b0-d01*b1)/det,(d00*b1-d10*b0)/det];
        let ((sp,cp),(s,c)) = (psi.dsin_cos(),th.dsin_cos());
        let f = &self.ring.frame;
        let (er,et,ez) = (f.dir([c,s,0.]),f.dir([-s,c,0.]),f.z);
        let nl = add(scale(er,cp),scale(ez,sp));
        let q = add(f.at([self.radius*c,self.radius*s,self.height]),scale(nl,self.r));
        let m = self.path.at(t).ok()?;
        let (xth,xt) = (m.vector(scale(et,self.radius+self.r*cp)),m.velocity(q));
        let xpsi = m.vector(scale(add(scale(er,-sp),scale(ez,cp)),self.r));
        let ([thp,tp],[thr,tr]) = (solve(-rho*cp,-rho*sp),solve(-sp,cp));
        Some((Point {x:m.point(q),x_th:add(xpsi,add(scale(xth,thp),scale(xt,tp))),x_t:add(scale(xth,thr),scale(xt,tr)),
            n:m.vector(nl),area:1.},xpsi))
    }

    /// **Which side of the collar can bound the sweep**: `−sgn(D) (X_ψ × X_ρ) · n` over the rates'
    /// lengths — the sign of the sheets' `J` at the place (the collar is one regular chart of both
    /// sheets, oriented against them by `D`), smooth through the meridian, where `J` is not read;
    /// nought on the collar's cuspidal edges.
    pub(crate) fn collar_side(&self,k: usize,psi: f64,rho: f64) -> Option<f64> {
        let p = self.collar_at(k,psi,rho)?;
        let l = norm(p.x_th)*norm(p.x_t);
        (l > 0.).then(|| -self.pinches[k].sense*dot(cross(p.x_th,p.x_t),p.n)/l)
    }

    /// **The sheet's point for its net, the hole filled smoothly** (`rings::Hole::stand_in`'s rule
    /// on the tube): inside the hole, where `ρ = |(A, B)|` is below `ρ₀/2`, `S + s r (B e_r − A e_z)/h`
    /// with `h² = ρ² + (ρ₀/2)² β(2ρ/ρ₀)`, `β(x) = e^(1 − 1/(1 − x²))` — smooth through the pinch, the
    /// sheet itself from `ρ₀/2` out — so a net fitted over a window holding the hole fits the very
    /// sheet across its rim, which the faces cut it along; the sheet's point elsewhere.
    pub fn net_point(&self,side: f64,theta: f64,t: f64) -> Option<V> {
        // (inside a band's seam the same rule, `h² = |(A, B)|² + δ² β` over the terms' scale, `β` the
        // band's blend (`band::Band::blend`): the sheet itself on the seam, every rate of the blend
        // nought there, and no turn narrower than the sheets' beyond the seam anywhere inside it —
        // `band::Band::delta`)
        if let Some((band,q)) = self.band_holding([theta,t]) {
            let (v,size) = self.ring.ab(self.path,0,theta,t)?;
            let [a,b] = [v[0]/size,v[1]/size];
            let h = (a*a+b*b+band.delta*band.delta*band.blend(q)).sqrt();
            let sp = self.spine(theta,t)?;
            let m = self.path.at(t).ok()?;
            let (s,c) = theta.dsin_cos();
            let f = &self.ring.frame;
            let nn = sub(scale(m.vector(f.dir([c,s,0.])),b),scale(m.vector(f.z),a));
            return Some(add(sp.s,scale(nn,side*self.r/h)))
        }
        if let Some(p) = self.pinch_holding([theta,t]) {
            {
                let [a,b] = p.collar.ab(theta,t)?;
                let rho = a.dhypot(b);
                let half = 0.5*p.rho;
                if rho < half {
                    let x = rho/half;
                    let h = (rho*rho+half*half*(1.-1./(1.-x*x)).exp()).sqrt();
                    let sp = self.spine(theta,t)?;
                    let m = self.path.at(t).ok()?;
                    let (s,c) = theta.dsin_cos();
                    let f = &self.ring.frame;
                    let nn = sub(scale(m.vector(f.dir([c,s,0.])),b),scale(m.vector(f.z),a));
                    return Some(add(sp.s,scale(nn,side*self.r/h)))
                }
            }
        }
        self.point(side,theta,t).map(|p| p.x)
    }

    /// The step of a chart's differences in each parameter: `ε^(1/3)` of an angle, of the roll, of
    /// the collar's width, or of a band's chart each way (`THIRD_READ`).
    fn steps(&self,c: Chart) -> [f64;2] {
        let r = self.rect(c);
        match c {
            Chart::Band(..) => [THIRD_READ*(r[0][1]-r[0][0]),THIRD_READ*(r[1][1]-r[1][0])],
            _ => [THIRD_READ,match c { Chart::End(_) => THIRD_READ,_ => THIRD_READ*(r[1][1]-r[1][0]) }],
        }
    }

    /// **Which of a chart's parameters run round**: a sheet's and the collar's angle, an end pose's
    /// both; neither of a band's.
    pub(crate) fn periodic(&self,c: Chart) -> [bool;2] {
        match c { Chart::End(_) => [true,true],Chart::Band(..) => [false,false],_ => [true,false] }
    }

    /// **The spine's point and its two rates over a chart's parameters**, the regular metric a
    /// sheet's cuspidal edges and swallowtail discs are read on (the sheet's own rates are parallel
    /// on its edges): a sheet's `(S, S_θ, S_t)`, a band's by the chain rule through its place — and
    /// on any other chart, read at its parameters as a sheet's, as the discs always were.
    pub(crate) fn spine_on(&self,c: Chart,uv: [f64;2]) -> Option<(V,V,V)> {
        match c {
            Chart::Band(k,_) => {
                let b = &self.bands[k];
                let p = b.place(uv);
                let s = self.spine(p[0],p[1])?;
                let [dt,de] = b.rates(uv);
                Some((s.s,add(scale(s.s_th,dt[0]),scale(s.s_t,dt[1])),add(scale(s.s_th,de[0]),scale(s.s_t,de[1]))))
            }
            _ => self.spine(uv[0],uv[1]).map(|s| (s.s,s.s_th,s.s_t)),
        }
    }

    /// The direction in a chart's parameters along which its rates cancel (`kernel`, on any chart).
    pub(crate) fn kernel_on(&self,c: Chart,uv: [f64;2]) -> Option<[f64;2]> {
        let p = self.at(c,uv)?;
        let (a,b,cc) = (dot(p.x_th,p.x_th),dot(p.x_th,p.x_t),dot(p.x_t,p.x_t));
        let k = if cc >= a { [cc,-b] } else { [-b,a] };
        let l = k[0].dhypot(k[1]);
        (l > 0.).then(|| [k[0]/l,k[1]/l])
    }

    /// The gradient of a chart's side (`Tube::side`) in its parameters, by central differences.
    pub(crate) fn side_gradient(&self,c: Chart,uv: [f64;2]) -> Option<[f64;2]> {
        let [h,k] = self.steps(c);
        let f = |a: f64,b: f64| self.side(c,[a,b]);
        Some([(f(uv[0]+h,uv[1])?-f(uv[0]-h,uv[1])?)/(2.*h),(f(uv[0],uv[1]+k)?-f(uv[0],uv[1]-k)?)/(2.*k)])
    }
}

/// **The swallowtail points on a chart's cuspidal edge** (`swallowtails`, read on any chart): where
/// the chart's kernel runs along the edge — `∇side · k` changing sign between two of its points —
/// each settled by Newton's method on `(side, ∇side · k) = 0` while its steps shrink.
pub fn swallowtails_on(tube: &Tube,chart: Chart,uv: &[[f64;2]]) -> Vec<[f64;2]> {
    let gauge = |p: [f64;2],sense: [f64;2]| -> Option<(f64,f64,[f64;2])> {
        let k = tube.kernel_on(chart,p)?;
        let k = if k[0]*sense[0]+k[1]*sense[1] < 0. { [-k[0],-k[1]] } else { k };
        let g = tube.side_gradient(chart,p)?;
        Some((tube.side(chart,p)?,g[0]*k[0]+g[1]*k[1],k))
    };
    let [h,ht] = tube.steps(chart);
    let mut out = Vec::new();
    let mut sense = [1.,0.];
    let mut last: Option<([f64;2],f64)> = None;
    for &p in uv {
        let Some((_,g,k)) = gauge(p,sense) else { last = None; continue };
        sense = k;
        if let Some((q,gq)) = last {
            if (g < 0.) != (gq < 0.) {
                let f = gq/(gq-g);
                let mut x = [q[0]+(p[0]-q[0])*f,q[1]+(p[1]-q[1])*f];
                let mut prev = f64::INFINITY;
                for _ in 0..32 {
                    let Some((j0,g0,_)) = gauge(x,sense) else { break };
                    let (Some(a),Some(b),Some(c),Some(d)) = (gauge([x[0]+h,x[1]],sense),gauge([x[0]-h,x[1]],sense),
                        gauge([x[0],x[1]+ht],sense),gauge([x[0],x[1]-ht],sense)) else { break };
                    let m = [[(a.0-b.0)/(2.*h),(c.0-d.0)/(2.*ht)],[(a.1-b.1)/(2.*h),(c.1-d.1)/(2.*ht)]];
                    let det = m[0][0]*m[1][1]-m[0][1]*m[1][0];
                    if !(det.abs() > 0.) { break }
                    let dx = [(j0*m[1][1]-g0*m[0][1])/det,(m[0][0]*g0-m[1][0]*j0)/det];
                    let step = dx[0].dhypot(dx[1]);
                    if !(step < prev) { break }
                    prev = step;
                    x = [x[0]-dx[0],x[1]-dx[1]];
                }
                out.push(x);
            }
        }
        last = Some((p,g));
    }
    out
}

/// **Where a trim crosses the pinch's rim beside a cuspidal edge's end**, as seeds: the rim is one
/// curve in `ψ`, read on the collar at `(ψ, ±ρ₀)` and on a sheet at `place(ψ, ±ρ₀)`, its rate in
/// space the collar's in `ψ`. From each edge's end on it, along it each way by steps doubling from
/// the tolerance in space out to the feature, the far cover's depth is read where the chart bounds
/// the sweep; where it stands below nought beside the edge and passes nought further on, its root
/// is halved to the rounding. About the pinch a double curve runs within a degree of the cuspidal
/// edge it folds beside (the forward's 0.6°, a sliver 2.3e-3 across, covered at most 6.5e-5 deep),
/// between the rim's samples, and is crossed only there.
pub fn beside_edges(tube: &Tube,chart: Chart,edges: &[Vec<[f64;2]>],tol: f64,feature: f64) -> Vec<[f64;2]> {
    // (a collar's own rim; each pinch's on a sheet; none elsewhere)
    let rims = match chart { Chart::Collar(k) => k..k+1,Chart::Sheet(_) => 0..tube.pinches.len(),Chart::End(_) | Chart::Band(..) => 0..0 };
    rims.flat_map(|k| beside_edges_on(tube,chart,k,edges,tol,feature)).collect()
}

/// `beside_edges` on the rim of the pinch `k`.
fn beside_edges_on(tube: &Tube,chart: Chart,k: usize,edges: &[Vec<[f64;2]>],tol: f64,feature: f64) -> Vec<[f64;2]> {
    let pinch = &tube.pinches[k];
    let field = Depth {tube,chart,within:tol,holes:&[]};
    let rho = pinch.rho;
    // (a point the instants beside its own hold is inside the sweep, below nought: on the kept side
    // of a fold, within the rounding of its edge, the reading is that — the forward member's collar
    // at ψ 255.32°, where the walk stopped and the trim at 257.14° was never seeded)
    let value = |uv: [f64;2]| -> Option<f64> { match field.reading(uv)?.1 { Reading::Far(c) => Some(c.depth),Reading::Alone => Some(f64::INFINITY),
        Reading::Near => Some(f64::NEG_INFINITY) } };
    // (an end on the rim: its rim's sign and angle)
    let on = |q: [f64;2]| -> Option<(f64,f64)> { match chart {
        Chart::Collar(_) => (q[1].abs() >= rho*(1.-HALF_READ)).then(|| (q[1].signum(),q[0])),
        Chart::Sheet(side) => (pinch.side(q).abs() <= HALF_READ*rho).then(|| pinch.psi(side,q).map(|psi| (side,psi)))?,
        Chart::End(_) | Chart::Band(..) => None,
    } };
    let rim = |sign: f64,psi: f64| -> Option<[f64;2]> { match chart { Chart::Collar(_) => Some([psi,sign*rho]),_ => pinch.rim(sign,psi) } };
    let mut out = Vec::new();
    for e in edges {
        for q in [e[0],e[e.len()-1]] {
            let Some((sign,psi)) = on(q) else { continue };
            let Some(p) = tube.collar_at(k,psi,sign*rho) else { continue };
            let rate = norm(p.x_th);
            if !(rate > 0.) { continue }
            for way in [1.,-1.] {
                let at = |s: f64| rim(sign,psi+way*s/rate);
                let mut s = tol;
                let mut below: Option<f64> = None;
                while s <= feature {
                    let Some(x) = at(s) else { break };
                    if tube.side(chart,x).is_some_and(|v| v > 0.) {
                        match value(x) {
                            Some(v) if v < 0. => below = Some(s),
                            Some(_) => {
                                if let Some(a) = below {
                                    let (mut a,mut b) = (a,s);
                                    loop {
                                        let m = 0.5*(a+b);
                                        if !(m > a && m < b) { break }
                                        if at(m).and_then(value).is_some_and(|v| v < 0.) { a = m } else { b = m }
                                    }
                                    if let Some(x) = at(b) { out.push(x) }
                                }
                                break
                            }
                            None => break,
                        }
                    } else if below.is_some() { break }
                    s *= 2.;
                }
            }
        }
    }
    out
}
