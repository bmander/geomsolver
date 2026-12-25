//! **A contact wall, proved** (#814): a posed run whose section is where a strip of a tool's surface
//! touches its own motion (`family::Run::Contact`) stands at the root `a` of
//! `g(a, t) = N · (v₀ + ω × S)` on each line `t` across the strip, and was read within a measured
//! miss of the series that leads Newton's method to it. The root is enclosed here from `g` itself.
//!
//! Over a box of the wall the line `t`, the twist `(ω, v₀)` and its rate are intervals. Over a
//! stretch `B` of the way along, `g_a` and `g_t` are enclosed from the surface's second partials
//! (`jets`); with `m` the middle of `B` and `t_m` of the lines, each line's root in `B` stands in
//! `N = m − (g(m, t_m) + g_t (t − t_m)) / g_a`, and where `N ⊂ B` and `g_a` keeps off nought each
//! line has one there and one only. **It is the root the wall is read at**: Newton's method from the
//! series' value `p`, whose steps, `g_a` changing by less than twice over `B`, each leave it nearer
//! the root than it was, on the stretch about the root that `p` stands at the end of, held in `B` too.
//! The root's rates are `−g_t ∂t / g_a`, no series' rate.
use super::{add3,cross3,dot3,scale3,Enclosed,I3,Iv,Patch};
use crate::family::{summed_enclosed,Across,CONTACT_ENDS,CONTACT_MISS,CONTACT_SEEDS,CONTACT_TWIST};
use crate::jets::{self,J};

/// How often the stretch the root is sought in is grown to hold what Newton's operator gives.
const GROWN: usize = 5;

/// How often the root's stretch, once proved, is narrowed by the same operator at the most.
const NARROWED: usize = 4;

/// The strip over a box of its `(a, t)`: its patch in the tool's frame, its parameters' rates in `a`
/// and `t`, and `g` with its rates — nought where only `g` is asked.
struct Read { e: Patch<2>,pa: [Iv;2],pt: [Iv;2],n: I3,g: Iv,ga: Iv,gt: Iv }

fn read(x: &Across,a: Iv,t: Iv,(omega,v0): (I3,I3),rates: bool) -> Option<Read> {
    let (uv,pa,pt) = x.uv_enclosed(a,t);
    let bx = [uv[0].bounds()?,uv[1].bounds()?];
    let e = x.surface.enclose(bx);
    if !(e.proved && e.bounded()) { return None }
    let n = cross3(e.d[0],e.d[1]);
    let vel = add3(v0,cross3(omega,e.at));
    let nought = Iv::point(0.);
    let mut out = Read {e,pa,pt,n,g:dot3(n,vel),ga:nought,gt:nought};
    if rates {
        let [suu,suv,svv] = super::second_partials(&x.surface,bx,&e).or_else(|| {
            let j = jets::surface(&x.surface,J::var(0,uv[0]),J::var(1,uv[1]))?;
            Some([[0,0],[0,1],[1,1]].map(|[k,l]| std::array::from_fn(|c| j[c].partial(k).d(l))))
        })?;
        let [su,sv] = e.d;
        let nu = add3(cross3(suu,sv),cross3(su,suv));
        let nv = add3(cross3(suv,sv),cross3(su,svv));
        let gu = dot3(nu,vel)+dot3(n,cross3(omega,su));
        let gv = dot3(nv,vel)+dot3(n,cross3(omega,sv));
        out.ga = gu*pa[0]+gv*pa[1];
        out.gt = gu*pt[0]+gv*pt[1];
    }
    Some(out)
}

/// **The run with numbers `n`, running at `dn`, over `u`, in the tool's frame**: its point, and its
/// rates in `u` and in `s` along the strip (the pose's own rate left to the caller). `None` where the
/// root is not proved: `g_a` not off nought, a stretch that does not close, or a surface with no
/// second partials enclosed.
pub(super) fn contact(x: &Across,n: &[Iv],dn: &[Iv],u: Iv) -> Option<Patch<2>> {
    let v3 = |n: &[Iv],i: usize| -> I3 { [n[i],n[i+1],n[i+2]] };
    let series = &n[CONTACT_SEEDS..];
    let (p,_) = summed_enclosed(series,u);
    let [p0,p1] = p.bounds()?;
    let twist = (v3(n,CONTACT_TWIST),v3(n,CONTACT_TWIST+3));
    let dt = n[CONTACT_ENDS+1]-n[CONTACT_ENDS];
    let t = n[CONTACT_ENDS]+u*dt;
    let tm = Iv::point(t.bounds().map(|_| t.mid())?);
    // (the root as the wall reads it, polished until a step moves it by its rounding)
    let round = 1e-15*(p0.abs().max(p1.abs())+x.width());
    let slack = x.slack(series.len())+2.*n[CONTACT_MISS].hi().max(0.)+round;
    let room = 0.1*(p1-p0)+slack;
    let mut b = [p0-room,p1+room];
    // Newton's operator over a stretch whose reading is `r`
    let newton = |[a,b]: [f64;2],r: &Read| -> Option<[f64;2]> {
        let m = Iv::point(0.5*(a+b));
        (m-(read(x,m,tm,twist,false)?.g+r.gt*(t-tm))/r.ga).bounds()
    };
    for _ in 0..GROWN {
        let over = Iv::new(b[0],b[1]);
        let r = read(x,over,t,twist,true)?;
        let (l,h) = (r.ga.lo(),r.ga.hi());
        // (off nought, and changing by less than twice)
        if !(l > 0. && h < 2.*l || h < 0. && l > 2.*h) { return None }
        let [n0,n1] = newton(b,&r)?;
        // the stretch about every root in it that its series' value stands at the end of
        let far = (n1-p0).max(p1-n0);
        let need = [n0-far,n1+far];
        if need[0] > b[0] && need[1] < b[1] {
            let mut at = [n0,n1];
            let mut r = read(x,Iv::new(n0,n1),t,twist,true)?;
            for _ in 0..NARROWED {
                if r.ga.has_zero() { return None }
                let [l,h] = newton(at,&r)?;
                let next = [l.max(at[0]),h.min(at[1])];
                // (its rounding's width, or no narrower: the last)
                if !(next[1]-next[0] < 0.5*(at[1]-at[0])) || at[1]-at[0] <= round { break }
                at = next;
                r = read(x,Iv::new(at[0]-round,at[1]+round),t,twist,true)?;
            }
            if r.ga.has_zero() { return None }
            let local = |da: Iv,dt: Iv| add3(scale3(r.e.d[0],r.pa[0]*da+r.pt[0]*dt),scale3(r.e.d[1],r.pa[1]*da+r.pt[1]*dt));
            let dts = dn[CONTACT_ENDS]+u*(dn[CONTACT_ENDS+1]-dn[CONTACT_ENDS]);
            // the twist's own rate, read on the root's point
            let gs = dot3(r.n,add3(v3(dn,CONTACT_TWIST+3),cross3(v3(dn,CONTACT_TWIST),r.e.at)));
            let p = Patch {at:r.e.at,d:[local(-(r.gt*dt)/r.ga,dt),local(-(gs+r.gt*dts)/r.ga,dts)],proved:true};
            return p.bounded().then_some(p)
        }
        let room = 0.05*(need[1]-need[0])+round;
        b = [need[0]-room,need[1]+room];
    }
    None
}

/// **A contact wall's box and its patch, proved over it whole or over the parts it is halved into**
/// (`Sheet::tiles`): the root of a wide box is not isolated — `g_a` read over it holds nought, its
/// terms taken apart — where that of a small one is, and a search drops most of a wall while its
/// boxes are wide. So the wall is laid in tiles once, each halved the way `g_a` is read the
/// wider over until its root is proved, and a wide box is the hull of the tiles it covers.
pub(crate) struct Tile { over: [[f64;2];2],patch: Patch<2>,middle: I3,parts: Option<Box<[Tile;2]>> }

/// How many times a tile is halved at the most, and the most tiles a piece of a wall is laid in: a
/// wall may have a point where no box's root is proved (`g_a` nought there).
const DEEPEST: usize = 14;
const MOST: usize = 4096;

impl Tile {
    /// The wall's piece `j` over `over`, laid in at most `left` tiles.
    fn new(sheet: &crate::family::Sheet,j: usize,over: [[f64;2];2],depth: usize,left: usize) -> Tile {
        let patch = sheet.piece_enclosed(j,over[0],over[1],None);
        let mid = over.map(|[a,b]| 0.5*(a+b));
        if patch.proved || depth == DEEPEST || left < 3 {
            let c = sheet.piece_enclosed(j,[mid[0];2],[mid[1];2],None);
            return Tile {over,patch:Patch {proved:patch.proved && c.proved,..patch},middle:c.at,parts:None}
        }
        // (the way that keeps the root from being isolated: the one `g_a` is read wider over)
        let [across,along] = [[over[0],[mid[1];2]],[[mid[0];2],over[1]]].map(|bx| sheet.slope_spread(j,bx));
        let k = if along > across { 1 } else { 0 };
        let (mut a,mut b) = (over,over);
        a[k][1] = mid[k];
        b[k][0] = mid[k];
        let parts = [a,b].map(|over| Tile::new(sheet,j,over,depth+1,(left-1)/2));
        Tile {over,patch:parts[0].patch.hull(parts[1].patch),middle:parts[0].middle,parts:Some(Box::new(parts))}
    }
    /// The hull of the tiles `bx` reaches, each of those it cuts through read over the part it
    /// takes by the tile's rates about its middle, and whether it covers one whole.
    fn over(&self,bx: &[[f64;2];2],out: &mut Option<Patch<2>>,whole: &mut bool) {
        // (one it only touches along a side holds nothing its neighbour does not)
        if (0..2).any(|k| { let ([a,b],[l,h]) = (bx[k],self.over[k]); b < l || a > h || b > a && (b == l || a == h) }) { return }
        let covered = (0..2).all(|k| bx[k][0] <= self.over[k][0] && self.over[k][1] <= bx[k][1]);
        let mut patch = self.patch;
        if !covered {
            if let Some(parts) = &self.parts { for p in parts.iter() { p.over(bx,out,whole) } return }
            let by: [Iv;2] = std::array::from_fn(|k| {
                let [l,h] = self.over[k];
                Iv::new(bx[k][0].max(l),bx[k][1].min(h))-Iv::point(0.5*(l+h))
            });
            patch.at = std::array::from_fn(|k| patch.at[k].meet(self.middle[k]+patch.d[0][k]*by[0]+patch.d[1][k]*by[1]));
        }
        *whole |= covered;
        *out = Some(match *out { Some(h) => h.hull(patch),None => patch });
    }
}

impl crate::family::Sheet {
    /// How wide `g_a` is read over a box of a contact wall's piece `j` where its series stands,
    /// against its size there: what keeps the root from being isolated.
    fn slope_spread(&self,j: usize,[u,s]: [[f64;2];2]) -> f64 {
        let crate::family::Run::Contact(x) = &self.run else { return 0. };
        let [s0,s1] = self.stations.spans[j];
        let (mid,half) = (0.5*(s0+s1),0.5*(s1-s0));
        let t = (Iv::new(s[0],s[1])-Iv::point(mid))/Iv::point(half);
        let n: Vec<Iv> = self.coefficients(j).iter().map(|a| a.iter().rev().fold(Iv::point(0.),|acc,&c| acc*t+c)).collect();
        let u = Iv::new(u[0],u[1]);
        let v3 = |i: usize| -> I3 { [n[i],n[i+1],n[i+2]] };
        let (a,_) = summed_enclosed(&n[CONTACT_SEEDS..],u);
        let across = n[CONTACT_ENDS]+u*(n[CONTACT_ENDS+1]-n[CONTACT_ENDS]);
        let ga = read(x,a,across,(v3(CONTACT_TWIST),v3(CONTACT_TWIST+3)),true).and_then(|r| r.ga.bounds());
        ga.map_or(f64::INFINITY,|[l,h]| (h-l)/(0.5*(l+h)).abs())
    }
    /// **A contact wall over a box of its piece `j` read from its tiles**, where it covers one whole
    /// or its own root is not proved: `None` for any other wall, for a box running past the wall,
    /// and where the box's own patch is as proved as its tiles'.
    pub(super) fn contact_tiled(&self,j: usize,u: [f64;2],s: [f64;2]) -> Option<Patch<2>> {
        let crate::family::Run::Contact(_) = self.run else { return None };
        let sp = self.stations.spans[j];
        let u = [u[0].min(u[1]),u[0].max(u[1])];
        if u[0] < 0. || u[1] > 1. || s[0] < sp[0] || s[1] > sp[1] { return None }
        // (a box small beside every tile there is reads its own)
        let small = u[1]-u[0] < 0.5f64.powi(DEEPEST as i32);
        if small { return None }
        let tiles = self.tiles.get(|| self.stations.spans.iter().enumerate().map(|(j,sp)| Tile::new(self,j,[[0.,1.],*sp],0,MOST)).collect());
        let (mut out,mut whole) = (None,false);
        tiles[j].over(&[u,s],&mut out,&mut whole);
        if whole { return out }
        let own = self.piece_enclosed(j,u,s,None);
        if own.proved { return Some(own) }
        out.filter(|h| h.proved).or(Some(own))
    }
}
