//! What a B-rep measures, read off its loops: the volume by the divergence theorem, each face's
//! flux turned into a line integral round its loops in its own parameters (Green's theorem), so
//! nothing is meshed and a face of revolution is integrated as exactly as a plane.
//!
//! `V = ⅓ Σ_F ∬_F X·n dA`, and on a face `X·n dA = s g(u, v) du dv` with `g = S·(S_u × S_v)` and
//! `s = ±1` its sense. With `G(u, v) = ∫_0^u g(σ, v) dσ`, Green's theorem gives
//! `∬_D g du dv = ∮_∂D G dv` round the domain counter-clockwise — and a face's loops run
//! counter-clockwise exactly when it is not reversed, so `∮ G dv` round its loops as stored is
//! its flux, whichever its sense. On a polynomial B-spline face the flux's `G` is tabled exactly
//! from a knot of its own (`Prefix`); every other reading of a net's face takes `G` cell by cell,
//! from the knot line bounding each stretch's strip (`Cells`); and every loop is closed in the
//! face's parameters across the gaps a kernel's loops leave between uses — Green's theorem holds
//! for a closed curve only, and unclosed the gaps times `G` were 3e-6 of the pinion, and moved with
//! the origin.
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{Curve,Surface,Uv,V};
use super::nurbs::{Basis,Net};
use super::topo::{Brep,EdgeCurve,Face,Pcurve};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};

/// Ten-point Gauss–Legendre nodes and weights on [−1, 1].
const GAUSS: [(f64,f64);10] = [
    (-0.9739065285171717,0.0666713443086881),(-0.8650633666889845,0.1494513491505806),
    (-0.6794095682990244,0.2190863625159820),(-0.4333953941292472,0.2692667193099963),
    (-0.1488743389816312,0.2955242247147529),(0.1488743389816312,0.2955242247147529),
    (0.4333953941292472,0.2692667193099963),(0.6794095682990244,0.2190863625159820),
    (0.8650633666889845,0.1494513491505806),(0.9739065285171717,0.0666713443086881),
];

/// `∫_a^b f` by ten-point Gauss–Legendre on `pieces` equal pieces.
pub(crate) fn gauss(a: f64,b: f64,pieces: usize,f: &mut dyn FnMut(f64) -> f64) -> f64 {
    let h = (b-a)/pieces as f64;
    let mut sum = 0.;
    for p in 0..pieces {
        let mid = a+h*(p as f64+0.5);
        for &(x,w) in &GAUSS { sum += w*f(mid+x*h/2.); }
    }
    sum*h/2.
}

/// The Kronrod nodes of `GAUSS` (its 21-point extension, exact for a polynomial of degree 31):
/// the eleven it adds, with their weights, and the weights it gives `GAUSS`'s ten (in its order).
const KRONROD: [(f64,f64);11] = [
    (-0.9956571630258081,0.011694638867371874),(-0.9301574913557082,0.054755896574351996),
    (-0.7808177265864169,0.09312545458369760),(-0.5627571346686047,0.12349197626206585),
    (-0.2943928627014602,0.14277593857706008),(0.,0.1494455540029169),
    (0.2943928627014602,0.14277593857706008),(0.5627571346686047,0.12349197626206585),
    (0.7808177265864169,0.09312545458369760),(0.9301574913557082,0.054755896574351996),
    (0.9956571630258081,0.011694638867371874),
];
const KRONROD_GAUSS: [f64;10] = [
    0.032558162307964727,0.07503967481091995,0.10938715880229764,0.13470921731147333,
    0.14773910490133849,0.14773910490133849,0.13470921731147333,0.10938715880229764,
    0.07503967481091995,0.032558162307964727,
];

/// **One stretch of a use between its breaks, checked**: the ten-point rule (`gauss` on one
/// piece), kept where its 21-point Kronrod extension, which reuses its nodes, agrees with it to a
/// part in 1e-13 of `∫|f|` or within `floor`; else the extension, where its own error as QUADPACK
/// estimates it is within that; otherwise the stretch `settled`. Ten nodes read most
/// stretches of a spline to their last bits, and those read as they always were, to the bit; but a
/// stretch is not one polynomial of a degree ten read — `G` along a curve, an area's `|S_u × S_v|`,
/// a rational sheet — and unchecked, a file's edge one knot of whose curve stood a hair past its
/// start had its whole half turn about a rational net read by ten, a face's area 3.8e-5 off
/// (brep-bench's frustum screwed across a ring sector, its drum leaning across a turn 1.7e-6).
fn checked(a: f64,b: f64,floor: f64,f: &mut dyn FnMut(f64) -> f64) -> f64 {
    let (mid,h) = ((a+b)/2.,(b-a)/2.);
    let mut at = Vec::with_capacity(GAUSS.len());
    let ten = gauss(a,b,1,&mut |t| { let y = f(t); at.push(y); y });
    let (mut k,mut size) = (0.,0.);
    for (&y,&w) in at.iter().zip(&KRONROD_GAUSS) { k += w*y; size += w*y.abs(); }
    for &(x,w) in &KRONROD { let y = f(mid+x*h); k += w*y; size += w*y.abs(); }
    let (k,size) = (k*h,size*h.abs());
    let within = (1e-13*size).max(floor);
    let off = (k-ten).abs();
    // (the extension's own error by QUADPACK's estimate, `(200 |K − G|)^1.5` of the size: within
    // the budget, it is read)
    if off <= within { ten } else if size > 0. && size*(200.*off/size).dpowf(1.5).min(1.) <= within { k } else { settled(a,b,1,floor,f) }
}

/// How a stretch is read, and so what it steps over (`unseen`): by the ten-point rule alone, or by it
/// where its Kronrod extension agrees, else by the extension on each half (`checked_halves`; what
/// settles an edge does no worse).
#[derive(Clone,Copy,PartialEq)]
enum Reads { Ten,Checked }

/// **Where a curve moves between a rule's nodes unseen**: `knots`' stretches halved, what `by` makes of
/// the curve's rate held against what it is, the way from one end to the other. Two rules agree on what
/// neither sees — a conic of weight 1e4 stands still at every node of both — and the ends do not. `at`
/// is the curve's point and rate; a way a part in 1e9 of the curve's own is let be, so a curve the
/// reading follows has no cut, and what is cut is at most what the curve has to go.
fn unseen(knots: &[f64],by: Reads,at: &dyn Fn(f64) -> (V,V)) -> Vec<f64> {
    let mut left: Vec<(f64,f64,usize)> = knots.windows(2).map(|w| (w[0],w[1],0)).collect();
    let ends: Vec<V> = knots.iter().map(|&t| at(t).0).collect();
    let far = |p: V,q: V| crate::util::space::distance(p,q);
    let extent = ends.windows(2).map(|w| far(w[0],w[1])).sum::<f64>().max(far(ends[0],at(0.5*(knots[0]+knots[knots.len()-1])).0));
    // (a line the surface collapses, or one standing far out, moves by its rounding alone)
    let bar = 1e-9*extent+1e-13*ends.iter().map(|&p| norm(p)).fold(0.,f64::max);
    // the way by the ten-point rule, and by its extension where that is asked for
    let ways = |a: f64,b: f64,extended: bool| -> (V,V) {
        let (mid,h) = ((a+b)/2.,(b-a)/2.);
        let (mut ten,mut more) = ([0.;3],[0.;3]);
        for (&(x,w),&k) in GAUSS.iter().zip(&KRONROD_GAUSS) {
            let d = at(mid+x*h).1;
            for i in 0..3 { ten[i] += w*h*d[i]; more[i] += k*h*d[i]; }
        }
        if extended { for &(x,w) in &KRONROD { let d = at(mid+x*h).1; for i in 0..3 { more[i] += w*h*d[i]; } } }
        (ten,more)
    };
    let mut cuts = Vec::new();
    while let Some((a,b,depth)) = left.pop() {
        let way = sub(at(b).0,at(a).0);
        let mid = (a+b)/2.;
        let (ten,more) = ways(a,b,by == Reads::Checked);
        let off = far(ten,way);
        if !(off > bar) || cuts.len() == MISSED || depth == 60 || mid == a || mid == b { continue }
        // (the extension parting from the rule by what the rule is off, or near it, says so, and the
        // halves are read; the two agreeing on a wrong way say nothing. The halves are held to the
        // ten-point rule, their extension's margin left for what is harder to read than the way: at a
        // weight of 100 it reads the way to 1e-9 and the area 3.5e-6 off)
        if by == Reads::Checked && far(ten,more) > 0.5*off && far(add(ways(a,mid,false).0,ways(mid,b,false).0),way) <= bar { continue }
        cuts.push(mid);
        left.extend([(a,mid,depth+1),(mid,b,depth+1)]);
    }
    cuts
}

/// The places of an edge on a rational spline that `unseen` cuts it at, between its `breaks`: where it
/// runs in a hair of its span.
fn edge_unseen(e: &super::topo::Edge,breaks: &[f64]) -> Vec<f64> {
    let EdgeCurve::Curve(q @ Curve::BSpline(n)) = &e.curve else { return Vec::new() };
    if !n.is_rational() || !(e.t[1] > e.t[0]) { return Vec::new() }
    let mut knots = vec![e.t[0]];
    knots.extend(breaks.iter().copied().filter(|&t| t > e.t[0] && t < e.t[1]));
    knots.push(e.t[1]);
    knots.sort_by(f64::total_cmp);
    unseen(&knots,Reads::Checked,&|t| q.d1(t))
}

/// How far one weight of a net stands over another before its spans are asked for what a rule steps over
/// in them: a round's stand within two of each other, and ten nodes read a span of five to 1e-12.
const UNEVEN: f64 = 4.;

/// **A rational net cut where its spans hide a sharp turn** (#1770), once a net and kept in it: a knot
/// more wherever `unseen` cuts one of its lines — at each knot across and midway between — the same
/// surface point for point, so its cells (`by_cells`) are each what the rules can read. None for a net
/// with nothing to cut, a polynomial one (its rates, and its flux, are what a rule reads exactly) and
/// one whose weights stand near each other.
fn cut_where_sharp(net: &Net) -> Option<&std::sync::Arc<Net>> {
    let weights = net.weights.as_ref()?;
    net.kept().cut.get(|| {
        let (lo,hi) = weights.iter().flatten().fold((f64::INFINITY,0f64),|(l,h),w| (l.min(w.abs()),h.max(w.abs())));
        if hi <= UNEVEN*lo { return None }
        let domain = net.domain();
        let knots: [Vec<f64>;2] = std::array::from_fn(|k| {
            let mut x = vec![domain[k][0]]; x.extend(net.breaks(k,domain[k])); x.push(domain[k][1]); x
        });
        let cuts: [Vec<f64>;2] = std::array::from_fn(|k| {
            let across = &knots[1-k];
            let lines = across.iter().copied().chain(across.windows(2).map(|w| 0.5*(w[0]+w[1])));
            let mut cuts: Vec<f64> = lines.flat_map(|l| unseen(&knots[k],Reads::Checked,&|w| {
                let (x,su,sv) = if k == 0 { net.d1(w,l) } else { net.d1(l,w) };
                (x,[su,sv][k])
            })).collect();
            cuts.sort_by(f64::total_cmp);
            cuts.dedup();
            cuts
        });
        if cuts.iter().all(|c| c.is_empty()) { return None }
        let cut = net.knotted(&cuts[0],&cuts[1]);
        // (cut once: what is left in it, past the cuts `unseen` makes, is read as it stands)
        cut.kept().cut.get(|| None);
        Some(std::sync::Arc::new(cut))
    }).as_ref()
}

/// **Where a stretch must be cut for the ten-point rule to read it** (`sharp` in `integrated`): `[a, b]` halved
/// where the rule and its Kronrod extension part by more than `within`, on pieces of the length the set
/// rule takes. Each cut is of the sharpest piece left, `CUTS` at most, and no piece's error is chased
/// that `UNHELPED` halvings running have not halved: beside a pole the integrand is its own rounding.
/// Nor one no more than the piece's own noise makes (`noise`), wherever that stands above `within`: a
/// surface whose points are solved for (a swept face's contact) reads to 1e-11, not to rounding, and two
/// rules part by that however short the piece.
fn sharp_cuts(a: f64,b: f64,pieces: usize,within: f64,f: &mut dyn FnMut(f64) -> f64) -> Vec<f64> {
    let mut off = |a: f64,b: f64| -> f64 {
        let (mid,h) = ((a+b)/2.,(b-a)/2.);
        let mut at = [0.;10];
        let mut n = 0;
        let ten = gauss(a,b,1,&mut |t| { let y = f(t); at[n] = y; n += 1; y });
        let k = at.iter().zip(&KRONROD_GAUSS).map(|(y,w)| w*y).sum::<f64>()+KRONROD.iter().map(|&(x,w)| w*f(mid+x*h)).sum::<f64>();
        let off = (k*h-ten).abs();
        if off > within && off <= noise(a,b,&at,f)*(b-a) { 0. } else { off }
    };
    let h = (b-a)/pieces as f64;
    let mut left: Vec<(f64,f64,f64,usize)> = (0..pieces).map(|i| { let (x,y) = (a+i as f64*h,a+(i+1) as f64*h); (x,y,off(x,y),0) }).collect();
    let mut cuts = Vec::new();
    while cuts.len() < CUTS {
        let Some(i) = (0..left.len()).filter(|&i| left[i].2 > within && left[i].3 < UNHELPED)
            .max_by(|&i,&j| left[i].2.total_cmp(&left[j].2)) else { break };
        let (x,y,e,stalled) = left.swap_remove(i);
        let m = 0.5*(x+y);
        if m == x || m == y { continue }
        let (lo,hi) = (off(x,m),off(m,y));
        let stalled = if lo+hi > 0.5*e { stalled+1 } else { 0 };
        cuts.push(m);
        left.extend([(x,m,lo,stalled),(m,y,hi,stalled)]);
    }
    // (cut at all, the set rule's own pieces are cuts of it too)
    if !cuts.is_empty() { cuts.extend((1..pieces).map(|i| a+i as f64*h)) }
    cuts
}

/// **What a function's values over `[a, b]` are known to**: its second difference about each of the
/// ten-point rule's nodes (`at` its values there), a step apart so short that no feature a rule reads over the
/// piece shows in it, and of the ten the middle one, so that a turn standing at a few of them says nothing.
fn noise(a: f64,b: f64,at: &[f64;10],f: &mut dyn FnMut(f64) -> f64) -> f64 {
    let (mid,h) = ((a+b)/2.,(b-a)/2.);
    let step = 1e-8*(b-a);
    let mut off: [f64;10] = std::array::from_fn(|i| { let t = mid+GAUSS[i].0*h; (f(t-step)-2.*at[i]+f(t+step)).abs() });
    off.sort_by(f64::total_cmp);
    off[5]
}

/// The most cuts `unseen` makes of a curve: two runs, each a hair from its knot, on some forty spans.
const MISSED: usize = 4096;
/// The error `G` is held to along a face's probed lines, of its size over the face.
const BOUNDED: f64 = 1e-13;
/// The most cuts one probed stretch asks for (`sharp_cuts`).
const CUTS: usize = 128;
/// How many halvings running that halve no error a piece is given (`sharp_cuts`).
const UNHELPED: usize = 4;

/// **`checked`, its work bounded**: the ten-point rule where its Kronrod extension agrees with it,
/// else the extension on each half of `[a, b]` — never refined further.  A cell's spans and
/// columns (`Cells`) are read so: a span across a fold of a sheet trimmed there (`|S_u × S_v|`
/// kinked, beyond the face, where the table's whole cells cancel) refined to its last bits, a
/// column's span by span inside a column's node by node, read a face of the crossed forward member
/// 1.23e9 times. They agree to `bar` of the integral of the size of `f` (`EXACT`, or what is asked
/// of a reading: `area_to`).
fn checked_halves(a: f64,b: f64,bar: f64,f: &mut dyn FnMut(f64) -> f64) -> f64 {
    let (mid,h) = ((a+b)/2.,(b-a)/2.);
    let mut at = Vec::with_capacity(GAUSS.len());
    let ten = gauss(a,b,1,&mut |t| { let y = f(t); at.push(y); y });
    let (mut k,mut size) = (0.,0.);
    for (&y,&w) in at.iter().zip(&KRONROD_GAUSS) { k += w*y; size += w*y.abs(); }
    for &(x,w) in &KRONROD { let y = f(mid+x*h); k += w*y; size += w*y.abs(); }
    if (k*h-ten).abs() <= bar*size*h.abs() { return ten }
    let kronrod = |a: f64,b: f64,f: &mut dyn FnMut(f64) -> f64| {
        let (mid,h) = ((a+b)/2.,(b-a)/2.);
        let mut k = 0.;
        for (&(x,_),&w) in GAUSS.iter().zip(&KRONROD_GAUSS) { k += w*f(mid+x*h) }
        for &(x,w) in &KRONROD { k += w*f(mid+x*h) }
        k*h
    };
    kronrod(a,mid,f)+kronrod(mid,b,f)
}

/// How near a cell's two rules agree for the first to be taken (`checked_halves`), and the least part of
/// a face's own size its integrals are settled to (`integrated`), where a measure is read.
const EXACT: f64 = 1e-13;

/// The two-point Gauss rule over `[a, b]`: exact for a cubic.
fn gauss2(a: f64,b: f64,mut f: impl FnMut(f64) -> f64) -> f64 {
    let (m,h) = ((a+b)/2.,(b-a)/2.);
    let k = h/3f64.sqrt();
    h*(f(m-k)+f(m+k))
}

/// **A swept sheet's face across its fold, read by columns** (#880 T1b): where a carried section's
/// sheet folds at the face (`blend::Blend`, its area factor below `ON_FOLD` at a point of a use
/// its box was read from — the fold point's path, where the sheet's two rates run together; a
/// sheet whose rates merely lean together, below `NEAR_FOLD` across its box without folding, a
/// spline bar screwed four turns, took the columns at every reading the trim made of it, eight
/// times its build), a point beside the fold stands in the parameters at the square root of its
/// distance in space, so a use's curve inverted onto the sheet there is off along the fold's way by that much.
/// Green's theorem (`integrated`) reads it through `G`, the integrand gathered from the face's
/// middle, which is no smaller there, and on the ball screwed tighter than its radius two such faces
/// read 1.65e-7 and 4e-8 off their own boundaries. Read instead as `∬ g du dv` column by column in
/// `u` — each column's crossings with the loops bisected on the uses' own curves, `g` gathered
/// between them — the error stands where `g` itself vanishes, at the fold. `None` for any other
/// face, and for a sheet running round (a period), whose columns would wrap.
fn by_columns(b: &Brep,f: &Face,what: What,lo: Uv,hi: Uv) -> Option<f64> {
    let s = &f.surface;
    if s.periods().iter().any(Option::is_some) || !(hi[0] > lo[0] && hi[1] > lo[1]) { return None }
    // each use, its curve in the parameters read at points along its edge (in the loop's order)
    const N: usize = 256;
    let uses: Vec<(&Pcurve,&super::topo::Edge,Vec<(f64,Uv)>)> = f.loops.iter().flatten().map(|c| {
        let e = &b.edges()[c.edge.index()];
        let mut pts: Vec<(f64,Uv)> = (0..=N).map(|k| { let t = e.t[0]+(e.t[1]-e.t[0])*k as f64/N as f64; (t,c.pcurve.at(t,e,s,b.vertices())) }).collect();
        if c.reversed { pts.reverse() }
        (&c.pcurve,e,pts)
    }).collect();
    // the columns' crossings: each sampled stretch of a use astride `u`, bisected on its own curve
    let mut column = |u: f64| -> f64 {
        let mut vs: Vec<f64> = Vec::new();
        for &(pc,e,ref pts) in &uses {
            for w in pts.windows(2) {
                let ((t0,p),(t1,q)) = (w[0],w[1]);
                if (p[0] < u) == (q[0] < u) { continue }
                let below = p[0] < u;
                let (x,y) = crate::util::roots::bisect(t0,t1,|x,y| 0.5*(x+y),|x,y| { let m = 0.5*(x+y); m != x && m != y },
                    |m| (pc.at(m,e,s,b.vertices())[0] < u) == below);
                vs.push(pc.at(0.5*(x+y),e,s,b.vertices())[1]);
            }
        }
        vs.sort_by(f64::total_cmp);
        vs.chunks(2).filter(|c| c.len() == 2).map(|c| gauss(c[0],c[1],4,&mut |v| integrand(s,[u,v],what))).sum()
    };
    // over `u`, cut where a column's crossings change: at the uses' ends and where a use turns in `u`
    // (turns a billionth of the box apart one cut: a use along a column turns at its own rounding)
    let mut cuts: Vec<f64> = Vec::new();
    for (_,_,pts) in &uses {
        cuts.extend([pts[0].1[0],pts[pts.len()-1].1[0]]);
        cuts.extend(pts.windows(3).filter(|w| (w[1].1[0]-w[0].1[0])*(w[2].1[0]-w[1].1[0]) < 0.).map(|w| w[1].1[0]));
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|x,y| (*x-*y).abs() <= 1e-9*(hi[0]-lo[0]));
    let total: f64 = cuts.windows(2).map(|w| settled(w[0],w[1],4,0.,&mut column)).sum();
    // the face's side, as Green's theorem takes it: the way its loops run round the parameters
    // (a weighed area's sign is its caller's, read off its area the same way: `face_moments`)
    Some(match what {
        What::Area => total.abs(),
        What::Weighed(_) => total,
        _ => total*f.loops.iter().map(|l| b.loop_area(f,l)).sum::<f64>().signum(),
    })
}

/// The area factor (`Surface::area_factor`) a swept sheet's face is read by columns below, at a
/// point of a use: on the fold point's path, to the rounding of the use's inversion there.
const ON_FOLD: f64 = 1e-6;

/// **What a face's measure integrates**: the flux of `X` or the area — each with its closed forms
/// and tables — or the flux of a field `F(X)`, or the area weighed by `w(X)`, read by the rule
/// alone (`moments`, `face_moments`).
#[derive(Clone,Copy)]
enum What<'a> { Flux,Area,Field(&'a (dyn Fn(V) -> V + Sync)),Weighed(&'a (dyn Fn(V) -> f64 + Sync)) }

impl What<'_> {
    /// Whether it is the area, read by the area's closed forms.
    fn area(self) -> bool { matches!(self,What::Area) }
    /// Whether it is the flux of `X` or the area, which have closed forms and tables.
    fn plain(self) -> bool { matches!(self,What::Flux | What::Area) }
    /// Whether it reads the area factor `|S_u × S_v|`, which kinks where the normal turns over (the
    /// area, weighed or not); a flux reads `S_u × S_v` itself, smooth there.
    fn absolute(self) -> bool { matches!(self,What::Area | What::Weighed(_)) }
}

/// **A face's integrand read once** — `g` at a node of a rule, the tables' and the closed forms'
/// alike — counted under the context (`Counts::reads`), so a test can hold a measure's cost to its
/// count rather than to a clock.
fn read() { crate::util::context::count(crate::util::context::Count::Reads,1) }

/// The integrand of a face's measure at `uv`: the area's `|S_u × S_v|`, the flux's
/// `X · (S_u × S_v)`, a field's `F(X) · (S_u × S_v)` or a weighed area's `w(X) |S_u × S_v|`.
fn integrand(s: &Surface,uv: Uv,what: What) -> f64 {
    read();
    let (x,su,sv) = s.d1(uv);
    integrand_of(x,su,sv,what)
}

/// `integrand` of the point and the derivatives read.
fn integrand_of(x: V,su: V,sv: V,what: What) -> f64 {
    match what {
        What::Flux => dot(x,cross(su,sv)),
        What::Area => norm(cross(su,sv)),
        What::Field(f) => dot(f(x),cross(su,sv)),
        What::Weighed(w) => w(x)*norm(cross(su,sv)),
    }
}

/// `gauss` over `pieces`, then twice as many, keeping the coarser reading where they agree.
/// Otherwise refine each piece locally: a circle passing close to a ball's pole can sweep half
/// a turn of `u` in a tiny part of its span, which six doublings of the whole edge still miss.
pub(crate) fn settled(a: f64,b: f64,pieces: usize,floor: f64,f: &mut dyn FnMut(f64) -> f64) -> f64 {
    let coarse = gauss(a,b,pieces,f);
    let mut size = 0.;
    let fine = gauss(a,b,2*pieces,&mut |t| { let y = f(t); size += y.abs(); y });
    if (fine-coarse).abs() <= 1e-13*fine.abs().max(1e-300) { return coarse }
    // The mean magnitude of the integrand, including where its signed readings cancel. This
    // sets one error budget for the edge, not a relative budget for each vanishing contribution
    // beside a pole: the latter refines rounding noise ever more finely near the singularity.
    let within = (1e-13*size*(b-a).abs()/(2*pieces*GAUSS.len()) as f64).max(floor).max(1e-300);
    let h = (b-a)/pieces as f64;
    let mut rule = |x: f64,y: f64| (gauss(x,y,1,f),0.);
    let cells = (0..pieces).map(|i| {
        let (x,y) = (a+i as f64*h,a+(i+1) as f64*h);
        let whole = rule(x,y).0;
        Reading::new(x,y,whole,0,&mut rule)
    }).collect();
    refined(cells,within,&mut rule)
}

/// The sum of `cells`, the worst read halved until their errors come to `within` or halving stops
/// mending them: `rule(a, b)` an interval's reading, and how far off that is known to be by what it
/// passed over.
fn refined(mut cells: Vec<Reading>,within: f64,rule: &mut dyn FnMut(f64,f64) -> (f64,f64)) -> f64 {
    // Spend the edge's work on the largest estimated error. Keep the best reading if refinement
    // stops improving it: approaching an exact pole can amplify the inverse's rounding, so the
    // finest reading need not be the best. Depth and work are bounded as the doublings were.
    let mut best = cells.iter().map(|c| c.lo+c.hi).sum();
    let mut error = cells.iter().map(Reading::error).sum::<f64>();
    let mut stalled = 0;
    for _ in 0..4096 {
        if error <= within || stalled == 32 { break }
        let Some(i) = (0..cells.len()).filter(|&i| cells[i].depth < 20)
            .max_by(|&i,&j| cells[i].error().total_cmp(&cells[j].error())) else { break };
        let c = cells.swap_remove(i);
        let m = (c.a+c.b)/2.;
        if m == c.a || m == c.b { cells.push(c); break }
        cells.push(Reading::new(c.a,m,c.lo,c.depth+1,rule));
        cells.push(Reading::new(m,c.b,c.hi,c.depth+1,rule));
        let next = cells.iter().map(Reading::error).sum::<f64>();
        if next < error {
            best = cells.iter().map(|c| c.lo+c.hi).sum();
            error = next;
            stalled = 0;
        } else { stalled += 1 }
    }
    best
}

/// One interval's rule and its two halves, reused when that interval is split, and how far off the
/// halves are known to be.
struct Reading { a: f64,b: f64,whole: f64,lo: f64,hi: f64,off: f64,depth: usize }

impl Reading {
    fn new(a: f64,b: f64,whole: f64,depth: usize,rule: &mut dyn FnMut(f64,f64) -> (f64,f64)) -> Reading {
        let m = (a+b)/2.;
        let ((lo,below),(hi,above)) = (rule(a,m),rule(m,b));
        Reading {a,b,whole,lo,hi,off:below+above,depth}
    }
    fn error(&self) -> f64 { (self.lo+self.hi-self.whole).abs()+self.off }
}

/// `settled` of a reading that may fail, doubled `most` times at most: `read(n)` the integral on `n`
/// pieces and the size its rounding is measured against, two readings agreeing to 1e-13 of it or within
/// `floor`; `None` where a reading is. With it, that size, and what the last two readings part by: nought
/// where they agree, and infinite where there was but one.
fn settled_by(pieces: usize,floor: f64,most: usize,read: &mut dyn FnMut(usize) -> Option<(f64,f64)>) -> Option<(f64,f64,f64)> {
    let (mut n,(mut last,mut size),mut parted) = (pieces,read(pieces)?,f64::INFINITY);
    for _ in 0..most {
        n *= 2;
        let (next,sized) = read(n)?;
        size = sized;
        // (the coarser reading kept where the finer agrees with it: a face read well at its first
        // pieces is read as it always was, to the bit)
        if (next-last).abs() <= (1e-13*size.max(1e-300)).max(floor) { return Some((last,size,0.)) }
        parted = (next-last).abs();
        last = next;
    }
    Some((last,size,parted))
}

/// Pieces for an angle-like span, a sixteenth of a turn each.
fn pieces(span: f64,periodic: bool) -> usize {
    if periodic { ((span.abs()/(std::f64::consts::PI/8.)).ceil() as usize).max(1) } else { 4 }
}

/// `n`-point Gauss–Legendre nodes and weights on [−1, 1], by Newton on the Legendre polynomial.
fn rule(n: usize) -> Vec<(f64,f64)> {
    (0..n).map(|i| {
        let mut x = (std::f64::consts::PI*(i as f64+0.75)/(n as f64+0.5)).dcos();
        let mut dp = 1.;
        for _ in 0..100 {
            let (mut p0,mut p1) = (1.,x);
            for k in 2..=n { let p2 = ((2*k-1) as f64*x*p1-(k-1) as f64*p0)/k as f64; p0 = p1; p1 = p2; }
            dp = n as f64*(x*p1-p0)/(x*x-1.);
            let step = p1/dp;
            x -= step;
            if step.abs() < 1e-16 { break }
        }
        (x,2./((1.-x*x)*dp*dp))
    }).collect()
}

/// The stretch of `knots` (rising) holding `t`, the end ones taking what lies past them.
fn span(knots: &[f64],t: f64) -> usize { knots.partition_point(|&k| k <= t).clamp(1,knots.len()-1)-1 }

/// `G(u, v) = ∫_{u₀}^u g(σ, v) dσ` on a polynomial B-spline face, from a `u` knot `u₀` of the face's
/// own (`base`) rather than 0 (which changes `G` by a function of `v` alone, and `∮ F(v) dv` round a
/// closed loop is 0). `g` is a polynomial of degree `3du − 1` in `u` and `3dv − 1` in `v` on each
/// patch, so a Gauss rule of `⌈3du/2⌉` points is exact on a `u` span, and `G` at a `u` knot is exactly
/// the polynomial through `3dv` points of each `v` span: those are tabled as asked for, each `v`
/// span's column filled out from the base knot only as far as a `u` asked reaches — a face of a
/// fitted sheet reaches a part of its hundreds of spans, which were integrated across whole for
/// every column — and `G` anywhere is a table read plus one span's rule.
struct Prefix<'a> {
    net: &'a Net,
    /// The distinct `u` knots across the domain, and the `v` ones.
    us: Vec<f64>,
    vs: Vec<f64>,
    ru: Vec<(f64,f64)>,
    /// Chebyshev points of the second kind on [−1, 1], `3dv` of them.
    nodes: Vec<f64>,
    /// The `u` knot `G` is integrated from.
    base: usize,
    /// Per `v` span, once asked for, its column (`Column`).
    cols: Vec<Option<Column>>,
    /// Per `u` span, once asked for, the net's basis in `u` at each of `ru`'s nodes across it
    /// (`UBasis`): the same for every node of every column, which read it each time anew.
    ubases: Vec<Option<Vec<UBasis>>>,
}

/// The basis in `u` at a node of the rule across a span: the span of the net holding it, and the
/// `du + 1` basis functions there, values and rates.
struct UBasis { span: usize,basis: [Vec<f64>;2] }

/// A `v` span's column of `Prefix`'s table: per node, where the net is read there (`Node`) and `G`
/// at each `u` knot, read over the knots `lo..=hi` (about `base`), every node alike.
struct Column { nodes: Vec<Node>,g: Vec<Vec<f64>>,lo: usize,hi: usize }

/// A row of a net's poles read at one `v`: the point the row's poles make there, and its rate in
/// `v` — at that `v` the sheet and `S_v` are B-spline curves in `u` with these poles.
type Row = (V,V);

/// Where a column's node reads the net: the first of the `dv + 1` poles of each row reaching it,
/// and their basis there, values and rates. A row is read off them as a span of `u` asks for it —
/// a column is filled out only as far as a face reaches, a part of a fitted sheet's hundreds of
/// rows, which were each read and held for every node of every column (70 MB of a sheet's flux).
struct Node { first: usize,basis: [Vec<f64>;2] }

impl<'a> Prefix<'a> {
    /// The table of `net`, integrated from the `u` knot nearest `from`.
    fn new(net: &'a Net,from: f64) -> Prefix<'a> {
        let [du,dv] = net.domain();
        let knots = |k: usize,[a,b]: [f64;2]| { let mut x = vec![a]; x.extend(net.breaks(k,[a,b])); x.push(b); x };
        let (us,vs) = (knots(0,du),knots(1,dv));
        let m = 3*net.dv;
        let nodes = (0..m).map(|k| (std::f64::consts::PI*k as f64/(m-1) as f64).dcos()).collect();
        let cols = (1..vs.len()).map(|_| None).collect();
        let base = if from.is_finite() { (0..us.len()).min_by(|&a,&b| (us[a]-from).abs().total_cmp(&(us[b]-from).abs())).unwrap_or(0) } else { 0 };
        let ubases = (1..us.len()).map(|_| None).collect();
        Prefix {net,us,vs,ru:rule((3*net.du).div_ceil(2)+1),nodes,base,cols,ubases}
    }
    fn g(&self,u: f64,v: f64) -> f64 { read(); let (x,su,sv) = self.net.d1(u,v); dot(x,cross(su,sv)) }
    /// Where the net's rows are read at `v` (`Node`), by the patch of the `v` span starting at
    /// `from` — at that span's far end too, which a B-spline read there takes from the next span:
    /// across a knot of multiplicity `dv` (a net joined in value only, creased) `S_v` jumps, and a
    /// column's end node read so tabled `G` from the wrong side, a family's bar 2.8e-5 off its flux.
    fn node(&self,v: f64,from: f64) -> Node {
        let n = self.net;
        let ([v0,v1],nv) = (n.domain()[1],n.poles[0].len());
        // the span's own knots and poles alone: every `v` is read in its one span
        let s = super::nurbs::span(n.dv,&n.vknots,nv,from);
        let knots = &n.vknots[s-n.dv..=s+n.dv+1];
        super::nurbs::with_basis(n.dv,knots,n.dv+1,v.clamp(v0,v1),1,|sv,bv| Node {first:s+sv-2*n.dv,basis:[bv[0][..=n.dv].to_vec(),bv[1][..=n.dv].to_vec()]})
    }
    /// Row `i` of the net read where `node` reads it (`Row`).
    fn row(&self,node: &Node,i: usize) -> Row {
        let n = self.net;
        let (mut x,mut d) = ([0.;3],[0.;3]);
        for j in 0..=n.dv { let q = n.poles[i][node.first+j]; for c in 0..3 { x[c] += node.basis[0][j]*q[c]; d[c] += node.basis[1][j]*q[c]; } }
        (x,d)
    }
    /// The basis in `u` at `ru`'s nodes across the span from knot `h` of `us` (`UBasis`).
    fn basis_across(&self,h: usize) -> Vec<UBasis> {
        let n = self.net;
        let ([u0,u1],nu) = (n.domain()[0],n.poles.len());
        let (a,b) = (self.us[h],self.us[h+1]);
        let (mid,half) = ((a+b)/2.,(b-a)/2.);
        self.ru.iter().map(|&(x,_)| super::nurbs::with_basis(n.du,&n.uknots,nu,(mid+x*half).clamp(u0,u1),1,|su,bu| {
            UBasis {span:su,basis:[bu[0][..=n.du].to_vec(),bu[1][..=n.du].to_vec()]}
        })).collect()
    }
    /// `across` over the span from knot `h` of `us`, at the `v` `node` reads the net at, by the
    /// curves in `u` its rows make: `g = C·(C' × D)`, by the basis `basis_across` read there — the
    /// node's rows from the `first` on (`rows`, read once for the spans a column is filled across).
    fn across_rows(&self,h: usize,basis: &[UBasis],rows: &[Row],first: usize) -> f64 {
        let n = self.net;
        let (a,b) = (self.us[h],self.us[h+1]);
        let half = (b-a)/2.;
        half*self.ru.iter().zip(basis).map(|(&(_,w),UBasis {span:su,basis:bu})| {
            read();
            let (mut c,mut cu,mut d) = ([0.;3],[0.;3],[0.;3]);
            for i in 0..=n.du {
                let (q,r) = rows[su-n.du+i-first];
                for k in 0..3 { c[k] += bu[0][i]*q[k]; cu[k] += bu[1][i]*q[k]; d[k] += bu[0][i]*r[k]; }
            }
            w*dot(c,cross(cu,d))
        }).sum::<f64>()
    }
    fn across(&self,a: f64,b: f64,v: f64) -> f64 {
        let (mid,h) = ((a+b)/2.,(b-a)/2.);
        h*self.ru.iter().map(|&(x,w)| w*self.g(mid+x*h,v)).sum::<f64>()
    }
    fn big_g(&mut self,u: f64,v: f64) -> f64 {
        let (i,j) = (span(&self.us,u),span(&self.vs,v));
        let (v0,v1) = (self.vs[j],self.vs[j+1]);
        let at = |x: f64| (v0+v1)/2.+x*(v1-v0)/2.;
        let (base,n) = (self.base,self.us.len());
        let mut col = self.cols[j].take().unwrap_or_else(|| Column {nodes:self.nodes.iter().map(|&x| self.node(at(x),v0)).collect(),
            g:vec![vec![0.;n];self.nodes.len()],lo:base,hi:base});
        // filled out to knot `i`, a span at a time, node by node, each node's rows across the spans
        // read once
        if col.hi < i || col.lo > i {
            let up = col.hi < i;
            let spans: Vec<usize> = if up { (col.hi..i).collect() } else { (i..col.lo).rev().collect() };
            for &h in &spans { if self.ubases[h].is_none() { self.ubases[h] = Some(self.basis_across(h)) } }
            let bases: Vec<&[UBasis]> = spans.iter().map(|&h| self.ubases[h].as_deref().unwrap_or(&[])).collect();
            let reach = |f: fn(usize,usize) -> usize| bases.iter().flat_map(|b| b.iter().map(|x| x.span)).reduce(f).unwrap_or(0);
            let (first,last) = (reach(usize::min)-self.net.du,reach(usize::max));
            for (node,g) in col.nodes.iter().zip(&mut col.g) {
                let rows: Vec<Row> = (first..=last).map(|r| self.row(node,r)).collect();
                for (&h,basis) in spans.iter().zip(&bases) {
                    let part = self.across_rows(h,basis,&rows,first);
                    if up { g[h+1] = g[h]+part } else { g[h] = g[h+1]-part }
                }
            }
            if up { col.hi = i } else { col.lo = i }
        }
        // the polynomial through the nodes at `v` (barycentric, the Chebyshev weights)
        let x = (2.*v-v0-v1)/(v1-v0);
        let m = self.nodes.len();
        let (mut num,mut den) = (0.,0.);
        let mut exact = None;
        for (k,&xk) in self.nodes.iter().enumerate() {
            let gk = col.g[k][i];
            if x == xk { exact = Some(gk); break }
            let w = if k%2 == 0 { 1. } else { -1. }*if k == 0 || k == m-1 { 0.5 } else { 1. }/(x-xk);
            num += w*gk;
            den += w;
        }
        self.cols[j] = Some(col);
        exact.unwrap_or(num/den)+self.across(self.us[i],u,v)
    }
}

/// **A polynomial net read along one parameter, the other held** (`along` 0: `u` runs, `v` held at
/// `fixed`): at the held value each row of poles across it makes one pole of the iso curve and of
/// the sheet's rate across it, so each point read along it is a curve's, `du + 1` poles a span,
/// where the sheet's is `(du + 1)(dv + 1)` and both bases. `G` along a face's parameter integrates
/// its spans from the face's middle at every node of every use: on brep-bench's bull-nose carried
/// along a spline (a 91 × 143 quintic) the area read some twenty million points of the sheet. The
/// rows are read as the spans asked reach them, into a table the caller hands on from one held value
/// to the next (cleared, not allocated again).
struct Iso<'a> {
    net: &'a Net,
    along: usize,
    /// The held parameter's span and its basis there (values and rates).
    span: usize,
    basis: [Vec<f64>;2],
    /// Each row across: the iso curve's pole and the rate's across it, once read.
    rows: Vec<Option<Row>>,
}

impl<'a> Iso<'a> {
    fn new(net: &'a Net,along: usize,fixed: f64,mut rows: Vec<Option<Row>>) -> Iso<'a> {
        let [du,dv] = net.domain();
        let (nu,nv) = (net.poles.len(),net.poles[0].len());
        let (d,knots,count,[a,b]) = if along == 0 { (net.dv,&net.vknots,nv,dv) } else { (net.du,&net.uknots,nu,du) };
        let (span,basis) = super::nurbs::with_basis(d,knots,count,fixed.clamp(a,b),1,|s,bs| (s,[bs[0][..=d].to_vec(),bs[1][..=d].to_vec()]));
        rows.clear();
        rows.resize(if along == 0 { nu } else { nv },None);
        Iso {net,along,span,basis,rows}
    }
    fn row(&mut self,i: usize) -> Row {
        if let Some(r) = self.rows[i] { return r }
        let n = self.net;
        let (d,s) = (if self.along == 0 { n.dv } else { n.du },self.span);
        let (mut x,mut r) = ([0.;3],[0.;3]);
        for j in 0..=d {
            let q = if self.along == 0 { n.poles[i][s-d+j] } else { n.poles[s-d+j][i] };
            for c in 0..3 { x[c] += self.basis[0][j]*q[c]; r[c] += self.basis[1][j]*q[c]; }
        }
        self.rows[i] = Some((x,r));
        (x,r)
    }
    /// The sheet's point and `S_u`, `S_v` at `w` along it.
    fn d1(&mut self,w: f64) -> (V,V,V) {
        let n = self.net;
        let [du,dv] = n.domain();
        let (d,knots,[a,b]) = if self.along == 0 { (n.du,&n.uknots,du) } else { (n.dv,&n.vknots,dv) };
        let count = self.rows.len();
        let (s,b0,b1) = super::nurbs::with_basis(d,knots,count,w.clamp(a,b),1,|s,bs| {
            let mut v0 = [0.;super::nurbs::MAX_DEGREE+1];
            let mut v1 = [0.;super::nurbs::MAX_DEGREE+1];
            v0[..=d].copy_from_slice(&bs[0][..=d]);
            v1[..=d].copy_from_slice(&bs[1][..=d]);
            (s,v0,v1)
        });
        let (mut x,mut dw,mut across) = ([0.;3],[0.;3],[0.;3]);
        for k in 0..=d {
            let (q,r) = self.row(s-d+k);
            for c in 0..3 { x[c] += b0[k]*q[c]; dw[c] += b1[k]*q[c]; across[c] += b0[k]*r[c]; }
        }
        if self.along == 0 { (x,dw,across) } else { (x,across,dw) }
    }
}

/// How far a span of a traced curve's points may turn, chord against chord: each of its chords within
/// this angle (its cosine) of its first, so within twice it of the span's own chord.
const SPAN_COS: f64 = 0.9659258262890683;

/// Whether `integrated` reads `crossings` of use `c` on surface `s`: its use's parameters at
/// sixteenths of its span are then read, where its face's box reads eighths.
fn sixteenths(c: &super::topo::Coedge,e: &super::topo::Edge,s: &Surface) -> bool {
    matches!(s,Surface::BSpline(..) | Surface::Offset(..) | Surface::Torus(..) | Surface::Cone(..)) && !matches!(c.pcurve,Pcurve::Line {..})
        && !matches!((&e.curve,&c.pcurve),(EdgeCurve::Degenerate | EdgeCurve::Curve(Curve::Traced(_)),Pcurve::Inverse {..}))
}

/// **`∫ f(uv, uv') dt` along a traced edge inverted onto `surface`** (#798), `f` given the edge's
/// parameters on the face and their rate. Green's integral does not depend on how its curve is
/// parameterised, only on the curve, so it is read not by the edge's own parameter — which counts
/// the trace's points (its rate stepped at every one before #1034), so that each stretch between
/// two was a rule of its own, each node of it three projections onto both surfaces (a canal's
/// meeting with an end disc, a thousand stretches, measured in seconds) — but over spans of the
/// points turning a little (`SPAN_COS`), each by its distance `σ` along its chord `n`: the curve's
/// point at each node is where it crosses the plane `n·x = σ` (`Traced::across`), and its rate
/// `T / (T·n)` read there, both as exact as the trace, so each span is one smooth integrand. It is
/// read by Gauss–Legendre on cells of its stretches, doubled until two readings agree to rounding or
/// each cell is one stretch, and a stretch still misread there halved on (`PARTED`): the march sets its
/// points closer where the curve turns faster, and nodes spread evenly along the chord read a turn at a
/// span's end too coarsely to settle (the tip of the sliver a plane through its axis cuts from a
/// screwed rim's ramp, 2e-5 of the span). A span
/// the curve does not cross as a graph over its chord (its rate turned past 60° from it, or a
/// crossing found off the stretch it was sought in) is read by the edge's parameter, stretch by
/// stretch, as before. Each span is read to `floor` where that is more than a measure's own (`area_to`).
fn along_trace(tr: &super::geom::Traced,e: &super::topo::Edge,[ua,ub]: [Uv;2],s: &Surface,vertices: &[super::topo::Vertex],floor: f64,
    f: &mut dyn FnMut(Uv,Uv) -> f64) -> f64 {
    use crate::util::space::{norm,normalised,scale,sub};
    let [t0,t1] = e.t;
    // the edge's ends and the trace's points between (its breaks), each with its parameter
    let breaks = if let EdgeCurve::Curve(c) = &e.curve { c.breaks(e.t) } else { vec![] };
    let at: Vec<(f64,[f64;3])> = std::iter::once((t0,tr.at(t0))).chain(breaks.into_iter().map(|k| (k,tr.guess(k))))
        .chain(std::iter::once((t1,tr.at(t1)))).collect();
    // by the edge's parameter, stretch by stretch: `at[i..=j]`
    let pc = Pcurve::Inverse {a:ua,b:ub};
    let by_parameter = |i: usize,j: usize,f: &mut dyn FnMut(Uv,Uv) -> f64| -> f64 {
        let mut integrand = |t: f64| { let (uv,d) = pc.at_and_derivative(t,e,s,vertices); f(uv,d) };
        at[i..=j].windows(2).map(|w| gauss(w[0].0,w[1].0,1,&mut integrand)).sum::<f64>()
    };
    let chord = |i: usize| sub(at[i+1].1,at[i].1);
    let mut total = 0.;
    let mut i = 0;
    while i+1 < at.len() {
        // the span: chords within `SPAN_COS` of its first (one chord where that has no length, and
        // nothing to read)
        let mut j = i+1;
        if let Some(d) = normalised(chord(i)) {
            while j+1 < at.len() && { let c = chord(j); dot(c,d) >= SPAN_COS*norm(c) } { j += 1 }
        }
        let n = sub(at[j].1,at[i].1);
        let len = norm(n);
        if len > 0. { total += across_span(tr,&at[i..=j],scale(n,1./len),len,e,(ua,ub),s,floor,f).unwrap_or_else(|| by_parameter(i,j,f)) }
        i = j;
    }
    total
}

/// How far off, of the integrand's mean size over the span, a span may be read once its last two
/// readings part (`across_span`).
const PARTED: f64 = 1e-10;

/// How much of a span's way across its face its nodes may pass over, of the whole of it, before it is
/// read for the turn they missed (`Ruled::passed`).
const PASSED: f64 = 1e-6;

/// `∫ f` over one span of a traced edge's points, `at` (each with its parameter), by its distance
/// along its chord `n` of length `len`; `None` where a node is not crossed as a graph over the chord.
#[allow(clippy::too_many_arguments)]
fn across_span(tr: &super::geom::Traced,at: &[(f64,[f64;3])],n: [f64;3],len: f64,e: &super::topo::Edge,(ua,ub): (Uv,Uv),
    s: &Surface,floor: f64,f: &mut dyn FnMut(Uv,Uv) -> f64) -> Option<f64> {
    use crate::util::space::{distance,norm,sub};
    // each point's distance along the chord, rising from 0 to `len`
    let sig: Vec<f64> = at.iter().map(|&(_,x)| dot(n,sub(x,at[0].1))).collect();
    let h0 = dot(n,at[0].1);
    // the edge a distance `x` along the chord: its parameters on the face, and their rate. Each foot on
    // the face is sought from the last one's (`last`), carried along the edge, and from the line
    // between its ends where that stands off: from the line alone, a foot on a screwed rim's thin
    // ramp was read 1.7e-7 off it, its cut's volume 1.5e-8 of itself
    let node = |x: f64,last: &mut Option<Uv>| -> Option<Crossed> {
        // the stretch holding `x`, and the parabola's point there to start from
        let a = span(&sig,x);
        let w = sig[a+1]-sig[a];
        let fr = if w > 0. { ((x-sig[a])/w).clamp(0.,1.) } else { 0. };
        let t = at[a].0+fr*(at[a+1].0-at[a].0);
        let q = tr.guess(t);
        let (p,rate) = tr.across(q,n,h0+x).filter(|&(p,rate)| norm(rate) <= 2. && distance(p,q) <= distance(at[a].1,at[a+1].1))?;
        let uv = super::topo::inverse_carried(ua,ub,t,p,e,s,*last);
        *last = Some(uv);
        Some(Crossed {x,uv,d:super::topo::in_parameters(s,uv,rate)})
    };
    // one rule over `[a, b]`; `None` where a node is not crossed
    let mut rule = |a: f64,b: f64,last: &mut Option<Uv>| -> Option<Ruled> {
        let (mut nodes,mut size,mut way,mut turned,mut failed) = (Vec::with_capacity(GAUSS.len()),0.,0.,[0.;2],false);
        let v = gauss(a,b,1,&mut |x| {
            let Some(Crossed {uv,d,..}) = (if failed { None } else { node(x,last) }) else { failed = true; return 0. };
            let (y,w) = (f(uv,d),GAUSS[nodes.len()].1*(b-a)/2.);
            nodes.push(Crossed {x,uv,d});
            turned = [turned[0]+w*d[0],turned[1]+w*d[1]];
            way += w*(d[0].abs()+d[1].abs());
            size += y.abs();
            y
        });
        (!failed).then_some(Ruled {v,size,turned,way,nodes})
    };
    // cells, each a run of its stretches as near alike in number as they go, doubled until two readings
    // agree, or each is one stretch
    let stretches = at.len()-1;
    let mut finest = Ruled::default();
    let (v,size,parted) = settled_by(1,floor,stretches.next_power_of_two().trailing_zeros() as usize,&mut |cells| {
        let cells = cells.min(stretches);
        let mut last = None;
        let read = (0..cells).map(|k| rule(sig[k*stretches/cells],sig[(k+1)*stretches/cells],&mut last)).collect::<Option<Vec<_>>>()?;
        let v = read.iter().map(|r| r.v).sum::<f64>();
        finest = read.into_iter().fold(Ruled::default(),Ruled::and);
        // (the size of its rounding: the mean size of `f` at its nodes over the span's length)
        Some((v,finest.size*len/(GAUSS.len()*cells) as f64))
    })?;
    // The march's points follow the curve in space, and its image on the face may turn between two of
    // them: over a pinch of the sheet, a hypoid pinion's beside its flank's root, one rule a stretch
    // read the face's area 2e-3 of itself off (#1864). Two readings that part say so, and two that agree
    // may both have passed the turn over (`Ruled::passed`; a span with no rate at an end, its surfaces
    // touching there, has the readings' word alone)
    let mut last = None;
    let (Some(first),Some(end)) = (node(0.,&mut last),node(sig[stretches],&mut last)) else { return Some(v) };
    let way = finest.way.max((end.uv[0]-first.uv[0]).abs()+(end.uv[1]-first.uv[1]).abs()).max(1e-300);
    let passed = finest.passed(&first,&end)/way;
    // (read to `floor`, a turn passed over may come to that part of the integrand's size, and no more)
    let (within,pass) = ((PARTED*size).max(floor),if size > 0. { PASSED.max(floor/size) } else { PASSED });
    if parted <= within && passed <= pass { return Some(v) }
    // (each foot in a stretch sought from the foot of the nearest end read before it; a node the curve
    // does not cross there leaves the readings' word)
    let mut ends = vec![first];
    for &x in &sig[1..] {
        let Some(e) = node(x,&mut ends.last().map(|e| e.uv)) else { return Some(v) };
        ends.push(e);
    }
    let mut failed = false;
    let mut halved = |a: f64,b: f64| {
        if failed { return (0.,0.) }
        let mut foot = |x: f64| -> Option<Crossed> {
            let i = ends.partition_point(|e| e.x < x);
            if let Some(e) = ends.get(i).filter(|e| e.x == x) { return Some(*e) }
            let e = node(x,&mut ends.get(i.saturating_sub(1)).map(|e| e.uv))?;
            ends.insert(i,e);
            Some(e)
        };
        let read = (|| { let (from,to) = (foot(a)?,foot(b)?); Some((rule(a,b,&mut Some(from.uv))?,from,to)) })();
        let Some((mut r,from,to)) = read else { failed = true; return (0.,0.) };
        // (what was passed over counted so that its bar and the readings' are met as one)
        (r.v,r.passed(&from,&to)/way*(within/pass))
    };
    let cells = sig.windows(2).map(|w| { let whole = halved(w[0],w[1]).0; Reading::new(w[0],w[1],whole,0,&mut halved) }).collect();
    let read = refined(cells,within,&mut halved);
    Some(if failed { v } else { read })
}

/// A point of a traced edge read across planes (`across_span`): how far it stands along the chord, its
/// parameters on the face, and their rate there.
#[derive(Clone,Copy)]
struct Crossed { x: f64,uv: Uv,d: Uv }

/// The rule over an interval of a traced edge, or over intervals end to end (`across_span`): the
/// integral, the sum of its nodes' sizes, the edge's rate on the face integrated by the same nodes,
/// signed and in size, and the nodes.
#[derive(Default)]
struct Ruled { v: f64,size: f64,turned: [f64;2],way: f64,nodes: Vec<Crossed> }

impl Ruled {
    fn and(mut self,mut o: Ruled) -> Ruled {
        self.nodes.append(&mut o.nodes);
        Ruled {v:self.v+o.v,size:self.size+o.size,turned:[self.turned[0]+o.turned[0],self.turned[1]+o.turned[1]],way:self.way+o.way,
            nodes:self.nodes}
    }
    /// **How much of the edge's way across the face, between `from` and `to`, its nodes passed over**:
    /// what they leave of it both as an integral, the way between the ends' feet less the rate the nodes
    /// read; and one node to the next, the way between two feet past what the rate comes to at either.
    /// A turn the nodes stood either side of leaves both. A rate that steps, as at a net's knot lines,
    /// leaves the first alone, the way between its nodes the two rates' between them, and the integral
    /// may be smooth across it; one that runs through its greatest between two nodes, the second.
    fn passed(&mut self,from: &Crossed,to: &Crossed) -> f64 {
        self.nodes.extend([*from,*to]);
        self.nodes.sort_by(|a,b| a.x.total_cmp(&b.x));
        (0..2).map(|k| {
            let left = (to.uv[k]-from.uv[k]-self.turned[k]).abs();
            let past = self.nodes.windows(2).map(|w| {
                let (way,h) = (w[1].uv[k]-w[0].uv[k],w[1].x-w[0].x);
                (way-h*w[0].d[k].max(w[1].d[k])).max(h*w[0].d[k].min(w[1].d[k])-way).max(0.)
            }).sum::<f64>();
            left.min(past)
        }).sum()
    }
}

/// **`G` in closed form on the analytic surfaces** (`Closed`, prepared once a face): `∫_base^x g` along the parameter `along` (0 for
/// `u`, 1 for `v`), the other held, where `g` is the area's `|S_u × S_v|` or the flux's
/// `X · (S_u × S_v)`. In the surface's frame, with `P` the world origin's place in it (`X = o + l`,
/// so `X · N = (P + l) · w` for `N` the frame's image of `w`), each `g` is a sum of powers and
/// products of the sine and cosine of the angle and of the length along it, integrated term by term:
/// on a plane `g` is constant; on a cylinder `r (P₀ cos u + P₁ sin u) + r²`; on a cone, its radius
/// there `q = r + v sin a`, `q (cos a (P₀ cos u + P₁ sin u) − P₂ sin a) + q² cos a − q v cos a sin
/// a`; on a sphere `r² cos v (cos v (P₀ cos u + P₁ sin u) + P₂ sin v) + r³ cos v`; on a torus,
/// `q = R + r cos v`, `q r (cos v (P₀ cos u + P₁ sin u) + P₂ sin v + q cos v + r sin² v)`; along an
/// extrusion's rulings, constant. `None` elsewhere, and where an area's `|·|` would change its sign
/// within the span (a sphere's past a pole, a spindle torus's, a cone's past its apex), which the
/// rule integrates instead: the same integral, read numerically.
struct Closed<'a> {
    s: &'a Surface,
    area: bool,
    along: usize,
    base: f64,
    /// The world origin's place in the surface's frame (`P`), the base's sine and cosine, and a
    /// cone's half angle's (nought elsewhere): what every reading of the face shares.
    p: V,
    sb: f64,
    cb: f64,
    cone: (f64,f64),
}

impl<'a> Closed<'a> {
    /// The face's closed form along `along` from `base`, where its surface has one.
    fn new(s: &'a Surface,area: bool,along: usize,base: f64) -> Option<Closed<'a>> {
        let cone = match *s {
            Surface::Cone(_,_,a) => a.dsin_cos(),
            Surface::Plane(_) | Surface::Cylinder(..) | Surface::Sphere(..) | Surface::Torus(..) => (0.,0.),
            Surface::Extrusion(..) if along == 1 => (0.,0.),
            _ => return None,
        };
        let f = s.frame();
        let (sb,cb) = base.dsin_cos();
        Some(Closed {s,area,along,base,p:f.dir_local(f.o),sb,cb,cone})
    }

    /// `G` at `(u, v)`; `None` where an area's `|·|` changes sign within the span.
    fn at(&self,[u,v]: Uv) -> Option<f64> {
        let (area,along,base,p,(sb,cb)) = (self.area,self.along,self.base,self.p,(self.sb,self.cb));
        let x = [u,v][along];
        let int_1 = x-base;
        // `sin x` and `cos x`, and the integrals of `cos` and `sin` from the base: `sin x − sin b`
        // and `cos b − cos x`
        let trig = || { let (sx,cx) = x.dsin_cos(); (sx,cx,sx-sb,cb-cx) };
        // the integrals of `cos²` and `cos sin` from the base: `x/2 + sin 2x / 4` and `sin² / 2`
        let squares = |sx: f64,cx: f64| (int_1/2.+(sx*cx-sb*cb)/2.,(sx*sx-sb*sb)/2.);
        // `P₀ cos u + P₁ sin u`, and its integral along `u` from the integrals of `cos` and `sin`
        let ring = || { let (su,cu) = u.dsin_cos(); p[0]*cu+p[1]*su };
        let int_ring = |int_c: f64,int_s: f64| p[0]*int_c+p[1]*int_s;
        Some(match *self.s {
            Surface::Plane(_) => if area { int_1 } else { p[2]*int_1 },
            Surface::Cylinder(_,r) => if area { r*int_1 } else if along == 0 {
                let (_,_,int_c,int_s) = trig();
                r*int_ring(int_c,int_s)+r*r*int_1
            } else { (r*ring()+r*r)*int_1 },
            Surface::Cone(_,r,_) => {
                let (sa,ca) = self.cone;
                let q = |v: f64| r+v*sa;
                if area {
                    if along == 0 { q(v).abs()*int_1 }
                    else if sa == 0. { r.abs()*int_1 }
                    else {
                        // `q |q| / (2 sin a)` rises as `|q|` does, across the apex too
                        let h = |v: f64| q(v)*q(v).abs()/(2.*sa);
                        h(x)-h(base)
                    }
                } else if along == 0 {
                    let (_,_,int_c,int_s) = trig();
                    let q = q(v);
                    q*ca*int_ring(int_c,int_s)+(-q*p[2]*sa+q*q*ca-q*v*ca*sa)*int_1
                } else {
                    // a quadratic in `v`: two Gauss points read it exactly
                    let a = ca*ring()-p[2]*sa;
                    gauss2(base,x,|v: f64| { let q = q(v); a*q+q*q*ca-q*v*ca*sa })
                }
            }
            Surface::Sphere(_,r) => {
                let (sv,cv) = v.dsin_cos();
                if area {
                    if along == 0 { r*r*cv.abs()*int_1 } else {
                        let half = std::f64::consts::FRAC_PI_2;
                        if !(-half..=half).contains(&x) || !(-half..=half).contains(&base) { return None }
                        r*r*trig().2
                    }
                } else if along == 0 {
                    let (_,_,int_c,int_s) = trig();
                    r*r*cv*cv*int_ring(int_c,int_s)+(r*r*cv*p[2]*sv+r*r*r*cv)*int_1
                } else {
                    let (sx,cx,int_c,_) = trig();
                    let (c2,cs) = squares(sx,cx);
                    r*r*(ring()*c2+p[2]*cs)+r*r*r*int_c
                }
            }
            Surface::Torus(_,big,r) => {
                let (sv,cv) = v.dsin_cos();
                let q = big+r*cv;
                if area {
                    if along == 0 { r*q.abs()*int_1 } else if big >= r { r*(big*int_1+r*trig().2) } else {
                        if !(big > -r) { return None }
                        // a spindle torus's `|R + r cos v|` changes its sign at `cos v = −R/r`: its
                        // integral the odd, piecewise `h` on a half turn and whole turns of it
                        r*(spindle(big,r,x)-spindle(big,r,base))
                    }
                } else if along == 0 {
                    let (_,_,int_c,int_s) = trig();
                    q*r*cv*int_ring(int_c,int_s)+q*r*(p[2]*sv+q*cv+r*sv*sv)*int_1
                } else {
                    let (sx,cx,int_c,int_s) = trig();
                    let (c2,cs) = squares(sx,cx);
                    let b = ring()+big;
                    r*(big*b*int_c+big*p[2]*int_s+big*r*int_1+r*b*c2+r*p[2]*cs+r*r*int_c)
                }
            }
            // along a ruling `X · (c′ × z)` and `|c′ × z|` stand still
            Surface::Extrusion(..) => {
                let (x0,su,sv) = self.s.d1([u,base]);
                let w = cross(su,sv);
                (if area { norm(w) } else { dot(x0,w) })*int_1
            }
            _ => return None,
        })
    }
}

/// **Where a use's curve in a face's parameters crosses a line its integrand kinks along**: a
/// spline sheet's knot lines (a cubic's third derivative jumps there, a fillet's net of one
/// continuity its second), and the lines where an area's `|S_u × S_v|` passes nought and turns —
/// a spindle torus's `R + r cos v = 0`, a cone's apex. A rule across a kink converges as a rule
/// across a kink does: the adaptive one refining it to its last bits (most of a commercial file's
/// measuring), a fixed one some 1e-5 off (a spindle torus's seam read across `v`). Each crossing
/// bisected between the use's points at sixteenths of its span, to a billionth of it. A pcurve
/// that is a line is settled whole, through the kinks (crossing each once, at a fraction the
/// rule's points need not meet), and cut only where it crosses a net's crease — a knot line of
/// multiplicity the degree, the net joined in value only — where `g`, and so `G`, *jump* by
/// `X · (S_u × ΔS_v)`, which no rule settles: in closed form, its parameter affine in the edge's.
/// `uvs` are the use's parameters at its sixteenths (`sixteenths`), read by the caller once for
/// this and for the face's box.
fn crossings(c: &super::topo::Coedge,e: &super::topo::Edge,s: &Surface,vertices: &[super::topo::Vertex],uvs: &[Uv],
    absolute: bool) -> Vec<f64> {
    // the values of parameter `k` in `[a, b]` the integrand kinks at
    let kinks = |k: usize,a: f64,b: f64| -> Vec<f64> {
        match *s {
            Surface::BSpline(..) | Surface::Offset(..) => s.breaks(k,[a,b]),
            Surface::Torus(_,big,r) if k == 1 && big.abs() < r => {
                let s0 = (-big/r).dacos();
                let tau = std::f64::consts::TAU;
                let first = ((a+s0)/tau).floor() as i64;
                let last = ((b+s0)/tau).ceil() as i64;
                (first..=last).flat_map(|n| [n as f64*tau-s0,n as f64*tau+s0]).filter(|&x| x > a && x < b).collect()
            }
            Surface::Cone(_,r,half) if k == 1 && half.dsin() != 0. => {
                let apex = -r/half.dsin();
                if apex > a && apex < b { vec![apex] } else { vec![] }
            }
            _ => vec![],
        }
    };
    if !matches!(s,Surface::BSpline(..) | Surface::Offset(..) | Surface::Torus(..) | Surface::Cone(..)) { return vec![] }
    if let Pcurve::Line {a,b} = c.pcurve {
        // a line where it crosses a net's crease, in closed form (its parameter affine in the
        // edge's): a knot of multiplicity its degree or more, the net joined in value only there,
        // across which `G` jumps
        let Surface::BSpline(_,n) = s else { return vec![] };
        let [t0,t1] = e.t;
        let mut out = Vec::new();
        for (k,(knots,d)) in [(&n.uknots,n.du),(&n.vknots,n.dv)].into_iter().enumerate() {
            if !(a[k] != b[k]) { continue }
            let (lo,hi) = (a[k].min(b[k]),a[k].max(b[k]));
            let mut i = 0;
            while i < knots.len() {
                let j = knots[i..].iter().take_while(|&&x| x == knots[i]).count();
                let x = knots[i];
                if j >= d && x > lo && x < hi { out.push(t0+(x-a[k])/(b[k]-a[k])*(t1-t0)) }
                i += j;
            }
        }
        return out
    }
    let n = 16;
    let at = |t: f64| c.pcurve.at(t,e,s,vertices);
    let ts: Vec<f64> = (0..=n).map(|j| e.t[0]+(e.t[1]-e.t[0])*j as f64/n as f64).collect();
    if uvs.len() != ts.len() { return vec![] }
    let mut out = Vec::new();
    // (and on a net, where its normal turns over between two points of the use — its area factor
    // `|S_u × S_v|` through nought, a kink: a spindle torus's net crossing its axis, whose rows there
    // are no knots — for an integrand that reads the area factor alone (`absolute`): a flux reads
    // `S_u × S_v`, smooth there, and cut where a swept sheet folds along a use, its normal turning
    // at noise, the cuts fell on noise — the ring along a spline cut from a block read 6e-4 over
    // the peer kernel's volume, `swept_rings::a_ring_carried_along_a_spline_touching_its_meridians_whole_is_cut_from_a_block`)
    if let (Surface::BSpline(..),true) = (s,absolute) {
        let normal = |uv: Uv| { let (_,su,sv) = s.d1(uv); cross(su,sv) };
        let ns: Vec<V> = uvs.iter().map(|&q| normal(q)).collect();
        for j in 0..n {
            if !(dot(ns[j],ns[j+1]) < 0.) { continue }
            let (mut lo,mut hi) = (ts[j],ts[j+1]);
            for _ in 0..60 {
                let m = 0.5*(lo+hi);
                if dot(normal(at(m)),ns[j]) >= 0. { lo = m } else { hi = m }
                if hi-lo <= 1e-12*(e.t[1]-e.t[0]).abs() { break }
            }
            out.push(0.5*(lo+hi));
        }
    }
    // (and where the curve's foot leaves the net's border: a curve starting a hair outside the sheet
    // has its foot held there until it comes over the sheet, still and then moving. Every node of a
    // rule fell past so short a stretch, so two rules agreed on a foot that moved from the start,
    // and the loop did not close. A foot that never comes farther off the border than its own
    // rounding does not leave it.)
    if let (Surface::BSpline(_,net),Pcurve::Inverse {..}) = (s,&c.pcurve) {
        for (k,(knots,d)) in [(&net.uknots,net.du),(&net.vknots,net.dv)].into_iter().enumerate() {
            let ends = [knots[d],knots[knots.len()-1-d]];
            let near = 1e-9*(ends[1]-ends[0]);
            for x in ends { for j in 0..n {
                let held = |q: Uv| (q[k]-x).abs() <= near;
                let first = held(uvs[j]);
                if first == held(uvs[j+1]) { continue }
                let (mut lo,mut hi) = (ts[j],ts[j+1]);
                for _ in 0..60 {
                    let m = 0.5*(lo+hi);
                    if (at(m)[k] == x) == first { lo = m } else { hi = m }
                    if hi-lo <= 1e-12*(e.t[1]-e.t[0]).abs() { break }
                }
                out.push(0.5*(lo+hi));
            } }
        }
    }
    for j in 0..n {
        for k in 0..2 {
            let (a,b) = (uvs[j][k],uvs[j+1][k]);
            // (the sixteenth's far end taken in, by an ulp past it: a kink a sixteenth lands on
            // exactly is crossed in it, not missed between two that each leave it out — a rational
            // torus whose knots fell on the sixteenths read 2.9e-8 off its area)
            if a == b { continue }
            let z = if b > a { b.next_up() } else { b.next_down() };
            for x in kinks(k,a.min(z),a.max(z)) {
                // bisected on the side of the line each end lies
                let (mut lo,mut hi) = (ts[j],ts[j+1]);
                let below = a < x;
                for _ in 0..60 {
                    let m = 0.5*(lo+hi);
                    if (at(m)[k] < x) == below { lo = m } else { hi = m }
                    if hi-lo <= 1e-9*(e.t[1]-e.t[0]).abs() { break }
                }
                out.push(0.5*(lo+hi));
            }
        }
    }
    out
}

/// `∫_0^x |a + r cos σ| dσ` (`|a| < r`): on `[0, π]` the integral of `a + r cos` up to its root
/// `s₀ = acos(−a/r)` and back down past it, odd about 0, and `P` a whole turn.
fn spindle(a: f64,r: f64,x: f64) -> f64 {
    let s0 = (-a/r).dacos();
    let up = |x: f64| a*x+r*x.dsin();
    let h = |x: f64| if x <= s0 { up(x) } else { 2.*up(s0)-up(x) };
    let turns = (x/std::f64::consts::TAU).round();
    let y = x-turns*std::f64::consts::TAU;
    turns*2.*h(std::f64::consts::PI)+if y < 0. { -h(-y) } else { h(y) }
}

/// The volume the boundary encloses (negative if it is turned inside out), its gaps closed
/// (`strips`). A boundary standing farther from the origin than ten times its size is measured moved
/// to it (by the middle of its vertices): `X · n` there is the volume's flux plus the far point's,
/// which cancels round the boundary, and its rounding is the far point's (a millimetre solid a
/// kilometre out read 5e-5 of itself off, #993).
pub fn volume(b: &Brep) -> f64 {
    let (mut lo,mut hi) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
    for v in b.vertices() { for k in 0..3 { lo[k] = lo[k].min(v.p[k]); hi[k] = hi[k].max(v.p[k]); } }
    let c: V = std::array::from_fn(|k| 0.5*(lo[k]+hi[k]));
    let size = (0..3).map(|k| (hi[k]-lo[k]).dpowi(2)).sum::<f64>().sqrt();
    volume_about(b,if b.vertices().is_empty() || !(norm(c) > 10.*size) { [0.;3] } else { c })
}

/// The volume the boundary encloses, its gaps closed, read by the flux of `X − p`.
fn volume_about(b: &Brep,p: V) -> f64 {
    let moved;
    let b = if p == [0.;3] { b } else { moved = b.moved(&crate::geom::Rigid {r:crate::geom::Rigid::identity().r,t:p.map(|x| -x)}); &moved };
    let closed: Vec<f64> = crate::util::par::indices(b.faces().len(),|fi| {
        let f = &b.faces()[fi];
        if !f.loops.iter().any(|l| loose(b,l)) { return 0. }
        // (what is misread of its normals counts by the face's own size, `middle`)
        let q = middle(b,f);
        let strip = strips(b,f,1,&|x,m,out| out[0] += dot(sub(x,q),m)).0[0];
        strip-integrated(b,f,What::Field(&|_| q)).iter().flatten().map(|t| t.0+t.1).sum::<f64>()+dot(q,rim(b,f,q))
    });
    (fluxes(b).iter().sum::<f64>()+closed.iter().sum::<f64>())/3.
}

/// **The point a face beside a gap is measured about** (#993), the middle of its vertices. A field
/// constant over a closed face flows through it as `½ ∮ X × dX` round its edges says (`rim`), so
/// only what is left of the field once its value here is taken off is read over the face itself, and
/// a face misread — a spline's, folded or collapsed at a corner — errs by its own size, not by its
/// distance from the point the solid is measured about.
fn middle(b: &Brep,f: &Face) -> V {
    let (mut sum,mut n) = ([0.;3],0.);
    for u in f.loops.iter().flatten() { for v in b.edges()[u.edge.index()].v { sum = add(sum,b.vertices()[v.index()].p); n += 1.; } }
    scale(sum,1./f64::max(n,1.))
}

/// The gap an edge stands off its faces by, or a vertex off its edges, past which it is closed
/// (`strips`): a hundred-thousandth of a millimetre, over what the kernel's own fitted sheets part
/// by and under what a file's faces do. Narrower, a gap all round a solid a hundred millimetres
/// across is some ten-millionth of its volume (structural).
const LOOSE: f64 = 1e-5;

/// Whether loop `l` has a gap to close (`LOOSE`).
fn loose(b: &Brep,l: &[super::topo::Coedge]) -> bool {
    l.iter().any(|u| { let e = &b.edges()[u.edge.index()]; e.tol() > LOOSE || e.v.iter().any(|v| b.vertices()[v.index()].tol() > LOOSE) })
}

/// **The strips that close a boundary whose faces do not quite meet** (#993): a face read off its
/// loops ends where its edges' feet are on its own surface, and its neighbour where theirs are on
/// its own, a file's tolerance apart. Between them the boundary is open, and what flows through the
/// gap is a volume's error: a benchmark's part read 4537, 4568 or 4558 mm³ as its flux was taken
/// along x, y or z, and any solid's ran with its distance from the origin. Here the ruled strip
/// from each use's image on `f` out to the edge's own curve, and at each corner the triangles out
/// to the vertex: the two faces' strips along an edge end on one curve, so the boundary they
/// complete is closed. `to` adds one flat piece's part, its place and its normal by its area, to
/// the `n` sums returned; beside them the volume of a tube along each edge as wide as its gap and
/// a ball at each vertex, which is all a gap can hide, and the strips' own area. A loop closed to
/// `LOOSE` already has none.
fn strips(b: &Brep,f: &Face,n: usize,to: &dyn Fn(V,V,&mut [f64])) -> (Vec<f64>,f64,f64) {
    let (mut out,mut tube,mut wide) = (vec![0.;n],0.,0.);
    let vs = b.vertices();
    let along = rule(4);
    // (across the strip, where every field a measure asks for is all but constant)
    let across = [0.5-0.5/3f64.sqrt(),0.5+0.5/3f64.sqrt()];
    for l in f.loops.iter().filter(|l| loose(b,l)) {
        // each use's ends in its own order: its image, its curve's, its vertex
        let mut ends: Vec<[[V;3];2]> = Vec::new();
        for u in l {
            let e = &b.edges()[u.edge.index()];
            let feet = super::topo::Feet::new(&u.pcurve,e,&f.surface,vs);
            let way = if u.reversed { -1. } else { 1. };
            // (an edge met by both its faces is left by both, so the strips either side still match)
            let mut cuts: Vec<f64> = if e.tol() > LOOSE { (0..=32).map(|k| e.t[0]+(e.t[1]-e.t[0])*k as f64/32.).collect() } else { Vec::new() };
            if let (EdgeCurve::Curve(c),false) = (&e.curve,cuts.is_empty()) { cuts.extend(c.breaks(e.t)); }
            if let (Pcurve::Curve(c),false) = (&u.pcurve,cuts.is_empty()) { cuts.extend(c.breaks(e.t)); }
            cuts.retain(|t| *t >= e.t[0] && *t <= e.t[1]);
            cuts.sort_by(f64::total_cmp);
            for w in cuts.windows(2) {
                let h = 0.5*(w[1]-w[0]);
                if !(h > 0.) { continue }
                for &(x,weight) in &along {
                    let (t,weight) = (0.5*(w[0]+w[1])+h*x,0.5*h*weight);
                    let (uv,d) = feet.at_and_derivative(t);
                    let (p,su,sv) = f.surface.d1(uv);
                    let dp = add(scale(su,d[0]),scale(sv,d[1]));
                    let (q,dq) = match &e.curve { EdgeCurve::Curve(c) => c.d1(t),EdgeCurve::Degenerate => (vs[e.v[0].index()].p,[0.;3]) };
                    let gap = sub(q,p);
                    // (half of it this face's: each edge has two uses)
                    tube += std::f64::consts::PI*dot(gap,gap)*norm(dq)*weight;
                    wide += 2.*norm(gap)*norm(dq)*weight;
                    for a in across {
                        to(add(p,scale(gap,a)),scale(cross(gap,add(scale(dp,1.-a),scale(dq,a))),way*weight),&mut out);
                    }
                }
            }
            let end = |i: usize| [f.surface.point(feet.at(e.t[i])),e.point(e.t[i],vs),vs[e.v[i].index()].p];
            ends.push(if u.reversed { [end(1),end(0)] } else { [end(0),end(1)] });
        }
        for k in 0..ends.len() {
            let ([g,p,v],[h,q,_]) = (ends[k][1],ends[(k+1)%ends.len()][0]);
            for [a,b] in [[p,g],[g,h],[h,q]] {
                let m = scale(cross(sub(b,v),sub(a,v)),0.5);
                wide += norm(m);
                to(scale(add(add(v,a),b),1./3.),m,&mut out);
            }
            let r = [g,h,p,q].into_iter().map(|x| distance(x,v)).fold(0.,f64::max);
            tube += 4./3.*std::f64::consts::PI*r.dpowi(3);
        }
    }
    (out,tube,wide)
}

/// Each face's flux `∬ X·n dA` out of the solid, side by side.
pub fn fluxes(b: &Brep) -> Vec<f64> {
    crate::util::par::indices(b.faces().len(),|fi| terms(b,fi).iter().flatten().map(|t| t.0+t.1).sum())
}

/// A face's flux term by term: for each use of each loop, its line integral and the closing
/// segment from its end to the next use's start (what a reading of the face can be compared by);
/// a swept sheet's face across its fold, read by columns (`by_columns`), one term.
pub fn terms(b: &Brep,fi: usize) -> Vec<Vec<(f64,f64)>> { integrated(b,&b.faces()[fi],What::Flux) }

/// A face's area, `∬ |S_u × S_v| du dv` over its domain, read off its loops as its flux is — so a
/// face on another surface over the same boundary can be held to it (`family::lower`). The face
/// need not be one of `b`'s, only its edges.
pub fn area(b: &Brep,f: &Face) -> f64 {
    integrated(b,f,What::Area).iter().flatten().map(|t| t.0+t.1).sum::<f64>().abs()
}

/// How many of an edge's curve's own spans are read as one where its face's area is read only so near
/// (`area_to`): the rules' 21 nodes put one or more in each.
const RUN: usize = 16;

/// The most of a face's own size a cell's reading may be off by, however much is allowed (`area_to`).
const COARSEST: f64 = 1e-6;

/// **A face's area read only as near as it is asked** (`area`): a net's cells (`by_cells`) each to
/// `within` over the face's own size, for a check that allows far more than a measure's last digits.
/// The errors of the cells a face is read by come to a few times `within` at most, and a surface
/// that is no net is read as `area` reads it. A loft of 515 spans, its area read
/// to compare two sums that may differ by 6e-3 of 269 mm², took two thirds of a second a reading.
pub fn area_to(b: &Brep,f: &Face,within: f64) -> f64 {
    integrated_to(b,f,What::Area,within).iter().flatten().map(|t| t.0+t.1).sum::<f64>().abs()
}

/// The ten monomials' powers of `t₀`, `t₁` and `t₂`, in `moments`' order.
const POWERS: [[i32;3];10] = [[0,0,0],[1,0,0],[0,1,0],[0,0,1],[2,0,0],[0,2,0],[0,0,2],[1,1,0],[1,0,1],[0,1,1]];

/// **The ten moments of the solid `b` bounds** (#953): `∫ 1`, `∫ t₀`, `∫ t₁`, `∫ t₂`, then
/// `∫ t₀²`, `t₁²`, `t₂²`, `t₀ t₁`, `t₀ t₂`, `t₁ t₂` by volume, `t = (X − c) / h` — each by the
/// divergence theorem the flux of a field whose divergence it is, `F = (h t₀^(a+1)/(a+1) t₁^b t₂^c,
/// 0, 0)` for `t₀^a t₁^b t₂^c`, each face's read off its loops as the volume's is, so nothing is
/// meshed.  Its parameters' polynomial the rule reads exactly on a polynomial sheet, its knots
/// cut.  Only those `want` asks for are read; the rest are nought.
pub fn moments(b: &Brep,c: V,h: f64,want: [bool;10]) -> [f64;10] { moments_within(b,c,h,want).0 }

/// **`moments`, and how far off each may be for the gaps in the boundary** (#993). Where the faces
/// meet to `LOOSE` that is nought. Where they do not, the gaps are closed (`strips`), and beside
/// each moment stands what the gaps' tubes hold, which bounds its part in them where `|t|` is
/// within 1 of the solid, and what the faces beside them are misread by: a face's area by its
/// normal, closed out to its edges, is `½ ∮ X × dX` round them alone, and how far the reading over
/// the face stands from that, by the face's reach from its own `middle`, is in the volume.
pub fn moments_within(b: &Brep,c: V,h: f64,want: [bool;10]) -> ([f64;10],[f64;10]) {
    let t = move |x: V| -> V { std::array::from_fn(|k| (x[k]-c[k])/h) };
    let along = |k: usize,x: V| -> f64 {
        let (t,n) = (t(x),POWERS[k]);
        h*t[0].dpowi(n[0]+1)*t[1].dpowi(n[1])*t[2].dpowi(n[2])/(n[0]+1) as f64
    };
    let over = |f: &Face,field: &(dyn Fn(V) -> V + Sync)| integrated(b,f,What::Field(field)).iter().flatten().map(|t| t.0+t.1).sum::<f64>();
    let read = |k: usize| -> f64 {
        crate::util::par::indices(b.faces().len(),|fi| over(&b.faces()[fi],&|x| [along(k,x),0.,0.])).iter().sum()
    };
    if !b.faces().iter().any(|f| f.loops.iter().any(|l| loose(b,l))) {
        return (std::array::from_fn(|k| if want[k] { read(k) } else { 0. }),[0.;10])
    }
    let closing = crate::util::par::indices(b.faces().len(),|fi| {
        let f = &b.faces()[fi];
        if !f.loops.iter().any(|l| loose(b,l)) { return (vec![0.;13],0.) }
        let (mut sums,tube,_) = strips(b,f,13,&|x,m,out| {
            for k in (1..10).filter(|&k| want[k]) { out[k] += along(k,x)*m[0]; }
            for d in 0..3 { out[10+d] += m[d]; }
        });
        let normal: V = std::array::from_fn(|d| { let mut e = [0.;3]; e[d] = 1.; over(f,&|_| e)+sums[10+d] });
        let (misread,q) = (sub(normal,rim(b,f,c)),middle(b,f));
        for k in (1..10).filter(|&k| want[k]) { sums[k] -= along(k,q)*misread[0]; }
        let reach = f.loops.iter().flatten().flat_map(|u| b.edges()[u.edge.index()].v).map(|v| distance(b.vertices()[v.index()].p,q)).fold(0.,f64::max);
        (sums,tube+norm(misread)*reach)
    });
    let off: f64 = closing.iter().map(|s| s.1).sum();
    (std::array::from_fn(|k| match (want[k],k) {
        (false,_) => 0.,
        (_,0) => volume_about(b,c),
        _ => read(k)+closing.iter().map(|s| s.0[k]).sum::<f64>(),
    }),want.map(|w| if w { off } else { 0. }))
}

/// `½ ∮ (X − c) × dX` round face `f`'s edges' own curves, through their vertices: the area by its
/// normal of any surface they bound. (A loop closed to `LOOSE` is read as the others are.)
fn rim(b: &Brep,f: &Face,c: V) -> V {
    let (vs,nodes,mut out) = (b.vertices(),rule(6),[0.;3]);
    for l in &f.loops {
        for u in l {
            let e = &b.edges()[u.edge.index()];
            let (mut part,at) = ([0.;3],|i: usize| (sub(vs[e.v[i].index()].p,c),sub(e.point(e.t[i],vs),c)));
            if let EdgeCurve::Curve(k) = &e.curve {
                let mut cuts: Vec<f64> = (0..=32).map(|k| e.t[0]+(e.t[1]-e.t[0])*k as f64/32.).collect();
                cuts.extend(k.breaks(e.t).into_iter().filter(|t| *t > e.t[0] && *t < e.t[1]));
                cuts.sort_by(f64::total_cmp);
                for w in cuts.windows(2) {
                    let h = 0.5*(w[1]-w[0]);
                    for &(x,weight) in &nodes {
                        let (p,d) = k.d1(0.5*(w[0]+w[1])+h*x);
                        part = add(part,scale(cross(sub(p,c),d),0.5*h*weight));
                    }
                }
            }
            // (out from its first vertex to the curve, and back to its last)
            let ((v,p),(w,q)) = (at(0),at(1));
            part = add(part,scale(add(cross(v,p),cross(q,w)),0.5));
            out = if u.reversed { sub(out,part) } else { add(out,part) };
        }
    }
    out
}

/// **The ten moments of face `f` of `b`** by area, in `moments`' order and numbers: the area
/// weighed by each monomial of `t = (X − c) / h`, read off its loops as its area is, its sign its
/// area's.  Only those `want` asks for are read; the rest are nought.
pub fn face_moments(b: &Brep,f: &Face,c: V,h: f64,want: [bool;10]) -> [f64;10] {
    let t = move |x: V| -> V { std::array::from_fn(|k| (x[k]-c[k])/h) };
    let read = |k: usize| {
        let n = POWERS[k];
        let weight = |x: V| { let t = t(x); t[0].dpowi(n[0])*t[1].dpowi(n[1])*t[2].dpowi(n[2]) };
        integrated(b,f,What::Weighed(&weight)).iter().flatten().map(|t| t.0+t.1).sum::<f64>()
    };
    let area = read(0);
    let sense = area.signum();
    std::array::from_fn(|k| if !want[k] { 0. } else if k == 0 { sense*area } else { sense*read(k) })
}

/// **How far a face's area may be off for the gaps round it** (#993): the area of the strips between
/// it and its edges' own curves (`strips`), nought where they stand on it to `LOOSE`.
pub fn face_hidden(b: &Brep,f: &Face) -> f64 { strips(b,f,0,&|_,_,_| {}).2 }

/// The whole cells of one strip read at once on every core (`Cells::columns`) from so many on: a
/// cell is hundreds of the integrand's reads (structural).
const MANY_CELLS: usize = 8;

/// **Green's theorem read cell by cell on a net** (#880): `G` taken not from one `u` for the whole
/// face but, along each stretch of a use, from the knot line `u = k_i` that bounds the stretch's
/// strip on the side of the face's middle (`base`, the knot nearest it) — `G_i(u, v) = ∫_{k_i}^u g`,
/// one span's rule — and the strips' columns `I_j(v) = ∫_{k_j}^{k_{j+1}} g` gathered once into a
/// table along `v` (`H_j(v) = ∫ I_j dv`, a whole cell at a time between the net's `v` knots).  The
/// face's `G` from any one knot is `G_i` plus the columns between, a function of `v` alone, so `∮ G dv`
/// round a loop is `Σ ∫ G_i dv` over its stretches plus, where one stretch hands over to the next
/// from another knot at `v_c`, the columns between read there: `± Σ_j H_j(v_c)`, each `H_j` known
/// to within a constant, which cancels because a closed loop crosses each knot line as often one
/// way as the other.  A use is cut where it crosses a knot line (`crossings`), so a stretch lies in
/// one cell; a stretch in no one strip (a traced use, read whole by `along_trace`; a gap closing
/// the loop, cut at the knots it crosses) is read from the knot it starts by, its `G_i` across the
/// spans between, as exact and only dearer.
///
/// What is read is what Green's theorem from the middle read, the face's own interior as far as
/// the face allows, never the sheet beyond its trim: `G` along a stretch runs from its point toward
/// the middle, and a column at a crossing is read by the cell's part on the face's side of it along
/// the knot line (above the crossing where the loop crosses the line rightward on a loop running
/// counter-clockwise, `sense`), the table's whole cells between two crossings cancelling where
/// they lie outside.  A sheet trimmed at its fold (the tube road's, at its cuspidal edge) folds
/// back beyond the trim, `|S_u × S_v|` kinked there, and a cell read whole across it was 1.3e-7 off
/// a face of the crossed forward member.  The reads come to the cells the face's uses span in each
/// strip (a hole's too) by a tensor rule, plus each stretch's nodes by one span's rule: linear in
/// the net, where `G` gathered from the face's middle across every span between read the spans
/// crossed once for every node of every stretch.  Each span across and each cell along is read by
/// ten nodes where their Kronrod extension agrees, else by the extension on its halves
/// (`checked_halves`): a rational net's arc of 170° (its weight 0.09) is no polynomial ten nodes
/// read; each stretch as a use's is (`checked`).
struct Cells<'a> {
    s: &'a Surface,
    /// The face's net where its surface is the net itself (`Surface::BSpline`, of a degree
    /// `Net::basis` keeps): `S` and its rates read off each way's basis, kept where a column reads
    /// it again — `Surface::d1`'s very bits (an offset's are its own).
    net: Option<&'a Net>,
    what: What<'a>,
    /// The distinct `u` knots across the net's domain, and the `v` ones.
    us: Vec<f64>,
    vs: Vec<f64>,
    /// The `u` knot nearest the face's middle.
    base: usize,
    /// How near each cell's reading is held (`checked_halves`).
    bar: f64,
    /// Per strip, once asked for, `H_j` at the `v` knots `lo..` (its first, `lo`'s, nought).
    h: Vec<Option<(usize,Vec<f64>)>>,
}

impl<'a> Cells<'a> {
    /// The net's cells, the face's middle at `u = mid`.
    fn new(s: &'a Surface,net: &'a Net,what: What<'a>,mid: f64) -> Cells<'a> {
        let [du,dv] = net.domain();
        let knots = |k: usize,[a,b]: [f64;2]| { let mut x = vec![a]; x.extend(net.breaks(k,[a,b])); x.push(b); x };
        let (us,vs) = (knots(0,du),knots(1,dv));
        let h = (1..us.len()).map(|_| None).collect();
        let base = (0..us.len()).min_by(|&a,&b| (us[a]-mid).abs().total_cmp(&(us[b]-mid).abs())).unwrap_or(0);
        let kept = |n: &&Net| n.basis(0,n.uknots[0]).is_some() && n.basis(1,n.vknots[0]).is_some();
        let net = matches!(s,Surface::BSpline(..)).then_some(net).filter(kept);
        Cells {s,net,what,us,vs,base,bar:EXACT,h}
    }
    /// The knot `G` is read from at `u`: the side of its strip toward the middle.
    fn knot(&self,u: f64) -> usize { let i = span(&self.us,u); if i >= self.base { i } else { i+1 } }
    /// `G_i(u, v)`: `∫ g` from the knot line `u = k_i`, a span at a time between the knots.
    fn g(&self,i: usize,u: f64,v: f64) -> f64 { self.g_kept(i,u,v,None) }
    /// `g`, on a net (`net`) its basis along read once at `v` and each node's across kept in
    /// `across` where given, to be read again at the column's next `v`: a column reads the same
    /// nodes across at every node along.  A polynomial net's area reads its rates alone
    /// (`Net::rates_by`), the point the area does not weigh left unread.
    fn g_kept(&self,i: usize,u: f64,v: f64,mut across: Option<&mut Across>) -> f64 {
        let (s,what,a) = (self.s,self.what,self.us[i]);
        let along = self.net.and_then(|n| Some((n,n.basis(1,v)?)));
        let rates = what.area() && self.net.is_some_and(|n| !n.is_rational());
        if let Some(kept) = across.as_deref_mut() { kept.next = 0 }
        let mut at_u = |w: f64| {
            let Some((n,bv)) = &along else { return integrand(s,[w,v],what) };
            let bu = match across.as_deref_mut() {
                Some(kept) => kept.basis(n,w),
                None => n.basis(0,w).expect("a degree `basis` keeps"),
            };
            read();
            if rates { let (su,sv) = n.rates_by(&bu,bv); return norm(cross(su,sv)) }
            let (x,su,sv) = n.d1_by(&bu,bv);
            integrand_of(x,su,sv,what)
        };
        let cuts = s.breaks(0,[a,u]);
        if cuts.is_empty() { return checked_halves(a,u,self.bar,&mut at_u) }
        let mut at = vec![a];
        if u >= a { at.extend(cuts) } else { at.extend(cuts.into_iter().rev()) }
        at.push(u);
        at.windows(2).map(|w| checked_halves(w[0],w[1],self.bar,&mut at_u)).sum()
    }
    /// `∫ I_j dv` from `a` to `b` (within a cell).
    fn column(&self,j: usize,a: f64,b: f64) -> f64 {
        if a == b { return 0. }
        let k = self.us[j+1];
        let mut across = Across::default();
        checked_halves(a,b,self.bar,&mut |v| self.g_kept(j,k,v,Some(&mut across)))
    }
    /// The columns of strip `j` over the whole cells `ks` along `v`, in their order: on every core
    /// where they are many (`MANY_CELLS`), each read as one thread reads it, and the integrand's
    /// reads the workers made counted under the caller's context, which they run under (`read`).
    fn columns(&self,j: usize,ks: std::ops::Range<usize>) -> Vec<f64> {
        let cell = |k: usize| self.column(j,self.vs[k],self.vs[k+1]);
        if ks.len() < MANY_CELLS { return ks.map(cell).collect() }
        crate::util::par::indices(ks.len(),|i| cell(ks.start+i))
    }
    /// `H_j(v)`, from the `v` knot its table was started at: the whole cells between, each read once,
    /// and the cell holding `v` by its part `above` `v` or below it, the face's side.
    fn h(&mut self,j: usize,v: f64,above: bool) -> f64 {
        let m = span(&self.vs,v);
        let n = m+usize::from(above);
        let (mut lo,mut vals) = self.h[j].take().unwrap_or((n,vec![0.]));
        if lo+vals.len() <= n {
            for c in self.columns(j,lo+vals.len()-1..n) { vals.push(vals[vals.len()-1]+c) }
        }
        if n < lo {
            let mut below: Vec<f64> = Vec::with_capacity(lo-n);
            let mut at = vals[0];
            let cells = self.columns(j,n..lo);
            for k in (n..lo).rev() { at -= cells[k-n]; below.push(at) }
            below.reverse();
            below.extend(vals);
            (lo,vals) = (n,below);
        }
        let out = vals[n-lo]-self.column(j,v,self.vs[n]);
        self.h[j] = Some((lo,vals));
        out
    }
    /// What `∮ G dv` gains where a stretch read from knot `a` hands over at `v` to one read from
    /// knot `b`: the columns between, `Σ_{b ≤ j < a} H_j(v)`, or their negative where `b` lies past
    /// `a`, each read on the face's side of `v` (`above` it, or below).
    fn jump(&mut self,a: usize,b: usize,v: f64,above: bool) -> f64 {
        if a > b { (b..a).map(|j| self.h(j,v,above)).sum() } else { -(a..b).map(|j| self.h(j,v,above)).sum::<f64>() }
    }
}

/// **The bases across a column's nodes, kept** (`Cells::column`): each node's `u` (its bits) and its
/// basis, and where the next is looked for first — a column reads its nodes across in the same order
/// at every node along, so each is found at once.
#[derive(Default)]
struct Across { keys: Vec<u64>,bases: Vec<Basis>,next: usize }

impl Across {
    /// The basis at `u` of the net's first way, kept.
    fn basis(&mut self,net: &Net,u: f64) -> Basis {
        let key = u.to_bits();
        let at = if self.keys.get(self.next) == Some(&key) { Some(self.next) } else { self.keys.iter().position(|&k| k == key) };
        let at = at.unwrap_or_else(|| {
            self.keys.push(key);
            self.bases.push(net.basis(0,u).expect("a degree `basis` keeps"));
            self.keys.len()-1
        });
        self.next = at+1;
        self.bases[at]
    }
}

/// `terms` of a face on a net (`Surface::BSpline` or `Offset`) read cell by cell (`Cells`): each use's
/// stretches and the closings between uses, each read from its knot, and the columns where the knot
/// changes, each added to the term of the stretch it leaves. Each reading is held to `within` over the
/// face's own size where that is more than a measure's (`area_to`).
fn by_cells(b: &Brep,f: &Face,what: What,net: &Net,mid: f64,uvs: &[Vec<Vec<Uv>>],within: f64) -> Vec<Vec<(f64,f64)>> {
    let s = &f.surface;
    let mut cells = Cells::new(s,net,what,mid);
    // the way the loops run round the parameters: counter-clockwise, the face on their left
    let sense = f.loops.iter().map(|l| b.loop_area(f,l)).sum::<f64>() >= 0.;
    // where a segment of the parameters from `p` to `q` crosses a knot line, as fractions of it
    let knotted = |p: Uv,q: Uv| -> Vec<f64> {
        let mut xs = vec![0.];
        for j in 0..2 { if p[j] != q[j] { xs.extend(s.breaks(j,[p[j],q[j]]).into_iter().map(|x| (x-p[j])/(q[j]-p[j]))) } }
        xs.push(1.);
        xs.sort_by(f64::total_cmp);
        xs.dedup();
        xs
    };
    // the face's own scale and the floor an edge's tolerance sets its stretches, as `integrated`
    // reads them: `G` from the middle at the box's corners across its span in `v`
    let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
    for &q in uvs.iter().flatten().flatten() { for k in 0..2 { lo[k] = lo[k].min(q[k]); hi[k] = hi[k].max(q[k]); } }
    let (scale,size) = if lo.iter().chain(&hi).all(|x| x.is_finite()) {
        let corners = [[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]];
        let at: Vec<V> = corners.iter().map(|&q| s.point(q)).collect();
        let size = (0..4).flat_map(|i| (0..4).map(move |j| (i,j))).map(|(i,j)| crate::util::space::distance(at[i],at[j])).fold(0.,f64::max);
        (corners.iter().map(|&[u,v]| cells.g(cells.base,u,v).abs()).fold(0.,f64::max)*(hi[1]-lo[1]),size)
    } else { (0.,0.) };
    cells.bar = if scale > 0. { (within/scale).clamp(EXACT,COARSEST) } else { EXACT };
    let bar = cells.bar;
    let floor = move |tol: f64| scale*if size > 0. { (1e-4*tol/size).max(bar) } else { bar };
    // (a traced edge's own, a measure's by its two readings alone)
    let traced = if bar > EXACT { scale*bar } else { 0. };
    let mut out: Vec<Vec<(f64,f64)>> = Vec::new();
    for (l,uvs) in f.loops.iter().zip(uvs) {
        let mut row: Vec<(f64,f64)> = Vec::new();
        // the loop's stretches in its order: each one's knot, its last `v`, and its term (use `k`'s
        // own, or the closing after it)
        let mut stretches: Vec<(usize,f64,usize,bool)> = Vec::new();
        // each use's ends, and where its curve arrives a hair in from them (`integrated`'s)
        let ends: Vec<[Uv;4]> = l.iter().map(|c| {
            let e = &b.edges()[c.edge.index()];
            let (a,z) = (c.pcurve.at(e.t[0],e,s,b.vertices()),c.pcurve.at(e.t[1],e,s,b.vertices()));
            let inside = |t: f64,end: Uv,h: f64| {
                if !matches!(c.pcurve,Pcurve::Inverse {..}) { return end }
                let (q,d) = c.pcurve.at_and_derivative(t+h,e,s,b.vertices());
                let step = (d[0]*h).dhypot(d[1]*h);
                let gap = (q[0]-end[0]).dhypot(q[1]-end[1]);
                if q.iter().all(|x| x.is_finite()) && gap.is_finite() && gap > 10.*step.max(1e-12*(1.+end[0].abs()+end[1].abs())) { q } else { end }
            };
            let h = 1e-9*(e.t[1]-e.t[0]);
            let (ai,zi) = (inside(e.t[0],a,h),inside(e.t[1],z,-h));
            if c.reversed { [z,zi,ai,a] } else { [a,ai,zi,z] }
        }).collect();
        for (k,(c,uvs)) in l.iter().zip(uvs).enumerate() {
            let e = &b.edges()[c.edge.index()];
            // a pole's degenerate edge counts by its curve in the face's parameters (`integrated`'s)
            if matches!((&e.curve,&c.pcurve),(EdgeCurve::Degenerate,Pcurve::Inverse {..})) { row.push((0.,0.)); continue }
            let at = |t: f64| c.pcurve.at(t,e,s,b.vertices());
            // a traced curve inverted onto the face: read across planes (#798), whole, from the
            // knot it starts by
            if let (EdgeCurve::Curve(Curve::Traced(tr)),&Pcurve::Inverse {a,b:z}) = (&e.curve,&c.pcurve) {
                let i = cells.knot(ends[k][1][0]);
                let line = along_trace(tr,e,[a,z],s,b.vertices(),traced,&mut |[u,v],d| if d[1] == 0. { 0. } else { cells.g(i,u,v)*d[1] });
                row.push((if c.reversed { -line } else { line },0.));
                stretches.push((i,ends[k][2][1],k,false));
                continue
            }
            let span = e.t[1]-e.t[0];
            let mut last: Option<(f64,Uv,Uv)> = None;
            // where the edge's curve or its curve in the face's parameters may jump in a derivative,
            // and where the latter crosses one of the net's knot lines (`crossings`; a line's at
            // every knot line, in closed form, so each stretch lies in one cell)
            let mut breaks = if let EdgeCurve::Curve(c) = &e.curve { c.breaks(e.t) } else { vec![] };
            // (read less near than a measure, the curve's own knots a run at a time: `checked` settles
            // a run its rules part over)
            if cells.bar > EXACT && breaks.len() > RUN { breaks = breaks.into_iter().step_by(RUN).collect(); }
            if let Pcurve::Curve(p) = &c.pcurve { breaks.extend(p.breaks(e.t)); }
            if let Pcurve::Line {a,b:z} = c.pcurve {
                let xs = knotted(a,z);
                breaks.extend(xs[1..xs.len()-1].iter().map(|x| e.t[0]+x*span));
            } else { breaks.extend(crossings(c,e,s,b.vertices(),uvs,what.absolute())) }
            breaks.extend(edge_unseen(e,&breaks));
            breaks.sort_by(f64::total_cmp);
            breaks.dedup();
            let mut cuts = vec![e.t[0]];
            cuts.extend(breaks.into_iter().filter(|&t| t > e.t[0].min(e.t[1]) && t < e.t[0].max(e.t[1])));
            cuts.push(e.t[1]);
            // (a use with no break, smooth in one cell, settled as `integrated` settles one; else
            // ten nodes a stretch, checked, as there)
            let whole = cuts.len() == 2;
            let periodic = matches!(&e.curve,EdgeCurve::Curve(c) if c.period().is_some());
            let mut own: Vec<(usize,f64,f64)> = Vec::new();
            let mut line = 0.;
            for w in cuts.windows(2) {
                let i = cells.knot(at(0.5*(w[0]+w[1]))[0]);
                // each node's point sought from the last node's, carried along by its rate
                let mut integrand = |t: f64| {
                    let seed = last.filter(|&(t0,_,_)| t >= t0 && t-t0 <= span.abs()/8.)
                        .map(|(t0,uv,d)| [uv[0]+d[0]*(t-t0),uv[1]+d[1]*(t-t0)]);
                    let (uv,d) = c.pcurve.at_and_derivative_from(t,e,s,b.vertices(),seed);
                    last = Some((t,uv,d));
                    if d[1] == 0. { 0. } else { cells.g(i,uv[0],uv[1])*d[1] }
                };
                line += if whole { settled(w[0],w[1],pieces(span,periodic),floor(e.tol()),&mut integrand) } else { checked(w[0],w[1],floor(e.tol()),&mut integrand) };
                own.push((i,at(w[0])[1],at(w[1])[1]));
            }
            if c.reversed { own.reverse() }
            let first = stretches.len();
            stretches.extend(own.into_iter().map(|(i,v0,v1)| (i,if c.reversed { v0 } else { v1 },k,false)));
            // (the use handing over where its curve arrives, a hair in from a leap's end, where the
            // closing after it starts)
            if let Some(end) = stretches[first..].last_mut() { end.1 = ends[k][2][1] }
            row.push((if c.reversed { -line } else { line },0.));
        }
        // the loop closed in the face's parameters, each use's end joined straight to the next's
        // start (Green's theorem needs a closed curve) through where their curves arrive, cut where
        // the joins cross a knot line
        let mut order: Vec<(usize,f64,usize,bool)> = Vec::new();
        let mut taken = 0;
        for k in 0..ends.len() {
            // (the use's own stretches first)
            while taken < stretches.len() && stretches[taken].2 == k { order.push(stretches[taken]); taken += 1 }
            let next = &ends[(k+1)%ends.len()];
            for [p,q] in [[ends[k][2],ends[k][3]],[ends[k][3],next[0]],[next[0],next[1]]] {
                if p == q { continue }
                let dv = q[1]-p[1];
                let point = |x: f64| [p[0]+x*(q[0]-p[0]),p[1]+x*(q[1]-p[1])];
                for w in knotted(p,q).windows(2) {
                    let i = cells.knot(point(0.5*(w[0]+w[1]))[0]);
                    if dv != 0. { row[k].1 += gauss(w[0],w[1],1,&mut |x| { let [u,v] = point(x); cells.g(i,u,v)*dv }) }
                    order.push((i,point(w[1])[1],k,true));
                }
            }
        }
        // the columns where one stretch hands over to the next read from another knot
        for n in 0..order.len() {
            let ((a,v,k,closing),bnext) = (order[n],order[(n+1)%order.len()].0);
            if a == bnext { continue }
            // (crossing rightward, the face on the loop's left lies above)
            let j = cells.jump(a,bnext,v,(bnext > a) == sense);
            if closing { row[k].1 += j } else { row[k].0 += j }
        }
        out.push(row);
    }
    out
}

/// How near a pole a boundary passes, by what it reaches from it, for its face to be integrated along the
/// parameter collapsed there: nearer than this a use sweeps half a turn of that parameter in a part of
/// its span too short for a rule to be sure of finding.
const BESIDE_POLE: f64 = 1e-3;

/// The axis a surface with a pole is turned about, its `u` the turn and so what every pole of it
/// collapses: a point of it and its way, and the map back to them from a surface that is an affine
/// image. None where it has no pole, or is turned about nothing.
fn about_axis(s: &Surface) -> Option<(V,V,Option<&super::affine::Affine>)> {
    let (of,back) = match s { Surface::Affine(m) => (&m.of,Some(&m.back)),s => (s,None) };
    if super::topo::poleless(of) { return None }
    of.axis().map(|(o,z)| (o,z,back))
}

/// **Whether a face's boundary passes beside a pole of a surface turned about an axis** (#1977), a
/// sphere's, a cone's apex, a horn or a spindle torus's, a turned curve's, or the image of one under an
/// affine map: nearer the axis somewhere than `BESIDE_POLE` of the farthest from it that it reaches. Its
/// `u` swings about the pole there as fast as it passes near: a ball's cut 1e-8 mm off its axis turned a
/// quarter turn in a billionth of its span, which no node of a rule along `v` fell in, and two readings
/// that had both missed it agreed. Along `u`, `G` is nought at the pole and the swing weighs nothing.
/// Given with it, where in an edge's span it passes nearest (the edge's index, its parameter), since
/// `v` turns back there in as short a way. Read off the edges themselves, in space: their feet are as
/// ill there as the swing is fast.
fn beside_pole(b: &Brep,f: &Face) -> Option<Vec<(usize,f64)>> {
    let (o,z,back) = about_axis(&f.surface)?;
    let (mut near,mut far) = (f64::INFINITY,0f64);
    let mut inside: Vec<(f64,usize,f64)> = Vec::new();
    for c in f.loops.iter().flatten() {
        let (i,e) = (c.edge.index(),&b.edges()[c.edge.index()]);
        let EdgeCurve::Curve(curve) = &e.curve else { continue };
        let at = |t: f64| { let x = curve.point(t); let q = sub(back.map_or(x,|m| m.point(x)),o); (q,norm(cross(q,z))) };
        let mut ts: Vec<f64> = (0..=16).map(|j| e.t[0]+(e.t[1]-e.t[0])*j as f64/16.).collect();
        ts.extend(curve.breaks(e.t));
        ts.sort_by(f64::total_cmp);
        let read: Vec<(f64,(V,f64))> = ts.iter().map(|&t| (t,at(t))).collect();
        for (_,(_,r)) in &read { near = near.min(*r); far = far.max(*r); }
        for w in read.windows(2) {
            let ((mut lo,(p,ra)),(mut hi,(q,rb))) = (w[0],w[1]);
            // (from one end to the axis and on to the other is farther than the edge goes between them)
            if ra+rb > 2.*distance(p,q) { continue }
            // its least by golden section, to a part in 10¹² of the edge
            let part = 0.5*(5f64.sqrt()-1.);
            let (mut x,mut y) = (hi-part*(hi-lo),lo+part*(hi-lo));
            let (mut rx,mut ry) = (at(x).1,at(y).1);
            while hi-lo > 1e-12*(e.t[1]-e.t[0]) && lo < x && x < y && y < hi {
                if rx <= ry { hi = y; (y,ry) = (x,rx); x = hi-part*(hi-lo); rx = at(x).1 }
                else { lo = x; (x,rx) = (y,ry); y = lo+part*(hi-lo); ry = at(y).1 }
            }
            let (t,r) = if rx <= ry { (x,rx) } else { (y,ry) };
            near = near.min(r);
            // (no cut at an end of the stretch: a break of the edge's, or a sample its neighbour reads)
            if r < ra.min(rb) { inside.push((r,i,t)) }
        }
    }
    (near < BESIDE_POLE*far).then(|| inside.into_iter().filter(|p| p.0 < BESIDE_POLE*far).map(|p| (p.1,p.2)).collect())
}

/// Whether a set Gauss rule between an extruded section's breaks reads `what` along it to rounding: the
/// flux, or a field's, along a line, a circle, an ellipse or a polynomial spline, whose integrand is a
/// polynomial or a trigonometric one of low degree, and a line's or a circle's area, its speed one number.
fn read_whole(c: &Curve,what: What) -> bool {
    match c {
        Curve::Line {..} | Curve::Circle(..) => true,
        Curve::Ellipse(..) => !what.absolute(),
        Curve::BSpline(b) => !what.absolute() && !b.is_rational(),
        _ => false,
    }
}

/// `terms`, of what `what` integrates.
fn integrated(b: &Brep,f: &Face,what: What) -> Vec<Vec<(f64,f64)>> { integrated_to(b,f,what,0.) }

/// `integrated`, a net's face read by cells as near as `within` asks (`area_to`): a measure's, for none.
fn integrated_to(b: &Brep,f: &Face,what: What,within: f64) -> Vec<Vec<(f64,f64)>> {
    // (a net whose spans hide a sharp turn is read as the same surface with those spans cut)
    if let Surface::BSpline(_,n) | Surface::Offset(_,n,_) = &f.surface { if let Some(cut) = cut_where_sharp(n) {
        let surface = match &f.surface {
            Surface::Offset(frame,_,d) => Surface::Offset(*frame,cut.clone(),*d),
            s => Surface::BSpline(*s.frame(),cut.clone()),
        };
        return integrated_to(b,&Face {surface,..f.clone()},what,within)
    } }
    {
        let mut out: Vec<Vec<(f64,f64)>> = Vec::new();
        let s = &f.surface;
        let [pu,pv] = s.periods();
        let g = |u: f64,v: f64| integrand(s,[u,v],what);
        // The face's box in its parameters. Away from a spline's table, `g` is integrated from the
        // middle of the face's range and across the parameter it spans less: `G` is then as small
        // as the face allows, and an error δ in a use's parameters moves the flux by `G δ` — from 0
        // on a sphere ring turned 9 radians round, `G` is π R³ times the turn, and a pcurve 1e-8
        // off in v moved a gear's flux by 1e-5 of itself
        let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        let sheet = s.defined::<super::blend::Blend>().is_some();
        let mut folds = false;
        // (the least ratio of each derivative's length to the other's on the boundary: a sheet's
        // row or column all but collapsed there, a pole in all but name)
        let mut thin = [f64::INFINITY;2];
        // (the boundary's points beside a net's fold, each with its area factor)
        let mut beside: Vec<(f64,Uv)> = Vec::new();
        // (each use's parameters at sixteenths of its span where `crossings` reads them, the
        // box their even ones, at eighths otherwise: the same parameters)
        let uvs: Vec<Vec<Vec<Uv>>> = f.loops.iter().map(|l| l.iter().map(|c| {
            let e = &b.edges()[c.edge.index()];
            let n = if sixteenths(c,e,s) { 16 } else { 8 };
            (0..=n).map(|j| c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*j as f64/n as f64,e,s,b.vertices())).collect()
        }).collect()).collect();
        for at in uvs.iter().flatten() {
            for &q in at.iter().step_by(if at.len() == 17 { 2 } else { 1 }) {
                for k in 0..2 { lo[k] = lo[k].min(q[k]); hi[k] = hi[k].max(q[k]); }
                folds |= sheet && s.area_factor(q) < ON_FOLD;
                if matches!(s,Surface::BSpline(..)) {
                    let (_,su,sv) = s.d1(q);
                    let (lu,lv) = (norm(su),norm(sv));
                    // (a row collapsed whole, one of them nought, the thinnest of all)
                    if lu > 0. || lv > 0. { thin[0] = thin[0].min(lu/lv); thin[1] = thin[1].min(lv/lu) }
                    if lu > 0. && lv > 0. {
                        let a = norm(cross(su,sv))/(lu*lv);
                        if a < super::geom::NEAR_FOLD { beside.push((a,q)); }
                    }
                }
            }
        }
        // (a swept sheet's face across its fold read by columns instead)
        if folds { if let Some(v) = by_columns(b,f,what,lo,hi) { return vec![vec![(v,0.)]] } }
        // where `G` is gathered from: the face's middle, or on a net the line of its boundary's point
        // nearest the net's fold, where one stands beside it. An edge standing `e` off the sheet is
        // inverted there `e / κ` off along the fold's way (`κ` the area factor), its rate as ill, and
        // `G`, nought on that line, weighs it by nothing: a function of the other parameter, which
        // closes to nought round a loop (#880). Not on a swept sheet, whose own edges lie on it: its
        // rule is of a set order, and from a line at the face's side it reads twice as far
        beside.sort_by(|a,b| a.0.total_cmp(&b.0));
        let from: Uv = std::array::from_fn(|k| beside.first().map_or((lo[k]+hi[k])/2.,|b| b.1[k]));
        // a table's `G` is gathered from a line through every such point: `u` a function of `v`,
        // straight between them and level past them, so what it takes off is a function of `v`
        // alone still. A line through one of two folds a face reaches stands twice as far from the
        // other. (The nearest a fold first, none within a sixteenth of the box of one taken)
        let mut line: Vec<Uv> = Vec::new();
        for &(_,q) in &beside { if line.iter().all(|p| (p[1]-q[1]).abs() >= (hi[1]-lo[1])/16.) { line.push(q) } }
        line.sort_by(|p,q| p[1].total_cmp(&q[1]));
        let level = |v: f64| match line.partition_point(|p| p[1] <= v) {
            0 => line[0][0],
            k if k == line.len() => line[k-1][0],
            k => { let (p,q) = (line[k-1],line[k]); p[0]+(v-p[1])/(q[1]-p[1])*(q[0]-p[0]) }
        };
        // a polynomial net's `G` tabled from there (`Prefix`); a rational net's `g`
        // is a quotient, which no Gauss rule integrates exactly: it takes the stretch-by-stretch
        // rule a swept face does
        // a pole a loop passes through, where the uses arriving and leaving set out along different
        // values of the parameter the surface collapses there (`Brep::close_poles` lays a
        // degenerate edge between them): `g` integrated along that parameter, so that `G` there
        // is nought and the value a use arrives along — which a file's edge standing off its face
        // leaves to within that gap, and a curve passing near the pole sweeps through in a hair of
        // its span — weighs nothing
        // — a sheet's row or column all but collapsed where the boundary reaches it too (one of
        // its derivatives a thousandth of the other's there: a fillet's net run into a corner),
        // where the parameter along it is read off its edges' feet as ill as at a pole
        // (on a surface turned about an axis `u`, whichever way the edge runs farther: one laid between
        // two uses arriving a hair apart, each a few billionths off the pole, went twice as far along
        // `v`, #1977)
        let collapsed = f.loops.iter().flatten().find_map(|c| match (&b.edges()[c.edge.index()].curve,&c.pcurve) {
            (EdgeCurve::Degenerate,Pcurve::Line {..}) if about_axis(s).is_some() => Some(0),
            (EdgeCurve::Degenerate,&Pcurve::Line {a,b}) => (0..2).max_by(|&i,&j| (a[i]-b[i]).abs().total_cmp(&(a[j]-b[j]).abs())),
            _ => None,
        }).or_else(|| (0..2).filter(|&k| thin[k] < BESIDE_POLE).min_by(|&i,&j| thin[i].total_cmp(&thin[j])));
        // — and on a surface turned about an axis, where the boundary passes beside a pole with no edge
        // laid there (`beside_pole`), at an edge's end or between two
        let passes = if collapsed.is_none() { beside_pole(b,f) } else { None };
        let collapsed = collapsed.or(passes.as_ref().map(|_| 0));
        // a net's face read cell by cell (`by_cells`) — but a polynomial one's flux, which its table
        // reads exactly, and a face reaching a collapsed row, read along the parameter collapsed
        if let (Surface::BSpline(_,n) | Surface::Offset(_,n,_),None) = (s,collapsed) {
            if !(matches!(s,Surface::BSpline(..)) && !n.is_rational() && matches!(what,What::Flux)) { return by_cells(b,f,what,n,from[0],&uvs,within) }
        }
        let mut prefix = match s {
            Surface::BSpline(_,n) if !n.is_rational() && matches!(what,What::Flux) && collapsed != Some(1) => Some(Prefix::new(n,from[0])),
            _ => None,
        };
        // a sheet carried between two straight edges (a polyhedral tool's edge swept, `Blend`): its
        // point affine in `u` at every `v` — the carry is rigid, its rate affine in the point — so
        // the flux's `g` is a quadratic in `u`, which two Gauss nodes integrate exactly, read along
        // `u` whichever its face spans less (along `v` the screw's turn makes it no polynomial, and
        // the general rule read forty nodes a stretch, every face of a sweep's arrangement)
        let ruled = matches!(what,What::Flux) && s.defined::<super::blend::Blend>().is_some_and(|bl| matches!((&bl.a,&bl.b),(Curve::Line {..},Curve::Line {..})));
        // the parameter `g` is integrated along (`G` then multiplies the other's derivative)
        let near_pole = collapsed.is_some() || !(super::topo::poleless(s) || (matches!(s,Surface::BSpline(..)) || s.defined::<super::blend::Blend>().is_some()));
        // (on a sheet, the parameter whose knots across the face are fewer: `G` is read a stretch
        // between them at a time, each node's work the stretches it crosses)
        let fewer = match s {
            Surface::BSpline(..) if lo.iter().chain(&hi).all(|x| x.is_finite()) =>
                Some(if s.breaks(1,[lo[1],hi[1]]).len() < s.breaks(0,[lo[0],hi[0]]).len() { 1 } else { 0 }),
            _ => None,
        };
        // (an extrusion whose section a set rule may step over — a slid torus's contact, all but a corner
        // where the slide is all but level — gathered along its rulings, in closed form: the section is
        // read round the boundary alone, settled)
        let stepped = match s { Surface::Extrusion(_,c) => !read_whole(c,what),_ => false };
        let along = match collapsed { Some(k) if !ruled => k,_ => if ruled || prefix.is_some() { 0 } else if stepped { 1 } else if let Some(k) = fewer { k }
            else if !(hi[1]-lo[1] < hi[0]-lo[0]) { 0 } else { 1 } };
        let base = if prefix.is_some() || !lo[along].is_finite() { 0. } else { from[along] };
        let periodic = [pu,pv][along].is_some();
        let closed = if prefix.is_some() || !what.plain() { None } else { Closed::new(s,what.area(),along,base) };
        // **where the set rule would step over what the face's section does, it is cut there** (`sharp_cuts`):
        // read once a face and the same cuts for every reading, so `G` is as smooth a function of the
        // other parameter as the set rule's. A face with nothing sharp on it has none, and is read as it
        // always was, to the bit. (A net is cut at its knots, and read by cells.) **A turned face's are its
        // section's own**: `g` there is the section's functions times the turn's `1, cos, sin` and their
        // products (the flux's, and a moment's), at most five together, so what the rule misses at any turn it
        // misses at one of five — and its area's `g` is one for every turn. Any other face is probed along five lines across it,
        // and what stands between them is not seen
        let sharp: Vec<f64> = if closed.is_some() || prefix.is_some() || ruled || matches!(s,Surface::BSpline(..) | Surface::Offset(..))
            || !lo.iter().chain(&hi).all(|x| x.is_finite()) || !(hi[along] > lo[along]) { Vec::new() } else {
            let across = 1-along;
            let read = |w: f64,line: f64| if along == 0 { g(w,line) } else { g(line,w) };
            let turned = along == 1 && matches!(s,Surface::Revolution(..));
            let lines: Vec<f64> = (0..if turned && what.area() { 1 } else { 5 })
                .map(|k| lo[across]+(hi[across]-lo[across])*k as f64/if turned { 5. } else { 4. }).collect();
            let mut knots = vec![lo[along]];
            knots.extend(s.breaks(along,[lo[along],hi[along]]));
            knots.push(hi[along]);
            let missed: Vec<f64> = lines.iter().flat_map(|&l| unseen(&knots,Reads::Ten,&|w| {
                let (x,su,sv) = s.d1(if along == 0 { [w,l] } else { [l,w] });
                (x,if along == 0 { su } else { sv })
            })).collect();
            let blind = !missed.is_empty();
            knots.extend(missed);
            knots.sort_by(f64::total_cmp);
            knots.dedup();
            let size = lines.iter().map(|&l| gauss(lo[along],hi[along],4,&mut |w| read(w,l).abs())).fold(0.,f64::max);
            let each = if knots.len() == 2 { pieces(hi[along]-lo[along],periodic) } else { 2 };
            let mut cuts: Vec<f64> = lines.iter().flat_map(|&l| knots.windows(2)
                .flat_map(|w| sharp_cuts(w[0],w[1],each,BOUNDED*size,&mut |x| read(x,l))).collect::<Vec<_>>()).collect();
            if blind || !cuts.is_empty() { cuts.extend(&knots[1..knots.len()-1]) }
            cuts.sort_by(f64::total_cmp);
            cuts.dedup();
            cuts
        };
        // ∫ from the base, a stretch at a time between the surface's breaks along it
        let mut rows: Vec<Option<Row>> = Vec::new();
        let mut big_g = |u: f64,v: f64| {
            // (the table starts from a knot: read from the line by the difference)
            if let Some(p) = prefix.as_mut() { return p.big_g(u,v)-if line.is_empty() { 0. } else { p.big_g(level(v),v) } }
            if let Some(g) = closed.as_ref().and_then(|c| c.at([u,v])) { return g }
            let x = [u,v][along];
            // (a polynomial net read along its iso curve there, `Iso`)
            let mut iso = match s { Surface::BSpline(_,n) if !n.is_rational() => Some(Iso::new(n,along,[v,u][along],std::mem::take(&mut rows))),_ => None };
            let mut at_x = |w: f64| match iso.as_mut() {
                Some(c) => { let (x,su,sv) = c.d1(w); integrand_of(x,su,sv,what) }
                None => if along == 0 { g(w,v) } else { g(u,w) },
            };
            if !sharp.is_empty() {
                let (p,q) = (base.min(x),base.max(x));
                let mut at = vec![p];
                at.extend(sharp.iter().copied().filter(|&c| c > p && c < q));
                at.push(q);
                return (x-base).signum()*at.windows(2).map(|w| gauss(w[0],w[1],1,&mut at_x)).sum::<f64>()
            }
            let cuts = s.breaks(along,[base,x]);
            let read = if cuts.is_empty() { if ruled { gauss2(base,x,&mut at_x) } else { gauss(base,x,pieces(x-base,periodic),&mut at_x) } } else {
                let mut at = vec![base];
                if x >= base { at.extend(cuts) } else { at.extend(cuts.into_iter().rev()) }
                at.push(x);
                at.windows(2).map(|w| gauss(w[0],w[1],2,&mut at_x)).sum::<f64>()
            };
            if let Some(c) = iso { rows = c.rows; }
            read
        };
        // ∬ g du dv = ∮ G dv with G along u, or -∮ G du with G along v
        let (other,sign) = if along == 0 { (1,1.) } else { (0,-1.) };
        // the face's own scale, `G` at its box's corners across its span: an edge whose integral
        // is all but nought (one along the base, or a chart's edge where `G` vanishes) is settled to
        // a part in 1e-13 of the face's, not of its own, which its rounding would never reach
        // — and to a part in 1e4 of the strip its own tolerance leaves undetermined, the face's
        // scale times the tolerance over the face's size: a file's edge standing off its face has
        // feet that kink where they meet a sheet's edge, which a rule refines to the cap without
        // reading the face more truly than its edge stands
        let (scale,size) = if lo.iter().chain(&hi).all(|x| x.is_finite()) {
            let corners = [[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]];
            let at: Vec<V> = corners.iter().map(|&q| s.point(q)).collect();
            let size = (0..4).flat_map(|i| (0..4).map(move |j| (i,j))).map(|(i,j)| crate::util::space::distance(at[i],at[j])).fold(0.,f64::max);
            (corners.iter().map(|&[u,v]| big_g(u,v).abs()).fold(0.,f64::max)*(hi[other]-lo[other]),size)
        } else { (0.,0.) };
        let floor = |tol: f64| scale*if size > 0. { (1e-4*tol/size).max(1e-13) } else { 1e-13 };
        for (l,uvs) in f.loops.iter().zip(&uvs) {
            let mut row: Vec<(f64,f64)> = Vec::new();
            for (c,uvs) in l.iter().zip(uvs) {
                let e = &b.edges()[c.edge.index()];
                // a pole's degenerate edge counts by its line in the face's parameters: along `u` (a
                // sphere's, a cone's) nothing in dv but its du, along `v` (a spline's collapsed row,
                // #993) its dv, `G` there the face's width up to it
                // — or by its curve there: an arc beside a swallowtail's point, shorter in space than
                // the tolerance, runs along the sheet's kernel, 1.6e-4 across a face 0.006 wide, and
                // left out the face's flux stood 1.0e-3 off (ring 42 of #1729's). One inverted from
                // the edge counts nothing: a point has no curve to invert
                if matches!((&e.curve,&c.pcurve),(EdgeCurve::Degenerate,Pcurve::Inverse {..})) {
                    row.push((0.,0.)); continue
                }
                // `G dv` at a point of the edge on the face, given its parameters and their rate
                let mut value = |[u,v]: Uv,d: Uv| { let dv = d[other]; if dv == 0. { 0. } else { sign*big_g(u,v)*dv } };
                // a traced curve inverted onto the face: read across planes, a span of its points
                // at a time (#798)
                if let (EdgeCurve::Curve(Curve::Traced(tr)),&Pcurve::Inverse {a,b:z}) = (&e.curve,&c.pcurve) {
                    let line = along_trace(tr,e,[a,z],s,b.vertices(),0.,&mut value);
                    row.push((if c.reversed { -line } else { line },0.));
                    continue
                }
                let span = e.t[1]-e.t[0];
                let periodic = pu.is_some() || pv.is_some() || matches!(&e.curve,EdgeCurve::Curve(c) if c.period().is_some());
                // each node's point sought from the last node's, carried along by its rate, where
                // that node is just behind it (the nodes of a reading run along the edge in order)
                let mut last: Option<(f64,Uv,Uv)> = None;
                let mut integrand = |t: f64| {
                    let seed = last.filter(|&(t0,_,_)| t >= t0 && t-t0 <= span.abs()/8.)
                        .map(|(t0,uv,d)| [uv[0]+d[0]*(t-t0),uv[1]+d[1]*(t-t0)]);
                    let (uv,d) = c.pcurve.at_and_derivative_from(t,e,s,b.vertices(),seed);
                    last = Some((t,uv,d));
                    value(uv,d)
                };
                // where the edge's curve or its curve in the face's parameters may jump in a derivative
                let mut breaks = if let EdgeCurve::Curve(c) = &e.curve { c.breaks(e.t) } else { vec![] };
                if let Pcurve::Curve(p) = &c.pcurve { breaks.extend(p.breaks(e.t)); }
                breaks.extend(edge_unseen(e,&breaks));
                breaks.extend(crossings(c,e,s,b.vertices(),uvs,what.absolute()));
                breaks.extend(passes.iter().flatten().filter(|p| p.0 == c.edge.index()).map(|p| p.1));
                breaks.sort_by(f64::total_cmp);
                breaks.dedup();
                let line = if !breaks.is_empty() {
                    // smooth between its knots or points: integrated a stretch at a time
                    let mut cuts = vec![e.t[0]];
                    cuts.extend(breaks);
                    cuts.push(e.t[1]);
                    // (ten nodes a stretch, checked: most stretches of a spline ten read to their
                    // last bits, and a file's curve of a hundred knots was read at twice the nodes
                    // it needed; a stretch ten do not read is settled)
                    // (settled a stretch at a time on a surface with a pole, where a curve passing near
                    // it sweeps half a turn of the collapsed parameter in a hair of a stretch)
                    if near_pole { cuts.windows(2).map(|w| settled(w[0],w[1],1,floor(e.tol()),&mut integrand)).sum() }
                    else { cuts.windows(2).map(|w| checked(w[0],w[1],floor(e.tol()),&mut integrand)).sum() }
                } else { settled(e.t[0],e.t[1],pieces(span,periodic),floor(e.tol()),&mut integrand) };
                row.push((if c.reversed { -line } else { line },0.));
            }
            // the loop closed in the face's parameters, each use's end joined straight to the next's
            // start: the kernel's measured gaps between them are small in space, but `G` across a
            // spline face's chart can be large, and Green's theorem needs a closed curve
            // — and each use's own ends closed to where its curve arrives: an inverse curve's end
            // is read where the walk put it, on the branch of a pole the next use leaves along,
            // its curve a hair in from it on the branch it arrives along (its feet swinging round
            // the pole it passes within its tolerance of); the rule above reads the curve inside,
            // so the chord between the two is the face's boundary there (`sound`'s `Drawn::leap`
            // reads the region it closes)
            let ends: Vec<[Uv;4]> = l.iter().map(|c| {
                let e = &b.edges()[c.edge.index()];
                let (a,z) = (c.pcurve.at(e.t[0],e,s,b.vertices()),c.pcurve.at(e.t[1],e,s,b.vertices()));
                let inside = |t: f64,end: Uv,h: f64| {
                    if !matches!(c.pcurve,Pcurve::Inverse {..}) { return end }
                    let (q,d) = c.pcurve.at_and_derivative(t+h,e,s,b.vertices());
                    // (the curve a hair in where it stands farther from the end than its rate
                    // carries it there: a leap; else the end itself, so a smooth end adds nothing,
                    // not even rounding)
                    let step = (d[0]*h).dhypot(d[1]*h);
                    let gap = (q[0]-end[0]).dhypot(q[1]-end[1]);
                    if q.iter().all(|x| x.is_finite()) && gap.is_finite() && gap > 10.*step.max(1e-12*(1.+end[0].abs()+end[1].abs())) { q } else { end }
                };
                let h = 1e-9*(e.t[1]-e.t[0]);
                let (ai,zi) = (inside(e.t[0],a,h),inside(e.t[1],z,-h));
                if c.reversed { [z,zi,ai,a] } else { [a,ai,zi,z] }
            }).collect();
            for k in 0..ends.len() {
                let next = &ends[(k+1)%ends.len()];
                let path = [ends[k][2],ends[k][3],next[0],next[1]];
                row[k].1 = path.windows(2).map(|w| {
                    let (p,q) = (w[0],w[1]);
                    let dv = q[other]-p[other];
                    if dv == 0. { 0. } else { gauss(0.,1.,1,&mut |x| sign*big_g(p[0]+x*(q[0]-p[0]),p[1]+x*(q[1]-p[1]))*dv) }
                }).sum();
            }
            out.push(row);
        }
        out
    }
}

/// The fewest poles a net's face has for `fluxes_bounded` to estimate its flux rather than read
/// it: a fitted sheet graded to hundreds of knots each way (a tumbling torus's, #1013), whose
/// table `Cells` reads strip by strip across every knot the face spans.
const ESTIMATED_POLES: usize = 40_000;

/// The same of a rational net: its exact reading is no table but a rule within a rule, halved where
/// the weights bend it, and a round's canal a few hundred sections long costs many times its grid
/// (benchy's gunwale, sewn of two halves, read its rims' rounds so for 2.5 s of processor time, for
/// one sign).
const ESTIMATED_RATIONAL: usize = 512;

/// The fewest grid points inside a face its estimate is taken on: a face narrower than that across
/// the grid is read exactly.
const ESTIMATED_INSIDE: usize = 1024;

/// **Each face's flux with a bound on its error** — what a sign is read from (`sew::orient`), never
/// a measure. A face on a net of `ESTIMATED_POLES` poles or more, or a rational one of
/// `ESTIMATED_RATIONAL`, is read by the midpoint rule on two grids over its loops' box, each point
/// weighed by the winding number of its loops as stored (Green's theorem's `∮ G dv` is
/// `∬ g w du dv`, so the sense comes as `terms`' does), and the finer kept, its error the two
/// readings' difference twice over and, for the cells its loops cut (each counted whole or not at
/// all), `|g|` where each row crosses a loop times a cell; every other face is read exactly
/// (`terms`), with no error.
pub fn fluxes_bounded(b: &Brep) -> Vec<(f64,f64)> {
    crate::util::par::indices(b.faces().len(),|fi| {
        let f = &b.faces()[fi];
        estimated(b,f).unwrap_or_else(|| (terms(b,fi).iter().flatten().map(|t| t.0+t.1).sum(),0.))
    })
}

/// A large net's face's flux on the grid (`fluxes_bounded`), or none where it is read exactly.
fn estimated(b: &Brep,f: &Face) -> Option<(f64,f64)> {
    let s = &f.surface;
    let Surface::BSpline(_,n) = s else { return None };
    let fewest = if n.weights.is_some() { ESTIMATED_RATIONAL } else { ESTIMATED_POLES };
    if n.poles.len()*n.poles[0].len() < fewest || s.periods() != [None,None] { return None }
    // each loop's polygon in the face's parameters, its uses in the order the loop runs them
    const PER_USE: usize = 64;
    let mut loops: Vec<Vec<Uv>> = Vec::new();
    for l in &f.loops {
        let mut ring: Vec<Uv> = Vec::new();
        for c in l {
            let e = &b.edges()[c.edge.index()];
            let mut pts: Vec<Uv> = (0..=PER_USE).map(|j| c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*j as f64/PER_USE as f64,e,s,b.vertices())).collect();
            if c.reversed { pts.reverse() }
            ring.extend(pts);
        }
        if !ring.iter().flatten().all(|x| x.is_finite()) { return None }
        if ring.len() >= 3 { loops.push(ring) }
    }
    let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
    for q in loops.iter().flatten() { for k in 0..2 { lo[k] = lo[k].min(q[k]); hi[k] = hi[k].max(q[k]) } }
    if !(hi[0] > lo[0] && hi[1] > lo[1]) { return None }
    // the midpoint rule on an `m` × `m` grid of the box, each row's winding read along it
    let grid = |m: usize| -> (f64,usize,f64) {
        let (hu,hv) = ((hi[0]-lo[0])/m as f64,(hi[1]-lo[1])/m as f64);
        let (mut sum,mut inside,mut cut) = (0.,0,0.);
        for j in 0..m {
            let v = lo[1]+(j as f64+0.5)*hv;
            // (each edge crossing the row: where, and +1 upward, −1 downward)
            let mut cross: Vec<(f64,i32)> = Vec::new();
            for ring in &loops {
                for i in 0..ring.len() {
                    let (p,q) = (ring[i],ring[(i+1)%ring.len()]);
                    if (p[1] <= v) != (q[1] <= v) {
                        cross.push((p[0]+(v-p[1])/(q[1]-p[1])*(q[0]-p[0]),if q[1] > p[1] { 1 } else { -1 }));
                    }
                }
            }
            if cross.is_empty() { continue }
            cross.sort_by(|a,b| a.0.total_cmp(&b.0));
            for &(u,_) in &cross { cut += integrand(s,[u,v],What::Flux).abs() }
            // (the winding at `u` is the sum of the crossings beyond it)
            let mut k = cross.len();
            let mut w: i32 = 0;
            for i in (0..m).rev() {
                let u = lo[0]+(i as f64+0.5)*hu;
                while k > 0 && cross[k-1].0 > u { k -= 1; w += cross[k].1 }
                if w != 0 { sum += w as f64*integrand(s,[u,v],What::Flux); inside += 1 }
            }
        }
        (sum*hu*hv,inside,cut*hu*hv)
    };
    let (fine,inside,cut) = grid(256);
    if inside < ESTIMATED_INSIDE || !cut.is_finite() { return None }
    let (coarse,..) = grid(128);
    Some((fine,2.*(fine-coarse).abs()+cut))
}
