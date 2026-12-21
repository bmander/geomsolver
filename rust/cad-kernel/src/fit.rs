//! **A face's surface as a B-spline net**, exact or fitted (#1079: a fit, not a file's): a sheet
//! as its own, a loft's (`blend_net`), a tube's (`tube_net`) and a family wall's (`family_net`)
//! as the net fitted to it within `FIT`, and an affine image as its preimage's exact net over the
//! parameters its face reaches, its poles mapped (`face_net`, `OnNet`). What the STEP writer
//! writes such a face as (`step::face_nets`), and what a grown face is put on (`offset`).
use crate::util::part;
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{Curve,Frame,Surface};
use std::sync::Arc;
use super::topo::{Brep,EdgeCurve,EdgeId,Face,FaceId,Pcurve};
use super::geom::Uv;
use std::borrow::Cow;
use std::collections::BTreeMap;
use crate::util::space::{add,distance,dot,norm,scale};
use super::geom::V;

/// How near its exact surface or curve a loft's face or rail is written (millimetres): the file
/// carries a B-spline fitted within this, its parameters the exact geometry's.
pub const FIT: f64 = 1e-6;

/// The bar a curve is fitted to where no tolerance is stated (millimetres): a thousandth of `FIT`,
/// the bar a loft's face or rail is written within. A Hermite cubic's error keeps its sign along a
/// piece, so a reader's measures move by about the bar over the solid's size — over its thickness,
/// for a thin one: held to a tenth of `FIT`, the half torus read 1.5e-8 off by the kernel's own
/// measure; to a hundredth, brep-bench's grazing cylinders (a cushion 0.01 thick) 2.6e-8, where
/// cutting a piece at every marched point read them 6e-9.
pub const EXACT: f64 = FIT/1000.;

/// A loft face's B-spline within `FIT`: on its rails' own poles where they are lines or splines,
/// exactly along them and along a line's carry, fitted along a screw alone and within `EXACT`
/// (`rails_carried`).
/// Otherwise fitted on uniform samples: cubic across the section, and cubic along the guide
/// where it turns or linear where it runs straight (a blend carried along a line is linear in `v`).
/// A screw a cubic net cannot follow within `FIT` at the fit's cap (a section carried round many
/// turns, #243 L6) is fitted quintic along it, as a face family's wall is. Refused where no net
/// the fit may grow to comes within `FIT`, rather than written further off. With how far the net
/// was measured off the face (bounded, on the rails' poles).
pub fn blend_net(b: &super::blend::Blend) -> Result<(super::nurbs::Net,f64),KernelError> {
    if let Some(on_rails) = rails_carried(b) { return Ok(on_rails) }
    let (dv,nv) = match b.carry {
        super::geom::Carry::Line {..} => (1,1),
        // a quarter of a turn a span to start with, as a helix wants
        super::geom::Carry::Screw {angle,..} => (3,((angle.abs()/std::f64::consts::FRAC_PI_2).ceil() as usize).max(4)),
    };
    let f = |u,v| b.d1([u,v]).0;
    // (a traced rail as any smooth rail, #1034: its parameter runs evenly along it, so no net
    // breaks at its points, as one did while its pace stepped at each)
    let fit = |dv: usize| super::nurbs::fit_net(&f,3,dv,8,nv,FIT);
    let fitted = match fit(dv) {
        Some((_,err)) if err > FIT && dv == 3 => fit(5),
        other => other,
    };
    match fitted {
        Some((net,err)) if err <= FIT => Ok((net,err)),
        Some((_,err)) => Err(KernelError::failed(format!("a loft face is fitted no nearer than {err:.3e} mm to its surface, past the file's {FIT:e}"))),
        None => Err(KernelError::failed("a loft face could not be fitted (its surface is degenerate)")),
    }
}

/// The degree a screwed loft face's net is written at along `v`, its screw's (`rails_carried`):
/// nine, as a spline's miss of a helix falls as the tenth power of its spans, so it holds `EXACT`
/// in fewer rows than a quintic holds `FIT` (brep-bench's spline bar screwed through a rod ten
/// times larger: 63 rows, where a quintic held `FIT` in 96 and would hold `EXACT` in some 300).
/// The standard bounds no degree; the kernel's reader reads to 25, as OCCT's does.
const SCREWED_DEGREE: usize = 9;
/// The most spans a screwed loft face's net is laid in along `v` before its rails are refitted
/// (`rails_carried`).
const MOST_SCREWED_SPANS: usize = 2048;

/// **A loft face whose rails are splines, written on the rails' own poles** (`blend_net`): where
/// both are lines or B-splines (rational ones weighing their poles alike), `S(u, v)` is `Σ Nᵢ(u)
/// carry_v((1 − v) Pᵢ + v Qᵢ)`, the carry being affine and the basis summing to one — the rails'
/// knots and poles along `u`, exactly, made one knot vector and one degree (`nurbs::compatible`),
/// and each pole's own path along `v`. A line's carry is that path, written exactly (two rows). A
/// screw's is no rational curve: its waves are interpolated on one clamped, uniform knot vector of
/// degree nine, the least number of spans whose miss is within `EXACT`, the bar the file's curves
/// are held to, and each pole's helix written on them. (Held within `FIT` alone, a thread's flanks
/// rippled by their miss about the exact edges that trim them, and a reader's feet of those edges
/// on a flank's rim fell off its domain on one side: brep-bench's thread crest across a runout read
/// 7e-8 off, where within `EXACT` it reads 3e-9.) The parts of a pole's path along the axis are
/// linear in `v`, and written exactly, so its miss is its distances off the axis times the waves'
/// misses (`cos θv`, `sin θv` by `|(P − c)⊥|`, `v cos θv`, `v sin θv` by `|(Q − P)⊥|`), read once
/// over the scalar functions; and the net's, a convex combination of its poles' paths, no more than
/// the most of theirs. Fitted on uniform samples instead, brep-bench's spline bar screwed four
/// turns through a rod ten times larger (`scale/spline-bar-screwed-through-rod-ten-times-larger`)
/// was written on 513 × 257 and 257 × 257 poles; on its rails' 168 and 171 poles it is 63 rows of
/// each. None where the rails are any other curve, or the screw would need more than
/// `MOST_SCREWED_SPANS`: they are fitted as before.
fn rails_carried(b: &super::blend::Blend) -> Option<(super::nurbs::Net,f64)> {
    use super::geom::Carry;
    use super::nurbs::{Net,interpolate_on};
    let (a,q) = super::nurbs::compatible(&rail(&b.a,b.ta)?,&rail(&b.b,b.tb)?).ok()?;
    // (rational rails blend on their poles only where they weigh them alike)
    if a.weights != q.weights { return None }
    let (dv,vknots,poles,err) = match b.carry {
        Carry::Line {delta} => {
            let poles = a.poles.iter().zip(&q.poles).map(|(&p,&q)| vec![p,add(q,delta)]).collect();
            (1,vec![0.,0.,1.,1.],poles,0.)
        }
        Carry::Screw {center,axis,angle,advance} => {
            use crate::util::space::{cross,sub};
            // each pole's path, `c + (W + vD)∥ + a v k + cos θv (W + vD)⊥ + sin θv k × (W + vD)⊥`
            // (`W = P − c`, `D = Q − P`): the parts along the axis linear in `v`, the rest waves
            let across = |w: V| sub(w,scale(axis,dot(w,axis)));
            let r0 = a.poles.iter().map(|&p| norm(across(sub(p,center)))).fold(0.,f64::max);
            let r1 = a.poles.iter().zip(&q.poles).map(|(&p,&q)| norm(across(sub(q,p))))
                .fold(0.,f64::max);
            // `n` uniform spans over `[0, 1]`, carried on `wide` spans past either end, clamped
            let knots = |n: usize,wide: usize| -> Vec<f64> {
                let (d,at) = (SCREWED_DEGREE,|i: isize| i as f64/n as f64);
                let (lo,hi) = (-(wide as isize),(n+wide) as isize);
                let mut k = vec![at(lo);d];
                k.extend((lo..=hi).map(at));
                k.extend(vec![at(hi);d]);
                k
            };
            // `f` interpolated over `[0, 1]` widened by the degree's spans each way and cut back to
            // it (`BSpline::segment`, the knots `n` uniform spans, clamped): clamped at `0` and `1`
            // themselves the interpolant is exact there and bows most just inside, its miss within
            // the run its least anywhere
            let interpolated = |f: &dyn Fn(f64) -> V,n: usize| -> Option<super::nurbs::BSpline> {
                Some(interpolate_on(f,SCREWED_DEGREE,knots(n,SCREWED_DEGREE))?.segment([0.,1.]))
            };
            // `(cos θv, sin θv)` and `v (cos θv, sin θv)` interpolated on `n` spans and scaled by
            // `λ`, the reciprocal of the first's mean radius: an interpolant bows to one side of
            // the circle between its sites, so unscaled the face stood off by its miss on the same
            // side all along, and a reader's volume moved by its area times that (brep-bench's
            // spline bar read 1.2e-9 off where a net five times as fine read 8e-11); scaled, it
            // stands either side, and its worst miss is halved. With how far the net misses: the
            // waves' misses read at 32 points a span, each carried by the most its poles stand off
            // the axis
            let waves = |n: usize| -> Option<([super::nurbs::BSpline;2],f64)> {
                let wave = |v: f64| { let (s,c) = (angle*v).dsin_cos(); [c,s,0.] };
                let along = |v: f64| scale(wave(v),v);
                let mut fits = [interpolated(&wave,n)?,interpolated(&along,n)?];
                let at: Vec<f64> = (0..=32*n).map(|i| i as f64/(32*n) as f64).collect();
                let lambda = at.len() as f64
                    /at.iter().map(|&v| norm(fits[0].point(v))).sum::<f64>();
                for p in fits.iter_mut().flat_map(|f| f.poles.iter_mut()) { *p = scale(*p,lambda); }
                for f in &mut fits { f.forget() }
                let most = |k: usize,f: &dyn Fn(f64) -> V| at.iter()
                    .map(|&v| distance(fits[k].point(v),f(v))).fold(0.,f64::max);
                let err = r0*most(0,&wave)+r1*most(1,&along);
                Some((fits,err))
            };
            // the spans doubled from a quarter turn each until the net is within `EXACT`, the bar
            // the file's curves are held to — or, where doubling stops bringing it nearer (the
            // floor of a float's rounding, on a part a kilometre across) or may not go on, within
            // `FIT` — then the least between the last two halved toward
            let mut n = ((angle.abs()/std::f64::consts::FRAC_PI_2).ceil() as usize).max(1);
            let mut fit = waves(n)?;
            let (mut short,mut aim) = (0,EXACT);
            while fit.1 > aim {
                let more = if n < MOST_SCREWED_SPANS { Some(waves(2*n)?) } else { None };
                match more {
                    Some(more) if more.1 < fit.1/8. => (short,n,fit) = (n,2*n,more),
                    more => {
                        aim = FIT;
                        if fit.1 > FIT { (short,n,fit) = (n,2*n,more.filter(|m| m.1 <= FIT)?); }
                        break
                    }
                }
            }
            while n-short > 1 {
                let mid = (short+n)/2;
                let f = waves(mid)?;
                if f.1 <= aim { (n,fit) = (mid,f); } else { short = mid; }
            }
            let ([w0,w1],err) = fit;
            let greville: Vec<f64> = (0..w0.poles.len())
                .map(|j| super::nurbs::greville(&w0.knots,SCREWED_DEGREE,j)).collect();
            // each pole's path on the waves' poles: its linear parts' poles their values at the
            // Greville abscissae, exactly
            let poles = a.poles.iter().zip(&q.poles).map(|(&p,&q)| {
                let (w,d) = (sub(p,center),sub(q,p));
                let (wp,dp) = (across(w),across(d));
                let (base,rise) = (add(center,sub(w,wp)),add(sub(d,dp),scale(axis,advance)));
                let (wq,dq) = (cross(axis,wp),cross(axis,dp));
                let rows = greville.iter().zip(w0.poles.iter().zip(&w1.poles));
                rows.map(|(&g,(&[c0,s0,_],&[c1,s1,_]))| {
                    let waves = add(add(scale(wp,c0),scale(wq,s0)),
                        add(scale(dp,c1),scale(dq,s1)));
                    add(add(base,scale(rise,g)),waves)
                }).collect::<Vec<V>>()
            }).collect::<Vec<_>>();
            (SCREWED_DEGREE,w0.knots,poles,err)
        }
    };
    let nv = vknots.len()-dv-1;
    let weights = a.weights.as_ref().map(|w| w.iter().map(|&w| vec![w;nv]).collect());
    Some((Net::of(a.degree,dv,a.knots,vknots,poles,weights),err))
}

/// A loft face's rail over the fraction `u` of its stretch `t` (`Blend`'s `a₀ + u Δa`) as a
/// B-spline over `[0, 1]`, the same points at the same fractions: a line's segment, or a B-spline's
/// stretch on its own knots and poles (`BSpline::segment`), run the other way where `t` runs down
/// (`BSpline::reversed`) and carried onto `[0, 1]` (`BSpline::over`). None for any other curve, a
/// stretch of no length, or one past a spline's domain (where the face reads the spline held at its
/// end).
fn rail(c: &Curve,t: [f64;2]) -> Option<super::nurbs::BSpline> {
    use super::nurbs::BSpline;
    let (lo,hi) = (t[0].min(t[1]),t[0].max(t[1]));
    if !(lo < hi) || !lo.is_finite() || !hi.is_finite() { return None }
    let s = match c {
        Curve::Line {p,d} => {
            BSpline::new(1,vec![lo,lo,hi,hi],vec![add(*p,scale(*d,lo)),add(*p,scale(*d,hi))]).ok()?
        }
        Curve::BSpline(bs) => {
            let [a,z] = bs.domain();
            if !bs.periodic && (lo < a || hi > z) { return None }
            bs.segment([lo,hi])
        }
        _ => return None,
    };
    Some(if t[1] < t[0] { s.reversed() } else { s }.over([0.,1.]))
}

/// **A tube's face as the file writes it** (#1076): the standard has no pipe about a curve, and a
/// tube about an ellipse is no rational surface (its rims are the ellipse's parallels), so the net
/// through it over the face's parameter box `at` (its whole turn each way where none is given),
/// fitted within `FIT` as a loft face is, cubic each way, its parameters the tube's — the face's
/// pcurves read on it as on the tube. With how far the net was measured off the tube.
pub fn tube_net(s: &Surface,at: Option<[[f64;2];2]>) -> Result<(super::nurbs::Net,f64),KernelError> {
    let [[u0,u1],[v0,v1]] = at.or_else(|| super::query::domain(s)).ok_or_else(|| KernelError::failed("a tube about a curve of no bounded stretch"))?;
    let f = |u: f64,v: f64| s.point([u0+(u1-u0)*u,v0+(v1-v0)*v]);
    match super::nurbs::fit_net(&f,3,3,8,8,FIT) {
        Some((mut net,err)) if err <= FIT => {
            for k in &mut net.uknots { *k = u0+(u1-u0)**k; }
            for k in &mut net.vknots { *k = v0+(v1-v0)**k; }
            Ok((net,err))
        }
        Some((_,err)) => Err(KernelError::failed(format!("a tube's face is fitted no nearer than {err:.3e} mm to its surface, past the file's {FIT:e}"))),
        None => Err(KernelError::failed("a tube's face could not be fitted (its surface is degenerate)")),
    }
}

/// A face family's wall as the file writes it (#243 L2): on its own net where its edge is a line or
/// a spline over its whole span (`family_own`), exactly; otherwise the net through it fitted within
/// `FIT` as a loft face is — cubic along its edge, quintic along the family, whose rails may wind many
/// times (a cubic through a twisted wall's 512 rows of a three-and-a-half-turn auger misses by
/// 1e-6) — its `v` the family's running number over its interval. With how far the net was
/// measured off the wall.
pub fn family_net(w: &super::family::Sheet) -> Result<(super::nurbs::Net,f64),KernelError> {
    if let Some(net) = family_own(w) { return Ok((net,0.)) }
    let [a,b] = w.span();
    let pieces = w.stations.spans.len().clamp(4,64);
    let err = match super::nurbs::fit_net(&|u,v| w.d1([u,a+(b-a)*v]).0,3,5,8,pieces,FIT) {
        Some((mut net,err)) if err <= FIT => {
            for k in &mut net.vknots { *k = a+(b-a)**k; }
            return Ok((net,err))
        }
        Some((_,err)) => err,
        None => return Err(KernelError::failed("a face family's wall could not be fitted (its surface is degenerate)")),
    };
    // (a wall whose stations' polynomials meet at an angle, its piece by piece)
    if let Some(fit) = family_pieces(w).filter(|f| f.1 <= FIT) { return Ok(fit) }
    Err(KernelError::failed(format!("a face family's wall is fitted no nearer than {err:.3e} mm to its surface, past the file's {FIT:e}")))
}

/// **A face family's wall on its own net**: where its edge is a line, or a B-spline run
/// over its whole span (either way round) with its knots and weights fixed, the wall is
/// `Σᵢ Nᵢ(u) Pᵢ(s)` — the edge's own basis along `u`, and each pole `Pᵢ` between a piece's nodes the
/// degree-five polynomial through its six (`Stations`) — so the net along `u` is the edge's knots
/// and weights, its poles in the order the wall walks them, and along `s` each piece's polynomial
/// written in its Bernstein form over the piece and joined to the next with a knot of
/// multiplicity five, where the two take the same node: the surface the kernel reads, written
/// exactly. A tensor product over spline rails (`nurbs/bspline-dome`, a hull lofted through its
/// waterlines) is written so to its rounding, where a net fitted across the rails' knots missed it
/// by 3e-6 mm. Held to the wall at each piece's middle within `EXACT` of the wall's size, else
/// none (and the wall is fitted). None for any other edge, or a spline run over part of its span.
fn family_own(w: &super::family::Sheet) -> Option<super::nurbs::Net> {
    use super::family::Run;
    let st = &w.stations;
    let first = w.nodes.first()?;
    let len = first.len();
    // along `u`: the degree, the knots over `[0, 1]`, where each pole's three numbers start in the
    // order `u` walks them, and the weights in that order
    let (du,uknots,at,weights) = match &w.run {
        Run::Line => (1,vec![0.,0.,1.,1.],vec![0,3],None),
        Run::Spline {degree,knots,weights} => {
            let (d,m) = (*degree,(len-2)/3);
            let (t0,t1) = (first[len-2],first[len-1]);
            if w.nodes.iter().any(|n| n[len-2] != t0 || n[len-1] != t1) { return None }
            let (a,b) = (knots[d],knots[knots.len()-1-d]);
            let near = |x: f64,y: f64| (x-y).abs() <= part::ROUNDED*(b-a).abs();
            let order: Vec<usize> = if near(t0,a) && near(t1,b) { (0..m).collect() }
                else if near(t0,b) && near(t1,a) { (0..m).rev().collect() } else { return None };
            let reversed = order.first() != Some(&0);
            let ks = if reversed { knots.iter().rev().map(|k| (b-k)/(b-a)).collect() }
                else { knots.iter().map(|k| (k-a)/(b-a)).collect() };
            let ws = weights.as_ref().map(|w| order.iter().map(|&i| w[i]).collect::<Vec<f64>>());
            (d,ks,order.iter().map(|&i| 3*i).collect::<Vec<usize>>(),ws)
        }
        _ => return None,
    };
    // along `s`: each piece's polynomial in its own `t = (s − middle) / half`, then in
    // `x = (t + 1) / 2` over the piece, then its Bernstein coefficients
    const C: [[f64;6];6] = [[1.,0.,0.,0.,0.,0.],[1.,1.,0.,0.,0.,0.],[1.,2.,1.,0.,0.,0.],
        [1.,3.,3.,1.,0.,0.],[1.,4.,6.,4.,1.,0.],[1.,5.,10.,10.,5.,1.]];
    let bernstein = |j: usize,q: usize| -> [f64;6] {
        let inv = st.inverse(j);
        let nodes = &w.nodes[6*j..6*j+6];
        let c: [f64;6] = std::array::from_fn(|k| (0..6).map(|i| inv[k][i]*nodes[i][q]).sum());
        // (2x − 1)ᵏ = Σₘ C(k, m) 2ᵐ (−1)ᵏ⁻ᵐ xᵐ
        let power: [f64;6] = std::array::from_fn(|m| (m..6).map(|k| {
            let sign = if (k-m)%2 == 0 { 1. } else { -1. };
            c[k]*C[k][m]*(1u32<<m) as f64*sign
        }).sum());
        std::array::from_fn(|i| (0..=i).map(|m| C[i][m]/C[5][m]*power[m]).sum())
    };
    let mut vknots = vec![st.spans[0][0];6];
    for sp in &st.spans[..st.spans.len()-1] { vknots.extend([sp[1];5]); }
    vknots.extend([st.spans[st.spans.len()-1][1];6]);
    let poles: Vec<Vec<V>> = at.iter().map(|&i| {
        let mut row: Vec<V> = Vec::with_capacity(5*st.spans.len()+1);
        for j in 0..st.spans.len() {
            let [x,y,z] = [0,1,2].map(|k| bernstein(j,i+k));
            for b in (if j == 0 { 0 } else { 1 })..6 { row.push([x[b],y[b],z[b]]); }
        }
        row
    }).collect();
    let rows = poles[0].len();
    let weights = weights.map(|ws| ws.iter().map(|&w| vec![w;rows]).collect());
    let net = super::nurbs::Net::of(du,5,uknots,vknots,poles,weights);
    // held to the wall at each piece's middle, along the edge
    let bar = super::family::EXACT*w.size().max(1.);
    for sp in &st.spans {
        let s = 0.5*(sp[0]+sp[1]);
        for k in 0..=8 {
            let u = k as f64/8.;
            if distance(net.d1(u,s).0,w.d1([u,s]).0) > bar { return None }
        }
    }
    Some(net)
}

/// **A face family's wall fitted piece by piece** of its stations (#993 stage 1): each piece's
/// numbers are a polynomial of the running number through its six stations, and two pieces meet
/// only in value, so where the wall turns at a joint no net smooth across it comes within `FIT`
/// (`lofts/pipe.sv`'s tube along a path of straight runs and arcs, 1.7e-2 mm at the fit's cap of
/// 512 rows). Each piece is fitted over its own stretch on one grid along the edge, and the nets
/// joined at its ends with a knot of the degree's multiplicity (the joint's row, the same points
/// interpolated the same way, is each net's end), the grid doubled each way it misses by more than
/// `FIT` (along the edge, or along the family: a tube's round wall needs its columns, never its
/// rows, which doubled alike wrote 7233 rows of 129 for a ball's ring along a spline ellipse, 381
/// MB) until every piece is within it or past 1024 columns and 64 rows a piece. With the most any
/// piece misses by.
fn family_pieces(w: &super::family::Sheet) -> Option<(super::nurbs::Net,f64)> {
    use super::nurbs::{fit_net_each,Net};
    let spans = &w.stations.spans;
    let (mut nu,mut nv) = (8,5);
    loop {
        let mut joined: Option<Net> = None;
        let (mut most_u,mut most_v) = (0f64,0f64);
        for (j,sp) in spans.iter().enumerate() {
            // (each piece from where the last one ended, so the joint is one number)
            let a = if j == 0 { sp[0] } else { spans[j-1][1] };
            let (mut net,eu,ev) = fit_net_each(&|u,v| w.d1([u,a+(sp[1]-a)*v]).0,3,5,nu,nv,f64::INFINITY)?;
            (most_u,most_v) = (most_u.max(eu),most_v.max(ev));
            for k in &mut net.vknots { *k = a+(sp[1]-a)**k; }
            net.forget();
            joined = Some(match joined {
                None => net,
                Some(mut all) => {
                    if all.du != net.du || all.dv != net.dv || all.uknots != net.uknots { return None }
                    let p = all.dv;
                    all.vknots.pop();
                    all.vknots.extend_from_slice(&net.vknots[p+1..]);
                    for (col,more) in all.poles.iter_mut().zip(&net.poles) { col.extend_from_slice(&more[1..]); }
                    all.forget();
                    all
                }
            });
        }
        let most = most_u.max(most_v);
        let (grow_u,grow_v) = (most_u > FIT && nu < 1024,most_v > FIT && nv < 64);
        if most <= FIT || !grow_u && !grow_v { return joined.map(|n| (n,most)) }
        if grow_u { nu = (2*nu).min(1024); }
        if grow_v { nv = (2*nv).min(64); }
    }
}

/// **A face STEP writes as a B-spline net** (`face_net`): a sheet as its own, a loft's or a family
/// wall's as the net fitted to it, and an affine image (STEP has no image of a surface) as its
/// preimage's exact net over the parameters the face reaches, its poles mapped. How the face's
/// parameters land on the net's: an angle at `nurbs::arc_parameter` over the turn it was built on,
/// anything else as it is (`plain` where both are).
#[derive(Clone)]
pub struct OnNet { pub net: Arc<super::nurbs::Net>,arcs: [Option<[f64;2]>;2],pub surface: Surface,
    /// How far the net stands off the face's own surface (millimetres): its fit's measured miss
    /// for a loft's or a family wall's, nought for an exact one.
    pub fit: f64 }

impl OnNet {
    /// The net's parameters of the face's `uv`, and their rates along the face's own.
    pub fn uv(&self,uv: super::geom::Uv) -> ([f64;2],[f64;2]) {
        let at = |k: usize| match self.arcs[k] { Some(span) => super::nurbs::arc_parameter(span,uv[k]),None => (uv[k],1.) };
        let ((s,ds),(t,dt)) = (at(0),at(1));
        ([s,t],[ds,dt])
    }
    /// Whether the net's parameters are the face's own.
    pub(crate) fn plain(&self) -> bool { self.arcs == [None,None] }
}

/// Face `fi`'s net where STEP writes it as one (`OnNet`), else none (an analytic surface or a swept
/// curve, written as itself); refused where a loft's or a family's net cannot be fitted, or an
/// affine image's preimage has no net (a revolution or an extrusion of anything but a spline).
/// **Face `fi`'s own net where it is a face family's wall over a line or a whole spline**
/// (`family_own`): the exact chart `face_net` gives it, and nothing fitted — `None` for any other
/// face, and for a wall only a fit would hold.
pub(crate) fn family_own_net(b: &Brep,fi: usize) -> Option<OnNet> {
    let Surface::Defined(g,d) = &b.faces()[fi].surface else { return None };
    let net = Arc::new(family_own(d.of::<super::family::Sheet>()?)?);
    Some(OnNet {surface:Surface::BSpline(*g,net.clone()),net,arcs:[None,None],fit:0.})
}

pub fn face_net(b: &Brep,fi: usize) -> Option<Result<OnNet,KernelError>> {
    use super::nurbs::{arc,Net};
    use std::f64::consts::FRAC_PI_2;
    let f = &b.faces()[fi];
    let net = |n: Result<(Net,f64),KernelError>,arcs: [Option<[f64;2]>;2],frame: Frame| n.map(|(n,fit)| {
        let net = Arc::new(n);
        OnNet {surface:Surface::BSpline(frame,net.clone()),net,arcs,fit}
    });
    let m = match &f.surface {
        // **a sheet's face written on its own stretch of the net** (#1013): the net cut to the face's
        // parameter box grown by a sixteenth (`Net::segment`, which keeps the parameters, so its
        // pcurves are the face's still): a surface of its own, a fraction of the net. Every face on
        // one sheet wrote the whole net: a swept sheet's is some 55 MB, and the crossed tori's
        // union was a 2.4 GB file no reader could measure. The faces on one net that share no edge
        // are written on one stretch of it (`face_nets`, which the writer reads): an edge between
        // two of them on two layers of it (a sheet's double curve) has a pcurve on each, and only
        // their surfaces tell a reader which is whose
        Surface::BSpline(g,n) => return Some(Ok(stretch(*g,n,stretch_box(b,fi)))),
        Surface::Defined(g,d) if let Some(n) = d.spline_net(EXACT) => return Some(net(n,[None,None],*g)),
        Surface::Defined(g,d) if let Some(bl) = d.of::<super::blend::Blend>() => return Some(net(blend_net(bl),[None,None],*g)),
        Surface::Defined(g,d) if let Some(w) = d.of::<super::family::Sheet>() => return Some(net(family_net(w),[None,None],*g)),
        Surface::Tube(g,..) => return Some(net(tube_net(&f.surface,stretch_box(b,fi)),[None,None],*g)),
        Surface::Affine(m) => m,
        _ => return None,
    };
    let [ur,vr] = super::boolean::parameters(b,fi,true);
    let mapped = |n: Net| super::affine::net_mapped(&n,&|p| m.map.point(p));
    let stretch = m.map.stretches().into_iter().fold(0.,f64::max);
    // each of a whole turn's poles `c` (`nurbs::arc` over the face's `u`) by each of a meridian's
    // `(ρ, z)` in the preimage's frame `g`, weights the products, poles carried by the map
    let turned = |g: &Frame,meridian: &[[f64;2]],mw: &[f64],vknots: Vec<f64>,dv: usize| -> Net {
        let round = arc(&Frame::WORLD,1.,ur);
        let wu = round.weights.as_ref().expect("an arc is rational");
        let poles = round.poles.iter().map(|c| meridian.iter().map(|&[rho,z]| m.map.point(g.at([rho*c[0],rho*c[1],z]))).collect()).collect();
        let weights = wu.iter().map(|&a| mw.iter().map(|&b| a*b).collect()).collect();
        Net::of(2,dv,round.knots.clone(),vknots,poles,Some(weights))
    };
    let built = match m.of {
        // a tube's circle of radius `r` about `big` out from the axis, over the face's `v` (a
        // sphere's, about none, held to its poles)
        Surface::Sphere(..) | Surface::Torus(..) => {
            let (g,big,r,span) = match m.of {
                Surface::Sphere(g,r) => (g,0.,r,[vr[0].max(-FRAC_PI_2),vr[1].min(FRAC_PI_2)]),
                Surface::Torus(g,big,r) => (g,big,r,vr),
                _ => unreachable!(),
            };
            let a = arc(&Frame::WORLD,1.,span);
            let mut meridian: Vec<[f64;2]> = a.poles.iter().map(|p| [big+r*p[0],r*p[1]]).collect();
            // a sphere's meridian ending at a pole ends on the axis, exactly: its row of the net one
            // point (`r cos(π/2)` is not nought), which a sheet's normal beside a pole is read by
            // (`enclose::pole_normal`). Here, not in `nurbs::arc`: the STEP reader's nets of a
            // revolution are read at their poles otherwise, and a row collapsed exactly there
            // turned a spheroid's cut face's bound to winding no period once
            // (`step_kinds::a_face_on_a_sheet_covering_its_points_twice_is_the_one_the_solid_needs`)
            if let Surface::Sphere(..) = m.of {
                let last = meridian.len()-1;
                for (k,end) in [(0,span[0]),(last,span[1])] {
                    if end.abs() == FRAC_PI_2 { meridian[k] = [0.,r*end.signum()]; }
                }
            }
            Ok((turned(&g,&meridian,a.weights.as_ref().expect("an arc is rational"),a.knots.clone(),2),[Some(ur),Some(span)],0.))
        }
        // a cone's generator over the face's `v` (a cylinder's, of no half-angle)
        Surface::Cylinder(..) | Surface::Cone(..) => {
            let (g,r,h) = match m.of { Surface::Cylinder(g,r) => (g,r,0.),Surface::Cone(g,r,h) => (g,r,h),_ => unreachable!() };
            let (s,c) = h.dsin_cos();
            let ends = vr.map(|v| [r+v*s,v*c]);
            Ok((turned(&g,&ends,&[1.,1.],vec![vr[0],vr[0],vr[1],vr[1]],1),[Some(ur),None],0.))
        }
        Surface::Revolution(g,ref c) => match &**c {
            Curve::BSpline(bs) => {
                let q: Vec<[f64;2]> = bs.poles.iter().map(|&p| { let l = g.local(p); [l[0],l[2]] }).collect();
                let w = bs.weights.clone().unwrap_or_else(|| vec![1.;q.len()]);
                Ok((turned(&g,&q,&w,bs.knots.clone(),bs.degree),[Some(ur),None],0.))
            }
            ref other => Err(KernelError::failed(format!("an affine image of a revolution of a {} has no net to write",other.kind()))),
        },
        Surface::Extrusion(g,ref c) => match &**c {
            Curve::BSpline(bs) => {
                let poles = bs.poles.iter().map(|&p| vr.iter().map(|&v| m.map.point(add(p,scale(g.z,v)))).collect()).collect();
                let weights = bs.weights.as_ref().map(|w| w.iter().map(|&w| vec![w,w]).collect());
                Ok((Net::of(bs.degree,1,bs.knots.clone(),vec![vr[0],vr[0],vr[1],vr[1]],poles,weights),[None,None],0.))
            }
            ref other => Err(KernelError::failed(format!("an affine image of an extrusion of a {} has no net to write",other.kind()))),
        },
        // (a fitted net's miss carried by the map's greatest stretch)
        Surface::Defined(_,ref d) if let Some(bl) = d.of::<super::blend::Blend>() => blend_net(bl).map(|(n,e)| (mapped(n),[None,None],e*stretch)),
        Surface::Defined(_,ref d) if let Some(w) = d.of::<super::family::Sheet>() => family_net(w).map(|(n,e)| (mapped(n),[None,None],e*stretch)),
        Surface::Tube(..) => tube_net(&m.of,Some([ur,vr])).map(|(n,e)| (mapped(n),[None,None],e*stretch)),
        ref other => Err(KernelError::failed(format!("an affine image of a {} has no net to write",other.kind()))),
    };
    Some(built.and_then(|(n,arcs,fit)| net(Ok((n,fit)),arcs,m.frame)))
}

/// A sheet face's stretch of its net: its parameters' box grown by a sixteenth
/// (`boolean::parameters`), none where that is no box.
pub(crate) fn stretch_box(b: &Brep,fi: usize) -> Option<[[f64;2];2]> {
    let [u,v] = super::boolean::parameters(b,fi,true);
    (u[1] > u[0] && v[1] > v[0]).then_some([u,v])
}

/// The net `n` on frame `g` written over the box `at` (`Net::segment`, which keeps the parameters,
/// so the faces' pcurves are still theirs), or whole where no box is given or it reaches past the
/// net both ways. A box reaching within a rounding of the domain's end (a part in 10⁹ of it)
/// reaches the end: a net fitted over the box its face was read to then, and read to again over
/// edges read anew, is cut no sliver of a span short of its end (#1034: the drill's flute, a knot
/// 1.5e-11 inside it).
pub(crate) fn stretch(g: Frame,n: &Arc<super::nurbs::Net>,at: Option<[[f64;2];2]>) -> OnNet {
    let [du,dv] = n.domain();
    let reach = |r: [f64;2],d: [f64;2]| {
        let slack = part::PART*(d[1]-d[0]);
        [if r[0] <= d[0]+slack { d[0] } else { r[0] },if r[1] >= d[1]-slack { d[1] } else { r[1] }]
    };
    let within = |r: [f64;2],d: [f64;2]| r[0] > d[0] || r[1] < d[1];
    match at.map(|[u,v]| [reach(u,du),reach(v,dv)]) {
        Some([u,v]) if within(u,du) || within(v,dv) => {
            let net = Arc::new(n.segment(u,v));
            OnNet {surface:Surface::BSpline(g,net.clone()),net,arcs:[None,None],fit:0.}
        }
        _ => OnNet {net:n.clone(),arcs:[None,None],surface:Surface::BSpline(g,n.clone()),fit:0.},
    }
}

/// How many poles a net's stretch over the box `at` holds (whole where none), counted by its knots.
pub(crate) fn stretch_poles(n: &super::nurbs::Net,at: Option<[[f64;2];2]>) -> usize {
    let count = |knots: &[f64],p: usize,[lo,hi]: [f64;2],[a,b]: [f64;2]| {
        let (lo,hi) = (lo.max(a),hi.min(b));
        knots.iter().filter(|&&k| k > lo && k < hi).count()+p+1
    };
    let [du,dv] = n.domain();
    match at {
        Some([u,v]) => count(&n.uknots,n.du,u,du)*count(&n.vknots,n.dv,v,dv),
        None => n.poles.len()*n.poles[0].len(),
    }
}

/// **`b` with each face on an affine image put on the image's exact net** (`fit::face_net`, the
/// net a file writes it as: a ball stretched, an ellipsoid, is one turn of a rational circle by a
/// rational meridian, its poles mapped).  An image's offset has no closed form and keeps no
/// parameters of its own (`Surface::has_normal_moved`), but a sheet's is read exactly by its signed
/// distance over the sheet's own parameters (`Surface::Offset`), its poles the net's collapsed rows
/// (`geom::offset_at_pole`, `enclose::pole_normal`) — so on its net the face is swept as a sheet's
/// is.  So is a face family's wall whose net is its own (`fit::family_own`: over a line or a whole
/// spline), which has no offset of its own read either — and a ball rolls on it as on a sheet
/// (`fillet`).  A net only fitted to its face (a blend's, any other family wall's, or an image of
/// either) is no exact chart and is left as it is.  Read once of `b` and kept in it.
pub fn on_nets(b: &Brep) -> Cow<'_,Brep> {
    // (read once of the boundary and kept in it: a body rounded run by run asks it of each)
    Cow::Borrowed(b.on_nets_kept(|| match put_on_nets(b) { Cow::Owned(o) => Some(o),Cow::Borrowed(_) => None }).unwrap_or(b))
}

/// `on_nets`, read.
fn put_on_nets(b: &Brep) -> Cow<'_,Brep> {
    let charted = |s: &Surface| match s {
        Surface::Affine(_) => true,
        Surface::Defined(_,d) => d.of::<crate::family::Sheet>().is_some(),
        _ => false,
    };
    if !b.faces().iter().any(|f| charted(&f.surface)) { return Cow::Borrowed(b) }
    let mut ed: Option<crate::topo::Editor> = None;
    // (each face's uses of each edge: a face put on its net changes none)
    let uses = b.uses();
    for fi in 0..b.faces().len() {
        let cur = ed.as_ref().map_or(b,|e| e.as_brep());
        let net = match &cur.faces()[fi].surface {
            Surface::Affine(_) => face_net(cur,fi).and_then(Result::ok),
            s if charted(s) => family_own_net(cur,fi),
            _ => None,
        };
        let Some(net) = net else { continue };
        if net.fit != 0. { continue }
        let Some((face,seams)) = on_net(cur,uses,fi,&net) else { continue };
        let o = ed.get_or_insert_with(|| b.clone().edit());
        o.set_face(FaceId::new(fi),face);
        for (e,curve,t) in seams {
            o.set_edge_curve(e,curve);
            o.set_edge_span(e,t);
            o.measure_edge_ends(e,0.);
        }
    }
    match ed { Some(e) => Cow::Owned(e.finish()),None => Cow::Borrowed(b) }
}

/// **Two operands of a Boolean, a face family's wall in either put on its own exact net where the
/// other has a B-spline sheet** (`on_nets`): a ball rolled on a wall rolls on its net, and the
/// round's side lies on it there, a sheet — which the arrangement reads as one surface with the
/// wall only once the wall is on the net too.  The net is the wall exactly, so nothing moves; each
/// operand with no such wall, or beside no sheet, is handed on as it is.
pub(crate) fn beside_sheets<'a,'b>(a: &'a Brep,b: &'b Brep) -> (Cow<'a,Brep>,Cow<'b,Brep>) {
    let sheets = |x: &Brep| x.faces().iter().any(|f| matches!(f.surface,Surface::BSpline(..)));
    let walls = |x: &Brep| x.faces().iter().any(|f| matches!(&f.surface,Surface::Defined(_,d) if d.of::<crate::family::Sheet>().is_some()));
    let a2 = if walls(a) && sheets(b) { on_nets(a) } else { Cow::Borrowed(a) };
    let b2 = if walls(b) && sheets(a) { on_nets(b) } else { Cow::Borrowed(b) };
    (a2,b2)
}

/// **Face `fi` of `b` put on its net `net`** (`on_nets`), and the seams it alone uses laid on the
/// net's own rows.  Each use's pcurve is its edge inverted onto the net between its ends'
/// parameters carried onto the net's (`OnNet::uv`, which is exact, so a seam's two uses keep
/// their own sides of a net closed round, which an inversion could not tell apart), and a
/// collapsed edge the line between its ends there, along the net's collapsed row.  An edge only
/// this face uses, each use a line along `v` at an end of the net's `u` (a ball's seam, from pole
/// to pole), is the net's row there over the stretch of `v` between its ends (`Net::row`, exact:
/// a rational meridian, the same at either end of a net closed round; reversed where the edge runs
/// against `v`), its parameter the net's,
/// so each use's pcurve is a line again — and its foot is known where the face is moved along its
/// normal (`parallel::Foot`), which an inverted pcurve's is not.  Its sense its outward normal's.
/// `None` where it has no outward normal inside it, or its area on the net is not its area on its
/// own surface.
fn on_net(b: &Brep,uses: &[Vec<crate::topo::EdgeUse>],fi: usize,net: &OnNet) -> Option<(Face,Vec<(EdgeId,EdgeCurve,[f64;2])>)> {
    let old = &b.faces()[fi];
    let mut face = old.clone();
    // each use's ends on the net, and whether its pcurve was a line
    let mut ends: BTreeMap<EdgeId,Vec<(Uv,Uv,bool)>> = BTreeMap::new();
    for (l,used) in face.loops.iter_mut().zip(&old.loops) {
        for (c,was) in l.iter_mut().zip(used) {
            let e = &b[was.edge];
            let [a,z] = e.t.map(|t| net.uv(was.pcurve.at(t,e,&old.surface,b.vertices())).0);
            c.pcurve = match e.curve { EdgeCurve::Degenerate => Pcurve::Line {a,b:z},_ => Pcurve::Inverse {a,b:z} };
            ends.entry(was.edge).or_default().push((a,z,matches!(was.pcurve,Pcurve::Line {..})));
        }
    }
    // the seams laid on the net's rows
    let [[u0,u1],_] = net.net.domain();
    let mut seams = Vec::new();
    for (&ei,at) in &ends {
        let e = &b[ei];
        if matches!(e.curve,EdgeCurve::Degenerate) || uses[ei.index()].iter().any(|u| u.face != FaceId::new(fi)) { continue }
        let (va,vb) = (at[0].0[1],at[0].1[1]);
        let iso = |&(a,z,line): &(Uv,Uv,bool)| line && a[0] == z[0] && (a[0] == u0 || a[0] == u1) && a[1] == va && z[1] == vb;
        if !(va != vb && at.iter().all(iso)) { continue }
        // the row run the edge's way: against `v`, reversed, its parameter `v₀ + v₁ − v`
        let row = net.net.row(if at[0].0[0] == u0 { 0 } else { net.net.poles.len()-1 });
        let ([v0,v1],back) = (row.domain(),va > vb);
        let (row,t) = if back { (row.reversed(),[v0+v1-va,v0+v1-vb]) } else { (row,[va,vb]) };
        let curve = EdgeCurve::Curve(Curve::BSpline(Arc::new(row)));
        seams.push((ei,curve,t));
        for c in face.loops.iter_mut().flatten().filter(|c| c.edge == ei) {
            let Pcurve::Inverse {a,b:z} = c.pcurve else { continue };
            c.pcurve = Pcurve::Line {a,b:z};
        }
    }
    face.surface = net.surface.clone();
    let mut laid = b.clone().edit();
    for (e,curve,t) in &seams {
        laid.set_edge_curve(*e,curve.clone());
        laid.set_edge_span(*e,*t);
        laid.measure_edge_ends(*e,0.);
    }
    let laid = laid.finish();
    Some((sensed(b,&laid,old,face,|uv| net.uv(uv).0)?,seams))
}

/// **`face`, `b`'s face `old` put on another surface, its sense set and its area held**: its sense
/// its outward normal's at a point inside it (`at` that point's parameters on the new surface,
/// from its own), and its area on the new surface, its edges `on`'s, its area on its own
/// (`recharted`, `on_net`). `None` where it has no outward normal there, or the areas differ.
pub(crate) fn sensed(b: &Brep,on: &Brep,old: &Face,mut face: Face,at: impl Fn(Uv) -> Uv) -> Option<Face> {
    let (_,[lo,hi]) = samples(b,old);
    let mid = [(lo[0]+hi[0])/2.,(lo[1]+hi[1])/2.];
    let out = old.outward(old.surface.point(mid))?;
    let n = face.surface.normal(at(mid))?;
    face.reversed = dot(n,out) < 0.;
    let (want,got) = (crate::props::area(b,old),crate::props::area(on,&face));
    ((want-got).abs() <= part::PART*want.max(f64::MIN_POSITIVE)).then_some(face)
}

/// Each use of an edge on face `f`, sampled in the face's parameters at nine points along it, and
/// the box of every sample.
pub(crate) fn samples(b: &Brep,f: &Face) -> (Vec<(EdgeId,Vec<Uv>)>,[Uv;2]) {
    let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
    let runs = f.loops.iter().flatten().map(|c| {
        let e = &b[c.edge];
        let run: Vec<Uv> = (0..=8).map(|k| c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,e,&f.surface,b.vertices())).collect();
        for uv in &run { for j in 0..2 { lo[j] = lo[j].min(uv[j]); hi[j] = hi[j].max(uv[j]); } }
        (c.edge,run)
    }).collect();
    (runs,[lo,hi])
}
