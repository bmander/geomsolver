//! **A trace on a sheet, proved** (#1034): what certifies a piece of a traced meeting where one of
//! its surfaces has no bound on how fast its normals turn in closed form (`curvature_bounded`: a
//! revolution, an extrusion, a blend, a family's wall, a net, a sheet's offset).
//!
//! Every surface encloses its point and partials over a box of its parameters, and that is enough.
//! The meeting of `A(u, v)` and `B(s, t)` near a piece is read in all four parameters `x`, cut by
//! the planes square to a unit `w` along the piece: `F_h(x) = (A − B, w · A − h) = 0`, four
//! equations in four unknowns for each height `h` between the piece's ends'. Over a box `X` about
//! the feet of both ends, the Krawczyk operator with every height at once,
//! `K = m − Y F_h(m) + (I − Y J(X)) (X − m)`, landing inside `X` proves that **each height has one
//! solution in `X` and one only**: the meeting there is one arc, running from the one end to the
//! other, its point within both surfaces' enclosures over the box and its normals within theirs
//! (`Arc`). `traced_piece` reads the rest of its certificate from them.
//!
//! **At a sheet's edge** the box reaches past what the sheet is defined over. The sheet is carried
//! on there by its middle partials `M`: `E(x) = S(x̄) + M (x − x̄)`, `x̄` the nearest parameters
//! within. Each coordinate of `x̄` moves no faster than `x`'s and the same way, so the slope of `E`
//! between any two points of the box is, column by column, between a value `S`'s partials take and
//! `M`'s, which is one of them: in `J` read over the box's part within, and the proof stands for
//! `E`. The arc it finds is the sheet's own where it stays within the edge — where its box does, or
//! where the parameter runs one way along it, from one end within to the other. (An end a hair past
//! the edge, `ON_EDGE`, is read from its foot on the edge, and how far it stands off it is in the
//! margin; carried on, a sheet's normals are its edge's.)
use crate::util::fmath::Det;
use super::{c3,dot3,sub3,Enclosed,Patch,I3,Iv};
use crate::geom::{curve_domain,Surface,Traced,Uv,V};
use crate::util::space::{distance,dot,norm};

/// How far past the hull of its ends' feet a box reaches, of the piece's length: what the meeting's
/// bow and the box's own overestimate must fit in.
const ROOM: f64 = 0.25;
/// How far off a sheet's point at its foot a trace's own may stand, of the size of its coordinates.
const ON: f64 = 1e-9;
/// The same where its foot is held at the sheet's edge: a march ends a hair past the edge (1.6e-8 at
/// a tolerance of 1e-9), on the sheet carried on, so that its end is read to have reached it.
const ON_EDGE: f64 = 1e-7;

/// A piece's one arc: both surfaces' points over the box it lies in, each one's unit normal at the
/// box's middle and how far from it any other in the box stands, and how far the arc's own ends may
/// stand off the points given.
pub(super) struct Arc { pub(super) at: I3,pub(super) normals: [(V,f64);2],pub(super) margin: f64 }

/// The stretch each parameter of a surface is read over, where it ends or comes round.
type Cell = [Option<[f64;2]>;2];

/// The parameters a surface is defined over, where they end or come round.
fn domain(s: &Surface) -> Cell {
    match s {
        Surface::Extrusion(_,c) => [curve_domain(c),None],
        Surface::Revolution(_,c) => [None,curve_domain(c)],
        Surface::BSpline(_,n) | Surface::Offset(_,n,_) => n.domain().map(Some),
        Surface::Defined(_,d) => d.domain().map(Some),
        Surface::Tube(_,c,_) => [curve_domain(c),None],
        Surface::Affine(m) => domain(&m.of),
        Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..) => [None,None],
    }
}

/// `s` enclosed over `bx`, the box held within `domain` where a parameter ends, and read in two
/// where it comes round; `None` where the enclosure is not a proved one.
fn patch(s: &Surface,domain: Cell,periods: [Option<f64>;2],bx: [[f64;2];2]) -> Option<Patch<2>> {
    let mut parts = vec![bx];
    for k in 0..2 {
        let Some([a,b]) = domain[k] else { continue };
        parts = parts.into_iter().flat_map(|p| {
            let with = |x: [f64;2]| { let mut q = p; q[k] = x; q };
            let [lo,hi] = p[k];
            match periods[k] {
                None => vec![with([lo.clamp(a,b),hi.clamp(a,b)])],
                Some(t) if hi-lo >= t => vec![with([a,b])],
                Some(t) => {
                    // (brought within a turn of the domain; the part past its end read a turn back)
                    let turns = ((lo-a)/t).floor()*t;
                    let (lo,hi) = (lo-turns,hi-turns);
                    if hi <= b { vec![with([lo.max(a),hi])] } else { vec![with([lo.clamp(a,b),b]),with([a,(hi-t).max(a)])] }
                }
            }
        }).collect();
    }
    let e = parts.into_iter().map(|p| s.enclose(p)).reduce(Patch::hull)?;
    (e.proved && e.bounded()).then_some(e)
}

/// **The parameters of `p` on `s`**, from the foot `near` of a point beside it: Gauss–Newton's from
/// there, held to the domain, and the surface's own inverse where that does not land on `p`; brought
/// to `near`'s turn. `None` where neither lands.
pub(super) fn foot(s: &Surface,p: V,near: Option<Uv>) -> Option<Uv> {
    let (domain,periods) = (domain(s),s.periods());
    let lands = |uv: Uv| {
        let edge = (0..2).any(|k| periods[k].is_none() && domain[k].is_some_and(|[a,b]| uv[k] <= a || uv[k] >= b));
        distance(s.point(uv),p) <= if edge { ON_EDGE } else { ON }*(1.+norm(p))
    };
    let newton = |mut uv: Uv| -> Option<Uv> {
        let mut best = (f64::INFINITY,uv);
        for _ in 0..12 {
            let (x,xu,xv) = s.d1(uv);
            let e = crate::util::space::sub(p,x);
            let gap = norm(e);
            if !(gap < best.0) { break }
            best = (gap,uv);
            let (a,b,c) = (dot(xu,xu),dot(xu,xv),dot(xv,xv));
            let det = a*c-b*b;
            if !(det > 0.) { break }
            let (f,g) = (dot(e,xu),dot(e,xv));
            uv = [uv[0]+(c*f-b*g)/det,uv[1]+(a*g-b*f)/det];
            for k in 0..2 { if let (Some([a,b]),None) = (domain[k],periods[k]) { uv[k] = uv[k].clamp(a,b) } }
        }
        lands(best.1).then_some(best.1)
    };
    let Some(near) = near else { return Some(s.inverse_cold(p)).filter(|&uv| lands(uv)) };
    newton(near).or_else(|| Some(s.inverse_near(p,near)).filter(|&uv| lands(uv))).map(|uv| {
        std::array::from_fn(|k| periods[k].map_or(uv[k],|t| uv[k]-t*((uv[k]-near[k])/t).round()))
    })
}

/// **The feet of a trace's points on both its surfaces**, each from the last one's (a parameter that
/// comes round runs on, never a turn back), none where a point has none.
pub(crate) fn charts(tr: &Traced,nodes: &[V]) -> Vec<[Option<Uv>;2]> {
    let mut last = [None;2];
    nodes.iter().enumerate().map(|(i,&p)| {
        let on: [Option<Uv>;2] = std::array::from_fn(|k| {
            let s = [&tr.a,&tr.b][k];
            // (a net's from the trace's own feet, on the layer the march was on)
            foot(s,p,last[k].or(tr.feet()[i][k]))
        });
        for k in 0..2 { last[k] = on[k].or(last[k]) }
        on
    }).collect()
}

/// **The one arc of the meeting of `a` and `b` between the heights of `ends` along `w`** (the
/// module's): `feet` the parameters of each end on `a` then `b`, `reach` how far past the ends'
/// heights it is asked for (and room given for). `None` where the box about the feet does not prove
/// it — the whole of both surfaces, or else each held to the side of its creases the piece is on
/// (`beside`).
pub(super) fn arc(on: [&Surface;2],ends: [V;2],feet: [[Uv;2];2],w: V,reach: f64) -> Option<Arc> {
    let whole = [domain(on[0]),domain(on[1])];
    arc_in(on,whole,ends,feet,w,reach).or_else(|| {
        let sides: [(Cell,[Uv;2]);2] = std::array::from_fn(|k| beside(on[k],whole[k],[feet[0][k],feet[1][k]]));
        let feet = std::array::from_fn(|i| std::array::from_fn(|k| sides[k].1[i]));
        let cells = [sides[0].0,sides[1].0];
        (cells != whole).then(|| arc_in(on,cells,ends,feet,w,reach))?
    })
}

/// **The side of a sheet's creases a piece between the feet `ends` is on** (`Surface::breaks`): a
/// piece that ends on a crease is on one side of it, where its box's room reaches both and holds two
/// sheets' normals. Held to that side and carried on past it, the sheet is what it is held to its
/// edge (the module's). Each stretch short of the crease by a rounding, so that no enclosure over it
/// reads the far side, and the feet brought within.
fn beside(s: &Surface,cell: Cell,mut ends: [Uv;2]) -> (Cell,[Uv;2]) {
    let mut out = cell;
    for k in 0..2 {
        if s.periods()[k].is_some() { continue }
        let Some([lo,hi]) = cell[k] else { continue };
        let middle = 0.5*(ends[0][k]+ends[1][k]);
        let hair = 1e-14*(1.+lo.abs().max(hi.abs()));
        let creases = s.breaks(k,[lo,hi]);
        let below = creases.iter().copied().filter(|&c| c <= middle).fold(lo,|m,c| m.max(c+hair));
        let above = creases.iter().copied().filter(|&c| c > middle).fold(hi,|m,c| m.min(c-hair));
        if !(below < above) { continue }
        out[k] = Some([below,above]);
        for e in &mut ends { e[k] = e[k].clamp(below,above) }
    }
    (out,ends)
}

/// `arc`, each surface read over its `cells`.
fn arc_in([a,b]: [&Surface;2],cells: [Cell;2],ends: [V;2],feet: [[Uv;2];2],w: V,reach: f64) -> Option<Arc> {
    let periods = [a.periods(),b.periods()];
    let patch = |k: usize,bx: [[f64;2];2]| patch([a,b][k],cells[k],periods[k],bx);
    let x: [[f64;4];2] = feet.map(|[p,q]| [p[0],p[1],q[0],q[1]]);
    let size = 1.+ends.iter().flatten().fold(0f64,|m,v| m.max(v.abs()));
    let on = |s: &Surface,uv: Uv,p: V| distance(s.point(uv),p);
    let off = (0..2).map(|i| on(a,feet[i][0],ends[i]).max(on(b,feet[i][1],ends[i]))).fold(0.,f64::max)+16.*f64::EPSILON*size;
    // (feet brought to a crease's side, no farther than an end stands past an edge)
    if !(off <= 4.*ON_EDGE*size) { return None }
    let m: [f64;4] = std::array::from_fn(|k| 0.5*(x[0][k]+x[1][k]));
    let ((_,au,av),(_,bu,bv)) = (a.d1([m[0],m[1]]),b.d1([m[2],m[3]]));
    // the room past the hull of the feet: a part of the piece's length for its bow, and what the
    // ends' own error and the heights past them move each parameter by, twice over (by the inverse:
    // where two parameters run nearly alike a small way in space is a long one in each)
    let rows: [[f64;4];4] = std::array::from_fn(|r| if r < 3 { [au[r],av[r],-bu[r],-bv[r]] } else { [dot(w,au),dot(w,av),0.,0.] });
    let y = crate::util::isolate::inverse::<4>(rows)?;
    let length = distance(ends[0],ends[1]);
    let value = |x: [f64;4],h: Iv| -> Option<[Iv;4]> {
        let (p,r) = (patch(0,[[x[0];2],[x[1];2]])?.at,patch(1,[[x[2];2],[x[3];2]])?.at);
        let d = sub3(p,r);
        Some([d[0],d[1],d[2],dot3(c3(w),p)-h])
    };
    let heights = ends.map(|p| dot3(c3(w),c3(p)));
    let middle = value(m,heights[0].hull(heights[1])+Iv::new(-reach,reach))?;
    // (and by the enclosures' own rounding at a point, a net's wider than its coordinates')
    let loose = off.max(middle[..3].iter().map(|v| v.hi()-v.lo()).fold(0.,f64::max));
    let pad: [f64;4] = std::array::from_fn(|k| ROOM*length/norm([au,av,bu,bv][k])
        +2.*(4.*loose*y[k].iter().map(|v| v.abs()).sum::<f64>()+reach*y[k][3].abs()));
    if !pad.iter().all(|p| p.is_finite() && *p > 0.) { return None }
    let bx: [[f64;2];4] = std::array::from_fn(|k| [x[0][k].min(x[1][k])-pad[k],x[0][k].max(x[1][k])+pad[k]]);
    let (pa,pb) = (patch(0,[bx[0],bx[1]])?,patch(1,[bx[2],bx[3]])?);
    // `J(X)`: the three rows of `A − B`, and `w · A`
    let columns: [I3;4] = [pa.d[0],pa.d[1],pb.d[0].map(|v| -v),pb.d[1].map(|v| -v)];
    let climb = [dot3(c3(w),pa.d[0]),dot3(c3(w),pa.d[1]),Iv::point(0.),Iv::point(0.)];
    let j = |r: usize,c: usize| if r < 3 { columns[c][r] } else { climb[c] };
    let y = crate::util::isolate::inverse::<4>(std::array::from_fn(|r| std::array::from_fn(|c| j(r,c).mid())))?;
    // `I − Y J(X)`, its norm in the box's own units, and `Y F` of a value
    let e: [[Iv;4];4] = std::array::from_fn(|r| std::array::from_fn(|c|
        (0..4).fold(Iv::point(if r == c { 1. } else { 0. }),|s,l| s-Iv::point(y[r][l])*j(l,c))));
    let q = (0..4).map(|r| (0..4).fold(Iv::point(0.),|s,c| s+Iv::point(e[r][c].mag()*pad[c])).hi()/pad[r]).fold(0.,f64::max)*(1.+1e-12);
    if !(q < 0.5) { return None }
    let applied = |f: [Iv;4]| -> [Iv;4] { std::array::from_fn(|r| (0..4).fold(Iv::point(0.),|s,l| s+Iv::point(y[r][l])*f[l])) };
    let step = applied(middle);
    let k: [Iv;4] = std::array::from_fn(|r| (0..4).fold(Iv::point(m[r])-step[r],|s,c| s+e[r][c]*(Iv::new(bx[c][0],bx[c][1])-Iv::point(m[c]))));
    if !(0..4).all(|r| k[r].lo() > bx[r][0] && k[r].hi() < bx[r][1]) { return None }
    // how fast each parameter climbs, `J z = (0, 0, 0, 1)`: `z` within `q / (1 − q)` of its last
    // column of `Y`, in the box's units
    let most = (0..4).map(|r| (y[r][3]/pad[r]).abs()).fold(0.,f64::max)*q/(1.-q);
    let domains = { let [[p,q],[r,s]] = cells; [p,q,r,s] };
    let periods = { let [[p,q],[r,s]] = periods; [p,q,r,s] };
    for r in 0..4 {
        let (Some([lo,hi]),None) = (domains[r],periods[r]) else { continue };
        if k[r].lo() >= lo && k[r].hi() <= hi { continue }
        // (a piece of no length is read by its normals alone, and the sheet carried on keeps its
        // edge's)
        if reach > 0. { continue }
        // past an edge: the parameter must run one way between two ends within
        let within = |v: f64| lo <= v && v <= hi;
        if !(within(x[0][r]) && within(x[1][r]) && y[r][3].abs() > most*pad[r]) { return None }
    }
    // how far each end's own solution stands off the foot given, and so off the point
    let mut margin = 0f64;
    for i in 0..2 {
        let s = applied(value(x[i],heights[i])?);
        let far = (0..4).map(|r| s[r].mag()/pad[r]).fold(0.,f64::max)/(1.-q);
        let span = pa.d.iter().zip(&pad).map(|(d,p)| norm(d.map(|v| v.mag()))*p*far).sum::<f64>();
        margin = margin.max(2.*span+off);
    }
    let normal = |p: &Patch<2>| -> Option<(V,f64)> {
        let n = super::cross3(p.d[0],p.d[1]);
        let mid = n.map(Iv::mid);
        let size = norm(mid);
        let far = norm(std::array::from_fn(|c| (n[c]-Iv::point(mid[c])).mag()));
        if !(far < size) { return None }
        // (every normal of the box within `asin(far / size)` of the middle's: the chord between)
        Some((crate::util::space::scale(mid,1./size),2.*(0.5*(far/size).dasin()).dsin()*(1.+1e-12)+4.*f64::EPSILON))
    };
    let at = super::meet3(pa.at,pb.at);
    Some(Arc {at,normals:[normal(&pa)?,normal(&pb)?],margin})
}
