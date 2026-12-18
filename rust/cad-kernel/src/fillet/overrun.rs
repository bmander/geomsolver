//! **A contact run off its face across a tangent seam** (#1161 item 1, brep-bench's benchy, its
//! gunwale's outer rim under the band): where a face of a side goes on tangent into another across
//! an edge beside the run — not from its vertex, as a smooth crease's side does (`smooth`) — and is
//! narrower than the ball's touch over a stretch (a ledge into a hole's rounded rim that comes near
//! the step), the ball there rolls on the face beyond: its centre on that face's offset, its contact
//! on it. It changes face where its contact on the side's own face crosses the seam's normal
//! surface — the faces' common normals along the seam — where the two balls are one, touching both
//! faces at the seam, the offsets meeting tangent there and the centre's path turning at no corner;
//! the canal is fitted in pieces broken there (`canal_fitted`'s breaks), the offsets' curvatures
//! differing across. The side's strip is cut along the seam between the two crossings, and the
//! stretch between the seam and the contact laid as a face on the face beyond (`build_open`).
use super::*;

/// A stretch where a side's contact runs across a tangent seam: the side (`k`), the seam (an edge
/// of the body), the face beyond it (`into`) and its surface, which way that surface's signed
/// distance runs toward the ball (`side`), its offset by the ball's radius, and where along the
/// canal the contact crosses the seam onto it and back (`at`, the canal's `u` in `[0, 1]`).
#[derive(Clone)]
pub(super) struct Overrun { pub k: usize,pub seam: usize,pub into: usize,pub surface: Surface,pub side: f64,pub offset: Surface,
    pub at: [f64;2] }

/// The two faces' outward normals along `e` one, read at its middle and both ends: a seam where
/// a face goes on tangent into another.
fn seam(b: &Brep,e: usize,f: usize,g: usize) -> bool {
    let ed = &b.edges()[e];
    [0.,0.5,1.].iter().all(|&s| {
        let p = ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*s,b.vertices());
        let (n,m) = (unit(b.faces()[f].outward_gradient(p)),unit(b.faces()[g].outward_gradient(p)));
        1.-dot(n,m) <= 1e-6
    })
}

/// The edges of the faces of each side, not on the run, across which the face goes on tangent into
/// a face of neither side nor of the run's ends (`ending`): `(side, face, edge, face beyond)`.
pub(super) fn seams_beside(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides_faces: &[Vec<usize>;2],chain: &[usize],
    ending: &[usize]) -> Vec<(usize,usize,usize,usize)> {
    let mut out = Vec::new();
    for k in 0..2 {
        for &f in &sides_faces[k] {
            for c in b.faces()[f].loops.iter().flatten() {
                let e = c.edge.index();
                if chain.contains(&e) || out.iter().any(|&(_,_,x,_)| x == e) { continue }
                let [x,y] = uses[e].as_slice() else { continue };
                let g = if x.0 == f { y.0 } else { x.0 };
                if g == f || sides_faces.iter().any(|s| s.contains(&g)) || ending.contains(&g) { continue }
                if !matches!(b.edges()[e].curve,EdgeCurve::Curve(_)) || !seam(b,e,f,g) { continue }
                out.push((k,f,e,g));
            }
        }
    }
    out
}

/// **Where each side's contact runs across a tangent seam beside the run** (`seams_beside`), the
/// ball along the canal `frame(u)` (its centre and the ways to its contacts, rolled on the sides'
/// own faces): the stretches where the contact stands past the seam's normal surface — on the far
/// side of the plane through the seam square to the face there, from the section's corner — by
/// more than rounding, each end bisected to where it lies on that surface. A stretch running to an
/// end of the canal the run goes on from tangent into the next (`open`, a section cuts it there)
/// runs to that end, the next run's taking on there. A stretch not built yet is none of these, the
/// run built as before and refused as it was — the ball larger than its face can hold, where the
/// face ends short of its touch: one running to any other end of the canal, one leaving the seam's
/// ends while across it, one on both sides at once, and one onto a face too tightly curved to hold
/// the ball.
pub(super) fn overruns(b: &Brep,beside: &[(usize,usize,usize,usize)],frame: &dyn Fn(f64) -> (V,[V;2]),r: f64,tol: f64,
    open: [bool;2]) -> Vec<Overrun> {
    let mut out: Vec<Overrun> = Vec::new();
    for &(k,f,e,g) in beside {
        let ed = &b.edges()[e];
        let EdgeCurve::Curve(gc) = &ed.curve else { continue };
        // how far the contact at `u` stands past the seam: none where its foot on the seam falls
        // off the edge's ends or the contact stands a ball's width or more from it
        let past = |u: f64| -> Option<f64> {
            let (c,w) = frame(u);
            let p = add(c,scale(w[k],r));
            let mut s = gc.inverse(p);
            if let Some(period) = gc.period() { s = around(s,ed.t[0],period); }
            if s < ed.t[0] || s > ed.t[1] { return None }
            let q = gc.point(s);
            if distance(p,q) >= r { return None }
            let way = unit(cross(b.faces()[f].surface.gradient(q),gc.tangent(s)));
            let corner = across(c,w,r);
            let way = if dot(way,sub(corner,q)) > 0. { scale(way,-1.) } else { way };
            Some(dot(sub(p,q),way))
        };
        const N: usize = 256;
        let at: Vec<Option<f64>> = (0..=N).map(|i| past(i as f64/N as f64)).collect();
        let over = |i: usize| at[i].is_some_and(|d| d > 0.);
        // each stretch of samples past the seam, from its first to its last
        let mut stretches: Vec<[usize;2]> = Vec::new();
        for i in 0..=N {
            if !over(i) { continue }
            match stretches.last_mut() { Some(s) if s[1]+1 == i => s[1] = i, _ => stretches.push([i,i]) }
        }
        // the face beyond: its offset by the ball's radius, toward the ball — which way read where
        // the ball first stands past the seam, nearly `r` off it
        let surface = &b.faces()[g].surface;
        for [i,j] in stretches {
            let (start,end) = (i == 0,j == N);
            if (start && !open[0]) || (end && !open[1]) { continue }
            if (!start && at[i-1].is_none()) || (!end && at[j+1].is_none()) { continue }
            if (i..=j).filter_map(|x| at[x]).fold(0.,f64::max) <= 10.*tol { continue }
            let cross_at = |a: usize,z: usize| crate::util::roots::bracketed_root(|u| past(u),a as f64/N as f64,at[a].unwrap_or(0.),
                z as f64/N as f64,at[z].unwrap_or(0.),1e-14);
            let span = [if start { 0. } else { cross_at(i-1,i) },if end { 1. } else { cross_at(j,j+1) }];
            if out.iter().any(|o| o.k != k && o.at[0] < span[1] && span[0] < o.at[1]) { continue }
            let side = if surface.implicit(frame(i as f64/N as f64).0) < 0. { -1. } else { 1. };
            let Some(Offset::Surface(offset)) = surface.parallel(side*r,tol) else { continue };
            out.push(Overrun {k,seam:e,into:g,surface:surface.clone(),side,offset,at:span});
        }
    }
    out.sort_by(|x,y| x.at[0].total_cmp(&y.at[0]));
    out
}

impl Overrun {
    /// Whether the canal's `u` lies on this stretch, strictly between its crossings, or on to an
    /// end of the canal it runs to.
    pub(super) fn holds(&self,u: f64) -> bool {
        (self.at[0] == 0. || self.at[0] < u) && (self.at[1] == 1. || u < self.at[1])
    }

    /// Whether the stretch runs to each end of the canal, crossing no seam there.
    pub(super) fn ends(&self) -> [bool;2] { [self.at[0] == 0.,self.at[1] == 1.] }

    /// The ball's centre near `c` and the ways to its contacts, on this stretch: on `meeting`, the
    /// face beyond's offset's with the other side's, its contact on the face beyond along that
    /// offset's gradient and on the other side's face the way `other` reads there.
    pub(super) fn frame(&self,meeting: &super::super::geom::Traced,c: V,other: &dyn Fn(V) -> V) -> (V,[V;2]) {
        let c = meeting.project(c);
        let mut w = [other(c);2];
        w[self.k] = scale(unit(self.offset.gradient(c)),-self.side);
        (c,w)
    }
}

/// **What the piece knows of its canal's meeting with each face beyond a seam** (`canal_given`):
/// the contact over each stretch it runs on that face, the whole of their meeting — off those
/// stretches the ball stands on the side's own face, the face beyond bending away from it past the
/// seam. So the Boolean lays it with no march along a tangency so exact.
pub(super) fn given(piece: &Brep,net: &Net,contacts: &[BSpline;2],over: &[Overrun]) -> Vec<super::super::topo::Given> {
    let Some(canal) = piece.faces().iter().map(|f| &f.surface)
        .find(|s| matches!(s,Surface::BSpline(_,n) if **n == *net)) else { return Vec::new() };
    let mut out: Vec<super::super::topo::Given> = Vec::new();
    for (i,o) in over.iter().enumerate() {
        if over[..i].iter().any(|p| p.k == o.k && p.into == o.into) { continue }
        let curves = over[i..].iter().filter(|p| p.k == o.k && p.into == o.into)
            .map(|p| Curve::BSpline(Arc::new(contacts[o.k].segment(p.at)))).collect();
        out.push(super::super::topo::Given {surfaces:[canal.clone(),o.surface.clone()],curves,touches:Vec::new()});
    }
    out
}
