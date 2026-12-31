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
//!
//! **And across a sharp edge the face beyond turns back over** (benchy's well floor under the
//! hawse pipes' mouths): where the face beyond bends from the side's face toward where the ball
//! stands — a bore's wall out of the wall the ball rolls against, the material going on past the
//! edge — the ball over the stretch touches the edge itself, its lip: its centre on the other
//! side's offset, in the section square to the run, the ball's radius from the lip's curve, and its
//! contact the lip's point nearest it (`Overrun::against`). The contact lies on the side's own
//! surface, the lip being an edge of its face, so the side's strip runs on along it with no face
//! beyond; the canal meets that surface across the lip, not tangent, along that contact.
use super::*;

/// A stretch where a side's contact runs across a tangent seam beside the run: the side (`k`), the
/// seam (`seam`), the face beyond it (`into`) and its surface, which way that surface's signed
/// distance runs toward the ball (`side`), its offset by the ball's radius, and where along the
/// canal the contact crosses onto it and back (`at`, the canal's `u` in `[0, 1]`).
#[derive(Clone)]
pub(super) struct Overrun { pub k: usize,pub seam: usize,pub into: usize,pub surface: Surface,pub side: f64,pub offset: Surface,
    pub at: [f64;2] }

/// A stretch where a side's contact runs across a lip beside the run (`Lip::against`): the side
/// (`k`), the face beyond (`into`), the edges between the two, whose curve the ball touches, and
/// where along the canal the contact crosses them and back (`at`: 0 or 1 where it runs to that end).
pub(super) struct Lip { pub k: usize,pub into: usize,pub edges: Vec<LipEdge>,pub at: [f64;2] }

/// An edge beside the run, and at which of its ends (the lower parameter's, the upper's) its curve is
/// read on past it: where a face the run ends at cuts it off.
#[derive(Clone,Copy)]
pub(super) struct LipEdge { pub e: usize,on: [bool;2] }

/// What lies across the edges of a side's faces beside the run (`seams_beside`): the side (`k`),
/// the face (`f`), the edges between it and the face beyond (`g`) — one across a tangent seam,
/// every one between the two across sharp edges — and whether they are a tangent seam.
pub(super) struct Beside { pub k: usize,pub f: usize,pub edges: Vec<LipEdge>,pub g: usize,pub tangent: bool }

/// The two faces' outward normals along `e` one, read at its middle and both ends: a seam where
/// a face goes on tangent into another.
pub(super) fn seam(b: &Brep,e: usize,f: usize,g: usize) -> bool {
    let ed = &b.edges()[e];
    [0.,0.5,1.].iter().all(|&s| {
        let p = ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*s,b.vertices());
        let (n,m) = (unit(b.faces()[f].outward_gradient(p)),unit(b.faces()[g].outward_gradient(p)));
        1.-dot(n,m) <= 1e-6
    })
}

/// The edges of the faces of each side, not on the run, across which the face goes on into a face
/// of neither side nor of the run's ends (`ending`): across a tangent seam each edge alone, across
/// sharp edges every edge between the two faces together.
pub(super) fn seams_beside(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides_faces: &[Vec<usize>;2],chain: &[usize],
    ending: &[usize]) -> Vec<Beside> {
    let mut out: Vec<Beside> = Vec::new();
    // the vertices of the faces the run ends at: an edge ending at one is cut off there with the run
    let cut_at: std::collections::BTreeSet<usize> = ending.iter().flat_map(|&f| b.faces()[f].loops.iter().flatten())
        .flat_map(|c| b.edges()[c.edge.index()].v.map(|v| v.index())).collect();
    for k in 0..2 {
        for &f in &sides_faces[k] {
            for c in b.faces()[f].loops.iter().flatten() {
                let e = c.edge.index();
                if chain.contains(&e) || out.iter().any(|x| x.edges.iter().any(|l| l.e == e)) { continue }
                let [x,y] = uses[e].as_slice() else { continue };
                let g = if x.0 == f { y.0 } else { x.0 };
                if g == f || sides_faces.iter().any(|s| s.contains(&g)) || ending.contains(&g) { continue }
                if !matches!(b.edges()[e].curve,EdgeCurve::Curve(_)) { continue }
                let tangent = seam(b,e,f,g);
                // (a line's or a conic's: it is itself past its end, where a spline's ends)
                let runs = matches!(b.edges()[e].curve,EdgeCurve::Curve(Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..)));
                let e = LipEdge {e,on:b.edges()[e].v.map(|v| runs && cut_at.contains(&v.index()))};
                match out.iter_mut().find(|x| !tangent && !x.tangent && (x.k,x.f,x.g) == (k,f,g)) {
                    Some(x) => x.edges.push(e),
                    None => out.push(Beside {k,f,edges:vec![e],g,tangent}),
                }
            }
        }
    }
    out
}

/// **The point of `edges` (of `b`) nearest `p`**: each edge's curve's foot, held to the edge's
/// span — or on past an end it is cut off at with the run (`LipEdge`) — and the curve's tangent
/// there: none where the foot of every one falls off it, unless `held`.
fn foot(b: &Brep,edges: &[LipEdge],p: V,held: bool) -> Option<(V,V)> {
    edges.iter().filter_map(|&LipEdge {e,on}| {
        let ed = &b.edges()[e];
        let EdgeCurve::Curve(gc) = &ed.curve else { return None };
        let mut s = gc.inverse(p);
        if let Some(period) = gc.period() { s = around(s,ed.t[0],period); }
        if s < ed.t[0] || s > ed.t[1] {
            // (round a closed curve, past whichever end is nearer)
            if let Some(period) = gc.period() { if ed.t[0]-(s-period) < s-ed.t[1] { s -= period; } }
            if !on[usize::from(s > ed.t[1])] {
                if !held { return None }
                s = s.clamp(ed.t[0],ed.t[1]);
            }
        }
        Some((gc.point(s),gc.tangent(s)))
    }).min_by(|x,y| distance(x.0,p).total_cmp(&distance(y.0,p)))
}

/// **Where each side's contact runs across an edge beside the run** (`seams_beside`), the ball
/// along the canal `frame(u)` (its centre and the ways to its contacts, rolled on the sides' own
/// faces): the stretches where the contact stands past the edge — on the far side of the plane
/// through it square to the face there, from the section's corner — by more than rounding, each end
/// bisected to where it lies on that plane: across a tangent seam onto the face beyond, its normal
/// surface where the two balls are one (`Overrun`); across a sharp edge onto the edge (a `Lip`),
/// where the face beyond bends back from it toward the ball (`concave`: the round's) — the material
/// going on past it, a reflex edge to a ball inside the material and a convex one to a ball outside
/// — the ball there touching the side's face at the edge. A stretch running to an end of the canal
/// the run goes on from tangent into the next (`open`, a section cuts it there) runs to that end,
/// the next run's taking on there; and one across either may run to an end a face cuts off (`cut`), the
/// ball rolling on past it against the lip's curve run on, or on the face beyond a seam run on past
/// that end as the side's own is, the contact read against the seam's curve run on (a face a closed
/// form carries on past its edge: a sheet ends there). A stretch not built yet is none of
/// these, the run built as before and refused as it was — the ball larger than its face can hold,
/// where the face ends short of its touch: one running to any other end of the canal, one across a
/// lip from end to end, one leaving the edge's ends while across it, one on both sides at once, one
/// onto a face too tightly curved to hold the ball, and one across a sharp edge the face beyond
/// bends away from the ball at.
pub(super) fn overruns(b: &Brep,beside: &[Beside],frame: &dyn Fn(f64) -> (V,[V;2]),r: f64,tol: f64,open: [bool;2],
    cut: [bool;2],concave: bool) -> (Vec<Overrun>,Vec<Lip>) {
    let (mut out,mut lips): (Vec<Overrun>,Vec<Lip>) = (Vec::new(),Vec::new());
    for x in beside {
        let (k,f,g) = (x.k,x.f,x.g);
        // the contact at `u`, its foot on the edge and the way past it along the face: none where
        // that foot falls off the edge's ends or the contact stands a ball's width or more from it
        // (its foot on an edge run on past its end, only where it falls on none of them)
        let spans: Vec<LipEdge> = x.edges.iter().map(|l| LipEdge {on:[false;2],..*l}).collect();
        let surface = &b.faces()[g].surface;
        // where the stretch may run to an end of the canal, and past which end the edge is run on
        let carried = super::analytic(surface) && !matches!(surface,Surface::Defined(..));
        let past_cut = cut.map(|c| c && (!x.tangent || carried));
        let to = if x.tangent { [open[0] || past_cut[0],open[1] || past_cut[1]] } else { cut };
        let run_on = |u: f64| !x.tangent || past_cut[usize::from(u > 0.5)];
        let reading = |u: f64| -> Option<(V,V,V)> {
            let (c,w) = frame(u);
            let p = add(c,scale(w[k],r));
            let (q,tangent) = foot(b,&spans,p,false).or_else(|| if run_on(u) { foot(b,&x.edges,p,false) } else { None })?;
            if distance(p,q) >= r { return None }
            let way = unit(cross(b.faces()[f].surface.gradient(q),tangent));
            let corner = across(c,w,r);
            Some((p,q,if dot(way,sub(corner,q)) > 0. { scale(way,-1.) } else { way }))
        };
        // how far the contact at `u` stands past the edge
        let past = |u: f64| reading(u).map(|(p,q,way)| dot(sub(p,q),way));
        const N: usize = 256;
        let read: Vec<Option<(V,V,V)>> = (0..=N).map(|i| reading(i as f64/N as f64)).collect();
        let at: Vec<Option<f64>> = read.iter().map(|x| x.map(|(p,q,way)| dot(sub(p,q),way))).collect();
        let over = |i: usize| at[i].is_some_and(|d| d > 0.);
        // each stretch of samples past the edge, from its first to its last
        let mut stretches: Vec<[usize;2]> = Vec::new();
        for i in 0..=N {
            if !over(i) { continue }
            match stretches.last_mut() { Some(s) if s[1]+1 == i => s[1] = i, _ => stretches.push([i,i]) }
        }
        for [i,j] in stretches {
            let (start,end) = (i == 0,j == N);
            if (start && !to[0]) || (end && !to[1]) { continue }
            // (a lip from end to end: the face holds the ball nowhere, and is what is said to be too short)
            if !x.tangent && start && end { continue }
            // (an edge is run on past its end only from there to the end of the canal: elsewhere its
            // line may cross the run again, far from the edge, where nothing holds the ball; a lip's
            // stretch runs to that end too, where a contact may cross a seam between the two)
            let past_end = |i: usize| {
                let (c,w) = frame(i as f64/N as f64);
                foot(b,&spans,add(c,scale(w[k],r)),false).is_none()
            };
            let (first,last) = if x.tangent { (0,N) } else { (i,j) };
            let from = (first..=last).find(|&m| !past_end(m));
            let to_end = |m: usize| (first == 0 && from.is_none_or(|a| m < a)) || (last == N && (m..=last).all(past_end));
            if (x.tangent && from.is_none()) || (i..=j).any(|m| past_end(m) && !to_end(m)) { continue }
            if (!start && at[i-1].is_none()) || (!end && at[j+1].is_none()) { continue }
            if (i..=j).filter_map(|x| at[x]).fold(0.,f64::max) <= 10.*tol { continue }
            let cross_at = |a: usize,z: usize| crate::util::roots::bracketed_root(|u| past(u),a as f64/N as f64,at[a].unwrap_or(0.),
                z as f64/N as f64,at[z].unwrap_or(0.),1e-14);
            let span = [if start { 0. } else { cross_at(i-1,i) },if end { 1. } else { cross_at(j,j+1) }];
            let taken = out.iter().map(|o| (o.k,o.at)).chain(lips.iter().map(|l| (l.k,l.at)));
            if taken.into_iter().any(|(o,at)| o != k && at[0] < span[1] && span[0] < at[1]) { continue }
            if x.tangent {
                // the face beyond: its offset by the ball's radius, toward the ball — which way read
                // where the ball first stands past the seam, nearly `r` off it
                let side = if surface.implicit(frame(i as f64/N as f64).0) < 0. { -1. } else { 1. };
                let Some(Offset::Surface(offset)) = surface.parallel(side*r,tol) else { continue };
                out.push(Overrun {k,seam:x.edges[0].e,into:g,surface:surface.clone(),side,offset,at:span});
            } else {
                // a lip where, all along the stretch, the face beyond's outward normal at the foot
                // runs against the way past the edge — a reflex edge — for a ball inside the
                // material, and with it for one outside
                let bends = |x: &Option<(V,V,V)>| x.is_some_and(|(_,q,way)| {
                    let n = dot(unit(b.faces()[g].outward_gradient(q)),way);
                    if concave { n > 0.01 } else { n < -0.01 }
                });
                if !read[i..=j].iter().all(bends) { continue }
                lips.push(Lip {k,into:g,edges:if start || end { x.edges.clone() } else { spans.clone() },at:span});
            }
        }
    }
    out.sort_by(|x,y| x.at[0].total_cmp(&y.at[0]));
    (out,lips)
}

impl Overrun {
    /// Whether the canal's `u` lies on this stretch, strictly between its crossings, or on to an
    /// end of the canal it runs to.
    pub(super) fn holds(&self,u: f64) -> bool {
        (self.at[0] == 0. || self.at[0] < u) && (self.at[1] == 1. || u < self.at[1])
    }

    /// Whether the stretch runs to each end of the canal, crossing no seam there.
    pub(super) fn ends(&self) -> [bool;2] { [self.at[0] == 0.,self.at[1] == 1.] }

    /// The ball's centre near `c` and the ways to its contacts, on `meeting` — the face beyond's
    /// offset's with the other side's — its contact on the face beyond along that offset's gradient
    /// and on the other side's face the way `other` reads there.
    pub(super) fn frame(&self,meeting: &super::super::geom::Traced,c: V,other: &dyn Fn(V) -> V) -> (V,[V;2]) {
        let c = meeting.project(c);
        let mut w = [other(c);2];
        w[self.k] = scale(unit(self.offset.gradient(c)),-self.side);
        (c,w)
    }
}

impl Lip {
    /// Whether the canal's `u` lies on this stretch, strictly between its crossings, or on to an
    /// end of the canal it runs to.
    pub(super) fn holds(&self,u: f64) -> bool {
        (self.at[0] == 0. || self.at[0] < u) && (self.at[1] == 1. || u < self.at[1])
    }

    /// **The ball against the lip** (of `b`), on its stretch: from the ball `on` rolled on the sides'
    /// own faces, its centre `c0` and the ways to its contacts, along the section square to the run
    /// there (`along`) on the other side's offset (`offset`) toward the lip, to where it stands the
    /// ball's radius from the lip's curve — the centre `λ` on, its distance from the lip falling
    /// from over `r` at `c0` (the contact past the lip, the lip as near only from aside it) to
    /// nought on the side's surface, bracketed over `[0, 2r]` from `c0` on and bisected to
    /// rounding; the contact there the lip's point nearest it, and on the other side's face the way
    /// `other` reads.
    pub(super) fn against(&self,b: &Brep,offset: &Surface,on: (V,[V;2]),along: V,r: f64,other: &dyn Fn(V) -> V) -> (V,[V;2]) {
        let (c0,w0) = on;
        let plane = Surface::Plane(Frame::about(c0,along));
        let path = super::super::geom::Traced::new(offset.clone(),plane,Vec::new(),false);
        let d = crate::util::space::normalised(cross(along,offset.gradient(c0))).unwrap_or(w0[self.k]);
        let d = if dot(d,w0[self.k]) < 0. { scale(d,-1.) } else { d };
        let centre = |l: f64| if l == 0. { c0 } else { path.project(add(c0,scale(d,l))) };
        let off = |l: f64| { let c = centre(l); foot(b,&self.edges,c,true).map(|(q,_)| distance(q,c)-r) };
        const STEPS: usize = 16;
        let mut last = (0.,off(0.));
        let mut bracket = None;
        for i in 1..=STEPS {
            let l = 2.*r*i as f64/STEPS as f64;
            let next = (l,off(l));
            if let ((a,Some(fa)),(z,Some(fz))) = (last,next) {
                if fa >= 0. && fz < 0. { bracket = Some((a,fa,z,fz)); break }
            }
            last = next;
        }
        let Some((a,fa,z,fz)) = bracket else { return on };
        let l = crate::util::roots::bracketed_root(off,a,fa,z,fz,4.*f64::EPSILON*r);
        let c = centre(l);
        let Some((q,_)) = foot(b,&self.edges,c,true) else { return on };
        let mut w = [other(c);2];
        w[self.k] = unit(sub(q,c));
        (c,w)
    }
}

/// **What the piece knows of its canal's meeting with each face beyond a seam** (`canal_given`):
/// the contact over each stretch it runs on that face, the whole of their meeting — off those
/// stretches the ball stands on the side's own face, the face beyond bending away from it past the
/// seam. So the Boolean lays it with no march along a tangency so exact. (A lip's contact lies on
/// the side's own surface, given with it: no `Lip` here.)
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
