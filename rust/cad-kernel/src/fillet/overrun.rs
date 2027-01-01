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
/// (`k`), its face that ends there (`on`) and the face beyond (`into`), the edges between the two, whose
/// curve the ball touches, and where along the canal the contact crosses them and back (`at`: 0 or 1
/// where it runs to that end).
pub(super) struct Lip { pub k: usize,pub on: usize,pub into: usize,pub edges: Vec<LipEdge>,pub at: [f64;2] }

/// A stretch of the canal (`at`) whose contact with side `k` runs along `curve`, from `t[0]` on it to `t[1]`
/// (`Lip::along`).
pub(super) struct Rest { pub k: usize,pub at: [f64;2],pub curve: Curve,pub t: [f64;2] }

/// An edge beside the run, and at which of its ends (the lower parameter's, the upper's) its curve is
/// read on past it: where a face the run ends at cuts it off.
#[derive(Clone,Copy)]
pub(super) struct LipEdge { pub e: usize,pub on: [bool;2] }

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

/// At which ends of edge `e` its curve is read on past it (`LipEdge`): a line's or a conic's (it is itself
/// past its end, where a spline's ends) at a vertex of a face of `ending`, which the run ends at.
pub(super) fn runs_on(b: &Brep,e: usize,ending: &[usize]) -> [bool;2] {
    let runs = matches!(b.edges()[e].curve,EdgeCurve::Curve(Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..)));
    b.edges()[e].v.map(|v| runs && ending.iter().any(|&f| b.faces()[f].loops.iter().flatten()
        .any(|c| b.edges()[c.edge.index()].v.contains(&v))))
}

/// The edges of the faces of each side, not on the run, across which the face goes on into a face
/// of neither side nor of the run's ends (`ending`): across a tangent seam each edge alone, across
/// sharp edges every edge between the two faces together.
pub(super) fn seams_beside(b: &Brep,uses: &[Vec<(usize,usize,usize)>],sides_faces: &[Vec<usize>;2],chain: &[usize],
    ending: &[usize]) -> Vec<Beside> {
    let mut out: Vec<Beside> = Vec::new();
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
                let e = LipEdge {e,on:runs_on(b,e,ending)};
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
/// there, and which of them: none where the foot of every one falls off it, unless `held`.
pub(super) fn foot(b: &Brep,edges: &[LipEdge],p: V,held: bool) -> Option<(usize,V,V)> {
    edges.iter().enumerate().filter_map(|(i,&LipEdge {e,on})| {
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
        Some((i,gc.point(s),gc.tangent(s)))
    }).min_by(|x,y| distance(x.1,p).total_cmp(&distance(y.1,p)))
}

/// The way out of face `f` across the one of `edges` that `q` is on, or on past: none where it bounds
/// the face twice.
fn way_out(b: &Brep,f: usize,edges: &[LipEdge],q: V) -> Option<V> {
    let on = |l: &&LipEdge| match &b.edges()[l.e].curve {
        EdgeCurve::Curve(c) => distance(c.point(c.inverse(q)),q),
        _ => f64::INFINITY,
    };
    let e = edges.iter().min_by(|x,y| on(x).total_cmp(&on(y)))?.e;
    way_in(b,e,q,f).map(|w| scale(w,-1.))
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
/// convex edge's lip from end to end (a fill's is built, #1931), one leaving the edge's ends while
/// across it, one on both sides at once (but a fill's against two lips), one onto a face too tightly
/// curved to hold the ball, and one across a sharp edge the face beyond bends away from the ball at.
///
/// **Of a fill's ball past an edge on both sides at once, each lip's stretch is where the ball the other
/// side's lip holds is past it** (#1957): held by a wall's edge the ball stands nearer the wall, and its
/// touch on the floor with it, which may come back within a ledge's edge that the ball on the faces' own
/// surfaces is past.  What is past both yet rests on the two (`Lip::between`). `held` is the ball at `u`
/// against a lip of this alone, where there is one.
#[allow(clippy::too_many_arguments)]
pub(super) fn overruns(b: &Brep,beside: &[Beside],frame: &dyn Fn(f64) -> (V,[V;2]),held: &dyn Fn(&Lip,f64) -> Option<(V,[V;2])>,
    r: f64,tol: f64,open: [bool;2],cut: [bool;2],concave: bool) -> (Vec<Overrun>,Vec<Lip>) {
    let (out,lips) = read_over(b,beside,frame,r,tol,open,cut,concave);
    let over = |x: &Lip,y: &Lip| x.k != y.k && x.at[0] < y.at[1] && y.at[0] < x.at[1];
    if !concave || !lips.iter().any(|x| lips.iter().any(|y| over(x,y))) { return (out,lips) }
    let lips = [0,1].into_iter().flat_map(|k| {
        let of: Vec<&Beside> = beside.iter().filter(|x| x.k == k && !x.tangent).collect();
        let on = |u: f64| lips.iter().find(|l| l.k != k && l.holds(u)).and_then(|l| held(l,u)).unwrap_or_else(|| frame(u));
        read_over(b,of,&on,r,tol,open,cut,concave).1
    }).collect();
    (out,lips)
}

/// `overruns` of one ball's canal, each side's stretches read by themselves.
#[allow(clippy::too_many_arguments)]
fn read_over<'x>(b: &Brep,beside: impl IntoIterator<Item=&'x Beside>,frame: &dyn Fn(f64) -> (V,[V;2]),r: f64,tol: f64,open: [bool;2],
    cut: [bool;2],concave: bool) -> (Vec<Overrun>,Vec<Lip>) {
    let (mut out,mut lips): (Vec<Overrun>,Vec<Lip>) = (Vec::new(),Vec::new());
    for x in beside {
        let (k,f,g) = (x.k,x.f,x.g);
        // the contact at `u`, its foot on the edge and the way past it along the face: none where
        // that foot falls off the edge's ends or the contact stands a ball's width or more from it —
        // for a fill's against a lip, as far as the contact is from the section's corner where that is
        // more: between faces at an acute angle the ball touches each farther up than its radius, and
        // an edge low on a leaning wall is farther than that down from the touch (#1957)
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
            let (_,q,tangent) = foot(b,&spans,p,false).or_else(|| if run_on(u) { foot(b,&x.edges,p,false) } else { None })?;
            let corner = across(c,w,r);
            let near = if concave && !x.tangent { r.max(distance(p,corner)) } else { r };
            if distance(p,q) >= near { return None }
            let way = unit(cross(b.faces()[f].surface.gradient(q),tangent));
            // (a fill's by the face itself, which lies on the left of its edge: a ball swinging off the
            // face's end round an edge that comes down there has its section's corner past the edge too)
            if concave && !x.tangent { return Some((p,q,way_out(b,f,&x.edges,q)?)) }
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
            // (a convex edge's lip from end to end: the face holds the ball nowhere, and is what is said
            // to be too short. A fill's is its run against that edge alone, #1931)
            if !x.tangent && start && end && !concave { continue }
            // (an edge is run on past its end only from there to the end of the canal: elsewhere its
            // line may cross the run again, far from the edge, where nothing holds the ball; a lip's
            // stretch runs to that end too, where a contact may cross a seam between the two)
            let past_end = |i: usize| {
                let (c,w) = frame(i as f64/N as f64);
                foot(b,&spans,add(c,scale(w[k],r)),false).is_none()
            };
            let (first,last) = if x.tangent { (0,N) } else { (i,j) };
            let from = (first..=last).find(|&m| !past_end(m));
            // (a fill's stretch against a lip may leave the edge's end and come back onto the face's surface
            // before the canal's: the wall is as high there as the ball touches it, and run on past the
            // run's end with its edge, #1957)
            let to_end = |m: usize| if concave && !x.tangent { (0..=m).all(past_end) || (m..=N).all(past_end) }
                else { (first == 0 && from.is_none_or(|a| m < a)) || (last == N && (m..=last).all(past_end)) };
            if (x.tangent && from.is_none()) || (i..=j).any(|m| past_end(m) && !to_end(m)) { continue }
            if (!start && at[i-1].is_none()) || (!end && at[j+1].is_none()) { continue }
            if (i..=j).filter_map(|x| at[x]).fold(0.,f64::max) <= 10.*tol { continue }
            let cross_at = |a: usize,z: usize| crate::util::roots::bracketed_root(|u| past(u),a as f64/N as f64,at[a].unwrap_or(0.),
                z as f64/N as f64,at[z].unwrap_or(0.),1e-14);
            let span = [if start { 0. } else { cross_at(i-1,i) },if end { 1. } else { cross_at(j,j+1) }];
            // (two edges holding a fill's ball at once, one on either side, are both read)
            let both = concave && !x.tangent;
            let taken = out.iter().map(|o| (o.k,o.at)).chain(lips.iter().filter(|_| !both).map(|l| (l.k,l.at)));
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
                let on = start || end || concave && (i..=j).any(past_end);
                lips.push(Lip {k,on:f,into:g,edges:if on { x.edges.clone() } else { spans.clone() },at:span});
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

/// **The lips that hold the ball all along a run whose every section is one** (#1931), carried
/// along a line or turned about an axis: `lips` a single one from end to end, or one on either side
/// (#1957), of edges each `along` the run (a line along the spine, a circle about the axis). The ball
/// against them at any station is the ball at every other. None where they are none, or hold it otherwise.
pub(super) fn throughout<'l>(b: &Brep,lips: &'l [Lip],along: &dyn Fn(&Curve) -> bool) -> Option<Vec<&'l Lip>> {
    let held = |l: &Lip| l.at == [0.,1.] && l.edges.iter().all(|x| matches!(&b.edges()[x.e].curve,EdgeCurve::Curve(c) if along(c)));
    let apart = match lips { [_] => true,[x,y] => x.k != y.k,_ => false };
    (apart && lips.iter().all(held)).then(|| lips.iter().collect())
}

/// **The ball against the lips `held`**, one on a side or one on either: `Lip::against`, or `Lip::between`
/// the two. `offsets` the sides' offsets by its radius, `other` the way it touches side `k` on its surface.
#[allow(clippy::too_many_arguments)]
pub(super) fn against(b: &Brep,held: &[&Lip],offsets: [&Surface;2],on: (V,[V;2]),along: V,r: f64,concave: bool,
    other: &dyn Fn(usize,V) -> V) -> Option<(V,[V;2])> {
    match held {
        [l] => l.against(b,offsets[1-l.k],on,along,r,concave,&|c| other(1-l.k,c)),
        [x,y] if x.k != y.k && concave => x.between(b,y,on.0,along,r),
        _ => None,
    }
}

impl Lip {
    /// Which of the lip's edges holds the point of it nearest `p` (`foot`).
    fn nearest(&self,b: &Brep,p: V) -> Option<usize> {
        foot(b,&self.edges,p,true).map(|(i,..)| i)
    }

    /// Where the ball about `c` touches the lip.
    pub(super) fn touch(&self,b: &Brep,c: V) -> Option<V> { foot(b,&self.edges,c,true).map(|(_,q,_)| q) }

    /// **Whether the ball rests on the lip alone** (#1931), not on the face beyond it: about `c`, held
    /// at `q`, it stands off that face where its centre lies no way from the edge over it — the way
    /// into the face from its edge, square to it. One that did would go into the material there.
    fn rests(&self,b: &Brep,c: V) -> bool {
        let Some((_,q,tangent)) = foot(b,&self.edges,c,true) else { return false };
        let [f,g] = [self.on,self.into].map(|f| unit(b.faces()[f].outward_gradient(q)));
        let into = cross(g,unit(tangent));
        let into = if dot(into,f) > 0. { scale(into,-1.) } else { into };
        dot(sub(c,q),into) <= 1e-9*distance(c,q)
    }

    /// Whether the side's face lies between the lip at `q` and the run, whose foot from there is `crease`:
    /// against the far rim of a hole's mouth a fill would hang across the mouth, no face behind it (#1931).
    pub(super) fn stands(&self,b: &Brep,q: V,crease: V) -> bool {
        way_out(b,self.on,&self.edges,q).is_some_and(|w| dot(sub(crease,q),w) < 0.)
    }

    /// **The ball `held` at the lip, its arc from where it leaves the side's surface** (`wall`, the
    /// way out of it toward the ball `out` times its gradient) (#1931): where the ball swings off the
    /// end of a wall, its centre little past the wall's plane, the arc from the lip to the other
    /// face's touch first goes back behind the wall, and comes out of its plane beside the lip; the
    /// fill's side of the plane runs to there. The ball, its contact on the lip put where the arc comes out, and
    /// whether that is off the lip; none where the whole arc lies behind.
    pub(super) fn out_of(&self,wall: &Surface,out: f64,held: (V,[V;2]),r: f64) -> Option<((V,[V;2]),bool)> {
        let (c,w) = held;
        let (e,z) = (w[self.k],w[1-self.k]);
        let Some(way) = crate::util::space::normalised(sub(z,scale(e,dot(e,z)))) else { return Some((held,false)) };
        let q = add(c,scale(e,r));
        if out*dot(unit(wall.gradient(q)),way) >= 0. { return Some((held,false)) }
        let turn = dot(e,z).clamp(-1.,1.).dacos();
        let at = |a: f64| add(scale(e,a.dcos()),scale(way,a.dsin()));
        let off = |a: f64| out*wall.implicit(add(c,scale(at(a),r)));
        if off(turn) <= 0. { return None }
        // on a plane the arc comes out at twice the angle whose tangent is the ratio of the two ways off
        // it; on any other, near there, bisected between a point of it behind the wall and one before
        let n = unit(wall.gradient(q));
        let guess = 2.*(dot(way,n)/dot(e,n)).datan2(1.);
        let angle = if matches!(wall,Surface::Plane(_)) { guess } else {
            let behind = (1..=40).map(|i| turn/(1u64<<i) as f64).find(|&a| off(a) < 0.);
            // (none as far as rounding reads: it is at the lip still)
            behind.map_or(0.,|lo| crate::util::roots::bracketed_root(|a| Some(off(a)),lo,off(lo),turn,off(turn),4.*f64::EPSILON))
        };
        let mut w = w;
        w[self.k] = at(angle);
        Some(((c,w),true))
    }

    /// **Where along the stretch `span` of the canal the ball changes what holds it** (#1931), `read` the
    /// ball there and whether its arc leaves the wall off the lip: from one of the lip's edges to the
    /// next, and where its arc first goes behind the wall, each bisected to rounding.
    pub(super) fn turns(&self,b: &Brep,read: &dyn Fn(f64) -> Option<(V,bool)>) -> Vec<f64> {
        const N: usize = 256;
        let of = |u: f64| read(u).map(|(c,off)| (self.nearest(b,c),off));
        let at = |i: usize| self.at[0]+(self.at[1]-self.at[0])*(i as f64+0.5)/N as f64;
        let mut out = Vec::new();
        let mut last = of(at(0));
        for i in 1..N {
            let next = of(at(i));
            if next != last {
                let (mut lo,mut hi) = (at(i-1),at(i));
                for _ in 0..60 { let m = 0.5*(lo+hi); if of(m) == last { lo = m } else { hi = m } }
                out.push(0.5*(lo+hi));
            }
            last = next;
        }
        out
    }

    /// **The stretches of the canal whose contact runs along one of the lip's edges** (#1931), `read` the ball
    /// at each `u` and whether its arc leaves the wall off the lip, `turns` where that changes: each the
    /// edge's own line or conic, and where on it its ends are. The piece is bounded by that curve there, not
    /// by the net's fit of it, which weaves about the body's edge within its rounding and would be cut from
    /// it at every crossing. `contact` is where the ball touches the side. None where the ball turns about an
    /// edge's end, its contact standing still.
    pub(super) fn along(&self,b: &Brep,turns: &[f64],read: &dyn Fn(f64) -> Option<(V,bool)>,
        contact: &dyn Fn(f64) -> V) -> Vec<Rest> {
        let mut us = vec![self.at[0]];
        us.extend(turns);
        us.push(self.at[1]);
        us.windows(2).filter_map(|w| {
            let (c,off) = read(0.5*(w[0]+w[1]))?;
            if off { return None }
            let x = self.edges[self.nearest(b,c)?];
            let EdgeCurve::Curve(curve) = &b.edges()[x.e].curve else { return None };
            if !matches!(curve,Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..)) { return None }
            let at = |u: f64| curve.inverse(contact(u));
            let mid = at(0.5*(w[0]+w[1]));
            let near = |t: f64| curve.period().map_or(t,|p| t-((t-mid)/p).round()*p);
            let (a,z) = (near(at(w[0])),near(at(w[1])));
            let moves = |s: f64,t: f64| distance(curve.point(s),curve.point(t)) > 1e-6*distance(curve.point(mid),c);
            (moves(a,mid) && moves(mid,z) && (a < mid) == (mid < z))
                .then(|| Rest {k:self.k,at:[w[0],w[1]],curve:curve.clone(),t:[a,z]})
        }).collect()
    }

    /// Whether the canal's `u` lies on this stretch, strictly between its crossings, or on to an
    /// end of the canal it runs to.
    pub(super) fn holds(&self,u: f64) -> bool {
        (self.at[0] == 0. || self.at[0] < u) && (self.at[1] == 1. || u < self.at[1])
    }

    /// Whether the stretch runs to end `j` of the canal.
    pub(super) fn runs_to(&self,j: usize) -> bool { self.at[j] == [0.,1.][j] }

    /// **The ball against the lip** (of `b`), on its stretch: from the ball `on` rolled on the sides'
    /// own faces, its centre `c0` and the ways to its contacts, along the section square to the run
    /// there (`along`) on the other side's offset (`offset`) toward the lip, to where it stands the
    /// ball's radius from the lip's curve — the centre `λ` on, its distance from the lip falling
    /// from over `r` at `c0` (the contact past the lip, the lip as near only from aside it) to
    /// nought on the side's surface, bracketed over `[0, 2r]` from `c0` on and bisected to
    /// rounding; the contact there the lip's point nearest it, and on the other side's face the way
    /// `other` reads. None where no ball there touches the two, or a fill's would go into the face
    /// beyond the lip (`rests`).
    pub(super) fn against(&self,b: &Brep,offset: &Surface,on: (V,[V;2]),along: V,r: f64,concave: bool,other: &dyn Fn(V) -> V)
        -> Option<(V,[V;2])> {
        let (c0,w0) = on;
        let plane = Surface::Plane(Frame::about(c0,along));
        let path = super::super::geom::Traced::new(offset.clone(),plane,Vec::new(),false);
        let d = crate::util::space::normalised(cross(along,offset.gradient(c0))).unwrap_or(w0[self.k]);
        let d = if dot(d,w0[self.k]) < 0. { scale(d,-1.) } else { d };
        let centre = |l: f64| if l == 0. { c0 } else { path.project(add(c0,scale(d,l))) };
        let off = |l: f64| { let c = centre(l); foot(b,&self.edges,c,true).map(|(_,q,_)| distance(q,c)-r) };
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
        let (a,fa,z,fz) = bracket?;
        let l = crate::util::roots::bracketed_root(off,a,fa,z,fz,4.*f64::EPSILON*r);
        let c = centre(l);
        let (_,q,_) = foot(b,&self.edges,c,true)?;
        if concave && !self.rests(b,c) { return None }
        let mut w = [other(c);2];
        w[self.k] = unit(sub(q,c));
        Some((c,w))
    }

    /// **The ball against this lip and the `other` side's at once** (#1957), resting on two edges and no
    /// face: in the section square to the run (`along`) through `c0`, the centre of the ball on the sides'
    /// own surfaces, past both edges, the centre `r` from each edge's curve, by Newton's steps from there.
    /// None where no ball is that near both, or it would go into a face beyond either (`rests`).
    fn between(&self,b: &Brep,other: &Lip,c0: V,along: V,r: f64) -> Option<(V,[V;2])> {
        let along = unit(along);
        let feet = |c: V| -> Option<[V;2]> { Some([foot(b,&self.edges,c,true)?.1,foot(b,&other.edges,c,true)?.1]) };
        let mut c = c0;
        for _ in 0..64 {
            let d = feet(c)?.map(|q| sub(c,q));
            let step = super::super::ssi::solve3([unit(d[0]),unit(d[1]),along],[r-norm(d[0]),r-norm(d[1]),dot(sub(c0,c),along)]);
            if !step.iter().all(|x| x.is_finite()) || norm(step) > 4.*r { return None }
            c = add(c,step);
            if norm(step) <= 8.*f64::EPSILON*(r+norm(c)) { break }
        }
        let q = feet(c)?;
        if q.iter().any(|&q| (distance(q,c)-r).abs() > 1e-9*r) || !self.rests(b,c) || !other.rests(b,c) { return None }
        let mut w = [V::default();2];
        w[self.k] = unit(sub(q[0],c));
        w[other.k] = unit(sub(q[1],c));
        Some((c,w))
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

/// The contact `c` with side `k` cut at each end of a stretch along an edge that holds the ball (`rests`).
pub(super) fn parted(c: &Curve,k: usize,rests: &[Rest]) -> Vec<Curve> {
    let Curve::BSpline(n) = c else { return vec![c.clone()] };
    let [a,z] = n.domain();
    let mut at: Vec<f64> = rests.iter().filter(|x| x.k == k).flat_map(|x| x.at).filter(|&u| u > a && u < z).collect();
    if at.is_empty() { return vec![c.clone()] }
    at.extend([a,z]);
    at.sort_by(f64::total_cmp);
    at.dedup();
    at.windows(2).map(|w| Curve::BSpline(Arc::new(n.segment([w[0],w[1]])))).collect()
}
