//! **A sliver a B-rep holds** (#836): a face thinner than a bar somewhere, or an edge shorter than
//! it, found by the boundary — what one cut ending all but flush with another's face leaves where
//! the Booleans could not make the two one (`flush`), and what an export says beside its file.
use crate::util::part;
use super::boolean::overlap;
use super::enclose::{Enclosed,Patch};
use super::geom::{hull,Box3,Curve,V};
use super::topo::{Brep,Edge,EdgeCurve,EdgeId,Face,VertexId};
use crate::util::fmath::Det;
use crate::util::space::{closest_of_segments,distance,dot,lerp,norm,scale,sub};

/// What of a B-rep is thinner than a bar (`slivers`).
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Thin {
    /// A face thinner than the bar somewhere: two points of its boundary nearer each other than the
    /// bar, on edges that share no vertex, where the boundary between them runs far (`thinnest`) —
    /// a strip's two long sides, a wall's top within the bar of a floor it stands on, a hole within
    /// it of the rim.
    Face(usize),
    /// An edge shorter than the bar, of no face found so.
    Edge(usize),
}

/// **A sliver a B-rep holds** (#836): a face thinner than a bar somewhere or an edge shorter than
/// it, how thin or how short (mm), a point of it (midway across the face where it is thinnest, or
/// the edge's middle), the faces it is of — a face its own, an edge the faces using it — and the
/// faces beside it there: across the two edges a face is thinnest between, beside an edge's ends.
#[derive(Clone,Debug)]
pub struct Sliver { pub thin: Thin,pub size: f64,pub at: V,pub of: Vec<usize>,pub beside: Vec<usize> }

/// How far along its boundary a face's two near points must stand apart, in bars, for the face to
/// be thin between them rather than across an edge shorter than the bar (which is said as such).
const ROUND_BARS: f64 = 4.;

/// How many times their distance apart two near points must stand along the boundary between
/// them.
const ROUND_RATIO: f64 = 16.;

/// The part of the bar two curves' chords may stand off them, together, where the curves are read
/// off the chords (`Search::read`): what a face's thinness is known to where it is told from the bar.
const SAG: f64 = 1e-3;

/// **The slivers of `b` under `bar`** (mm), the thinnest first: each face thinner than it
/// somewhere (`thinnest`), then each edge shorter than it that no such face uses — what one cut
/// ending all but flush with another's face leaves (`flush::flushed` moves such an end onto the
/// face where it can), and what the B-rep holds wherever it stands, whether or not a writer's
/// arithmetic can tell its sides apart. A pole (a degenerate edge) is no sliver.
pub fn slivers(b: &Brep,bar: f64) -> Vec<Sliver> {
    let lines: Vec<Vec<Span>> = crate::util::par::indices(b.edges().len(),|e| spans(&b.edges()[e]));
    // the faces using each edge
    let users: Vec<Vec<usize>> = b.uses().iter().map(|u| { let mut f: Vec<usize> = u.iter().map(|x| x.face.index()).collect(); f.dedup(); f }).collect();
    // the faces using any of `edges`, but `but`
    let around = |edges: &mut dyn Iterator<Item=usize>,but: &[usize]| -> Vec<usize> {
        let mut out: Vec<usize> = edges.flat_map(|e| users[e].iter().copied()).filter(|f| !but.contains(f)).collect();
        out.sort();
        out.dedup();
        out
    };
    let thin: Vec<Option<(f64,V,[EdgeId;2])>> = crate::util::par::indices(b.faces().len(),|fi| thinnest(b,&b.faces()[fi],&lines,bar));
    let mut out: Vec<Sliver> = Vec::new();
    for (fi,x) in thin.iter().enumerate() {
        let &Some((across,at,edges)) = x else { continue };
        // beside it where it is thin: the faces across the two edges it is thin between
        out.push(Sliver {thin:Thin::Face(fi),size:across,at,of:vec![fi],beside:around(&mut edges.iter().map(|&e| e.index()),&[fi])});
    }
    for (ei,e) in b.edges().iter().enumerate() {
        if matches!(e.curve,EdgeCurve::Degenerate) || users[ei].is_empty() || users[ei].iter().any(|&fi| thin[fi].is_some()) { continue }
        // (no curve is shorter than its chords, so only one whose chords are is measured)
        if lines[ei].last().is_some_and(|x| x.s[1] >= bar) { continue }
        let long = length(e,&lines[ei]);
        if long >= bar { continue }
        let at = e.point(0.5*(e.t[0]+e.t[1]),b.vertices());
        let edges: Vec<usize> = users[ei].iter().flat_map(|&fi| b.faces()[fi].loops.iter().flatten().map(|c| c.edge.index())).collect();
        out.push(Sliver {thin:Thin::Edge(ei),size:long,at,of:users[ei].clone(),beside:around(&mut edges.into_iter(),&users[ei])});
    }
    // faces first, each kind the thinnest first
    out.sort_by(|p,q| matches!(p.thin,Thin::Edge(_)).cmp(&matches!(q.thin,Thin::Edge(_))).then(p.size.total_cmp(&q.size)));
    out
}

/// **Where face `f` is thinnest, under `bar`**: how far apart, the point midway and the edges they
/// are on, two points of its boundary nearer each other than `bar` — on two edges that share no
/// vertex, so not two sides of one corner (however sharp: a round's run-out meets its fill's cap
/// tangentially, and a seam cut in pieces passes its vertices twice), and on two loops (a hole
/// within the bar of the rim) or on one where the boundary between them, either way round, runs
/// more than `ROUND_BARS` bars and `ROUND_RATIO` times their distance; of pairs as near, the one
/// farthest apart along the boundary (a strip's middle). `None` where it is nowhere so thin.
///
/// **It is the curves that are read, not a drawing of them** (#1885): an edge's chords say where two
/// curves may come within the bar, each held to how far its curve stands off it (`off_chord`), and
/// there, and only there, they are halved until they lie on the curves to `SAG` of the bar
/// (`Search::read`); the least found is then followed down on the curves (`settled`). Read off
/// sixteen chords a turn, a 10 mm circle stood 0.19 mm inside itself.
fn thinnest(b: &Brep,f: &Face,lines: &[Vec<Span>],bar: f64) -> Option<(f64,V,[EdgeId;2])> {
    let mut runs: Vec<Run> = Vec::new();
    let mut perimeters: Vec<f64> = Vec::new();
    for (lp,l) in f.loops.iter().enumerate() {
        let mut s = 0.;
        for c in l {
            let e = &b.edges()[c.edge.index()];
            let EdgeCurve::Curve(curve) = &e.curve else { continue };
            let spans = &lines[c.edge.index()];
            let Some(last) = spans.last() else { continue };
            let long = last.s[1];
            let chunks: Vec<Box3> = spans.chunks(CHUNK).map(boxed).collect();
            runs.push(Run {lp,edge:c.edge,ends:e.v,curve,t:e.t,spans,
                along:if c.reversed { [s+long,-1.] } else { [s,1.] },bx:hull(chunks.iter().flat_map(|c| [c.0,c.1])),chunks});
            s += long;
        }
        perimeters.push(s);
    }
    let mut best: Option<Pair> = None;
    for (i,a) in runs.iter().enumerate() {
        for r in runs[i+1..].iter().filter(|r| !r.ends.iter().any(|v| a.ends.contains(v)) && overlap(&a.bx,&r.bx,bar)) {
            let mut search = Search {a,r,perimeter:(a.lp == r.lp).then(|| perimeters[a.lp]),bar,best:best.take()};
            for x in a.near(&r.bx,bar) {
                for y in r.near(&x.bx,bar) { search.read(x,y); }
            }
            best = search.best;
        }
    }
    best.map(|x| (x.d,x.at,x.edges))
}

/// How many of an edge's spans share a box.
const CHUNK: usize = 16;

/// A stretch of an edge's curve and its chord: its parameters, its ends, how far along the edge they
/// stand (by the chords), how far the curve stands off the chord (`off_chord`) and a box about it.
#[derive(Clone,Copy)]
struct Span { t: [f64;2],p: [V;2],s: [f64;2],sag: f64,bx: Box3 }

impl Span {
    fn new(c: &Curve,t: [f64;2],p: [V;2],s: [f64;2]) -> Span {
        let (sag,bx) = (off_chord(c,t,p),hull(p));
        Span {t,p,s,sag,bx:(bx.0.map(|x| x-sag),bx.1.map(|x| x+sag))}
    }
    fn long(&self) -> f64 { distance(self.p[0],self.p[1]) }
    /// Its two halves; none where its parameter has no number between its ends.
    fn halves(&self,c: &Curve) -> Option<[Span;2]> {
        let t = 0.5*(self.t[0]+self.t[1]);
        if t == self.t[0] || t == self.t[1] { return None }
        let (p,s) = (c.point(t),0.5*(self.s[0]+self.s[1]));
        Some([Span::new(c,[self.t[0],t],[self.p[0],p],[self.s[0],s]),Span::new(c,[t,self.t[1]],[p,self.p[1]],[s,self.s[1]])])
    }
}

/// The box of some spans.
fn boxed(spans: &[Span]) -> Box3 { hull(spans.iter().flat_map(|x| [x.bx.0,x.bx.1])) }

/// **How far `c` stands off its chord from `p[0]` to `p[1]` over `t`**, each of its points against the
/// chord's at the same part of the stretch. A line stands on it; an arc and an ellipse's (an arc's
/// image) stand off it by the arc's rise at the most; a spline by a quarter of the stretch times how
/// widely its rate, enclosed over the stretch, ranges, since what stands off leaves nought and comes
/// back to it at rates that range no wider. The rate of a trace, or of a curve its feature defines,
/// is enclosed by a proof too dear to ask of every stretch, so its sag is measured: twice what it is
/// at the middle, as `Curve::bounds` reads a trace's, and at the quarters too of a defined curve,
/// whose stretches are no more than an eighth of a turn (`spans`).
fn off_chord(c: &Curve,t: [f64;2],p: [V;2]) -> f64 {
    let arc = |r: f64| { let h = 0.5*(t[1]-t[0]).abs(); if h < std::f64::consts::FRAC_PI_2 { 2.*r*(0.5*h).dsin().dpowi(2) } else { 2.*r } };
    let off = |u: f64| distance(c.point(t[0]+u*(t[1]-t[0])),lerp(p[0],p[1],u));
    match c {
        Curve::Line {..} => return 0.,
        Curve::Circle(_,r) => return arc(*r),
        Curve::Ellipse(_,a,b) => return arc(a.abs().max(b.abs())),
        Curve::BSpline(_) => {
            let rate = c.enclose([t]).d[0];
            let off = 0.25*(t[1]-t[0]).abs()*norm(rate.map(|x| x.hi()-x.lo()));
            if off.is_finite() { return off }
        }
        Curve::Traced(_) => return 2.*off(0.5),
        _ => {}
    }
    2.*off(0.25).max(off(0.5)).max(off(0.75))
}

/// An edge as spans, between its curve's breaks, each stretch cut in sixteen (one a stretch where the
/// curve has many: a traced one's points), and in eighths of a turn where a curve that turns as it
/// runs has more of them (`Curve::turning`: a thread's edge, whose chord across whole turns its middle
/// may stand on); none of a pole. More than that tells only how soon a reading of them is done
/// (`Search::read` halves them where it matters).
fn spans(e: &Edge) -> Vec<Span> {
    let EdgeCurve::Curve(c) = &e.curve else { return Vec::new() };
    // (a trace's points held, not projected onto its surfaces again)
    let mut at = vec![(e.t[0],c.point(e.t[0]))];
    match c {
        Curve::Traced(tr) => at.extend(tr.points_within(e.t).into_iter().map(|(t,i)| (t,tr.pts[i]))),
        _ => at.extend(c.breaks(e.t).into_iter().filter(|&t| t > e.t[0] && t < e.t[1]).map(|t| (t,c.point(t)))),
    }
    at.push((e.t[1],c.point(e.t[1])));
    let cuts = if at.len() > 64 { 1 } else { 16 };
    let mut out: Vec<Span> = Vec::with_capacity((at.len()-1)*cuts);
    let mut s = 0.;
    for w in at.windows(2) {
        let turns = c.turning()*(w[1].0-w[0].0).abs()/std::f64::consts::FRAC_PI_4;
        let cuts = cuts.max(turns.ceil().min(65536.) as usize);
        let mut last = w[0];
        for k in 1..=cuts {
            let t = w[0].0+(w[1].0-w[0].0)*k as f64/cuts as f64;
            let next = if k == cuts { w[1] } else { (t,c.point(t)) };
            let to = s+distance(last.1,next.1);
            out.push(Span::new(c,[last.0,next.0],[last.1,next.1],[s,to]));
            (last,s) = (next,to);
        }
    }
    out
}

/// How long edge `e` is: its speed summed over its spans.
fn length(e: &Edge,spans: &[Span]) -> f64 {
    let EdgeCurve::Curve(c) = &e.curve else { return 0. };
    spans.iter().map(|x| {
        let (m,h) = (0.5*(x.t[0]+x.t[1]),0.5*(x.t[1]-x.t[0]));
        crate::util::quadrature::GAUSS8.iter().map(|&(at,w)| w*h.abs()*norm(c.tangent(m+h*at))).sum::<f64>()
    }).sum()
}

/// A use of an edge along its loop: its loop, its edge, that edge's ends, curve, parameters and spans,
/// where along the loop the edge starts and which way it runs there, its box and its chunks'.
struct Run<'a> { lp: usize,edge: EdgeId,ends: [VertexId;2],curve: &'a Curve,t: [f64;2],spans: &'a [Span],along: [f64;2],bx: Box3,chunks: Vec<Box3> }

impl Run<'_> {
    /// Its spans whose boxes come within `bar` of `bx`.
    fn near<'s>(&'s self,bx: &'s Box3,bar: f64) -> impl Iterator<Item = &'s Span> {
        self.spans.chunks(CHUNK).zip(&self.chunks).filter(move |(_,c)| overlap(bx,c,bar))
            .flat_map(|(x,_)| x).filter(move |x| overlap(bx,&x.bx,bar))
    }
    /// How far along its loop its edge's place `s` along itself stands.
    fn at(&self,s: f64) -> f64 { self.along[0]+self.along[1]*s }
}

/// What stands between a point of one curve and a point of another, over both their parameters, as
/// `nearest` reads a shape: how far it comes from nought is how far apart the two points are.
struct Between<'a>([&'a Curve;2]);

impl crate::nearest::Shape<2> for Between<'_> {
    fn at(&self,[s,t]: [f64;2]) -> (V,[V;2]) {
        let ((p,dp),(q,dq)) = (self.0[0].d1(s),self.0[1].d1(t));
        (sub(p,q),[dp,scale(dq,-1.)])
    }
    fn second(&self,[s,t]: [f64;2]) -> [[V;2];2] { [[self.0[0].d2(s).2,[0.;3]],[[0.;3],scale(self.0[1].d2(t).2,-1.)]] }
    fn over(&self,_: [[f64;2];2]) -> Patch<2> { Patch::ANY }
}

/// Two places of a face's boundary near each other: how far apart, how far along the boundary, the
/// point midway and the edges they are on.
struct Pair { d: f64,apart: f64,at: V,edges: [EdgeId;2] }

/// The search of two runs of a face for where they come nearest, under `bar`: `perimeter` their loop's
/// length where they are of one, `best` the thinnest found yet, of any two runs, and of those as thin
/// the farthest apart along the boundary (the middle of a strip, not its end).
struct Search<'a> { a: &'a Run<'a>,r: &'a Run<'a>,perimeter: Option<f64>,bar: f64,best: Option<Pair> }

impl Search<'_> {
    /// **Where the curves over two spans come nearest under the bar**: nowhere, where their chords
    /// stand farther apart than the bar (or than the thinnest found) and what the curves stand off
    /// them; else, the spans halved, the one farther off its chord first, until their chords lie on
    /// them to `SAG` of the bar, the curves' points where the chords are nearest. Where those stand too
    /// near along the boundary and others of the spans do not, the longer is halved on, to the bar.
    fn read(&mut self,x: &Span,y: &Span) {
        let [_,far] = self.apart(x.s,y.s);
        if !(far > ROUND_BARS*self.bar) { return }
        let [p,q] = closest_of_segments(x.p[0],x.p[1],y.p[0],y.p[1]);
        let off = x.sag+y.sag;
        let least = distance(p,q)-off;
        if !(least < self.bar) || self.best.as_ref().is_some_and(|b| least > b.d*(1.+part::FINE)) || far <= ROUND_RATIO*least { return }
        // (nor finer than the points' own rounding)
        if off > (SAG*self.bar).max(part::ROUNDED*norm(p)) && self.halved(x,y,x.sag >= y.sag) { return }
        let (u,v) = (part_of(p,x.p),part_of(q,y.p));
        let on = |u: f64,z: &Span| [z.t[0]+u*(z.t[1]-z.t[0]),z.s[0]+u*(z.s[1]-z.s[0])];
        let ([t,s],[w,z]) = (on(u,x),on(v,y));
        // (an end the point of its own the span holds: its curve's, or a trace's own)
        let place = |c: &Curve,u: f64,t: f64,z: &Span| if u == 0. { z.p[0] } else if u == 1. { z.p[1] } else { c.point(t) };
        let (p,q) = (place(self.a.curve,u,t,x),place(self.r.curve,v,w,y));
        let mut d = distance(p,q);
        if self.holds(d,s,z) {
            // (one that following it down could make the thinnest)
            if self.best.as_ref().is_some_and(|b| d-SAG*self.bar > b.d) { return }
            let mut found = ([s,z],[p,q]);
            let (to,pts) = self.settled([t,w]);
            let along = [(x,s,t,to[0]),(y,z,w,to[1])].map(|(x,s,from,to)| s+(to-from)*(x.s[1]-x.s[0])/(x.t[1]-x.t[0]));
            if self.holds(distance(pts[0],pts[1]),along[0],along[1]) { found = (along,pts); d = distance(pts[0],pts[1]); }
            let ([s,z],[p,q]) = found;
            let apart = self.apart([s,s],[z,z])[1];
            if self.best.as_ref().is_none_or(|b| d < b.d*(1.-part::FINE) || (d <= b.d*(1.+part::FINE) && apart > b.apart)) {
                self.best = Some(Pair {d,apart,at:lerp(p,q,0.5),edges:[self.a.edge,self.r.edge]});
            }
        } else if d < self.bar && x.long().max(y.long()) > self.bar { self.halved(x,y,x.long() >= y.long()); }
    }

    /// **Two places followed down to where the curves are nearest there**, by Newton's method on their
    /// distance in both parameters (`nearest::newton`), each kept on its edge, never farther off.
    fn settled(&self,t: [f64;2]) -> ([f64;2],[V;2]) {
        let between = Between([self.a.curve,self.r.curve]);
        let (t,_) = crate::nearest::newton(&between,[0.;3],t,[self.a.t,self.r.t].map(|[a,b]| [a.min(b),a.max(b)]));
        (t,[self.a.curve.point(t[0]),self.r.curve.point(t[1])])
    }

    /// The halves of the first or the second of two spans read against the other; whether it has any.
    fn halved(&mut self,x: &Span,y: &Span,first: bool) -> bool {
        let Some(halves) = (if first { x.halves(self.a.curve) } else { y.halves(self.r.curve) }) else { return false };
        for h in &halves { if first { self.read(h,y) } else { self.read(x,h) } }
        true
    }

    /// The least and the most two places stand apart along the boundary, either way round, each
    /// somewhere in a stretch of its edge; endless on two loops.
    fn apart(&self,x: [f64;2],y: [f64;2]) -> [f64;2] {
        let Some(round) = self.perimeter else { return [f64::INFINITY;2] };
        let (x,y) = (x.map(|s| self.a.at(s)),y.map(|s| self.r.at(s)));
        let (lo,hi) = (x[0].min(x[1])-y[0].max(y[1]),x[0].max(x[1])-y[0].min(y[1]));
        let least = lo.max(-hi).max(0.);
        let most = hi.max(-lo);
        [least.min(round-most),most.min(round-least)]
    }

    /// Whether two places `d` apart, `s` and `z` along their edges, make the face thin between them.
    fn holds(&self,d: f64,s: f64,z: f64) -> bool { d < self.bar && self.apart([s,s],[z,z])[1] > (ROUND_BARS*self.bar).max(ROUND_RATIO*d) }
}

/// How far along the chord `c` its point `p` is (0 to 1).
fn part_of(p: V,c: [V;2]) -> f64 {
    if p == c[0] { return 0. }
    if p == c[1] { return 1. }
    let d = sub(c[1],c[0]);
    (dot(sub(p,c[0]),d)/dot(d,d).max(part::NOUGHT)).clamp(0.,1.)
}
