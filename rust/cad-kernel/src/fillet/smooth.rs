//! **A ball rolled on across the seams where its faces go on tangent** (#1065's item 2): where a
//! run's two faces each go on tangent into another at its end (a drafted wall into its round of a
//! top edge), the crease runs on between the faces going on, and the ball rolls on with it. Its
//! contact with a side changes face where it crosses that side's seam, and that is in another
//! section than the one through the crease's vertex wherever the walls lean: so the run is no
//! pieces each between two faces, cut off and joined at the vertex's section (`seam_aligned`
//! refuses that), but one piece along the whole smooth crease. Its canal is fitted over the ball's
//! stretches, one per pair of faces it touches, each on the meeting of their offsets, joined at the
//! sections where a contact crosses a seam (a knot of the net's degree there, `canal_fitted`'s
//! breaks); each strip is cut by the side's seams, each seam from the crease's vertex it starts at
//! to where the contact crosses it, into a face on each face of the side.
//!
//! Built where the crease comes to nothing at an end, its two sides turning tangent to one
//! another there (a cross's inside corner between its bars' rounds of their top edges, thinning to
//! nothing at the top face): the canal closes on a point there, its arc of no turn. Where a face
//! meets the crease at an angle at an end (#1154 item 2a), the ball rolls on past the vertex as
//! `roll` carries a run on, the canal is capped in its section there and the crease carried on to
//! the cap along the two faces' meeting, and the piece is cut off as `roll` cuts one (`end_at`,
//! `trimmed`). And where the crease closes round a loop (#1154 item 2b: a slanted block's rim,
//! across every corner), the ball rolls round from the middle of its least edge back to there, the
//! canal seamed at that section, a side of one face a ring between the crease and the contact.
use crate::KernelError;
use super::*;
use crate::util::space::polyline_length;

mod apart;
mod thin;
pub(super) use apart::{elsewhere,turned_back};

/// A link of the smooth crease: an edge of the body, its face on each side, and whether it is
/// walked from its second vertex to its first.
#[derive(Clone,Copy,Debug)]
struct Link { edge: usize,faces: [usize;2],back: bool }

/// Where a side's contact changes face: the crease's vertex the seam starts at, the seam (an edge
/// of the body) and the face it goes on into.
#[derive(Clone,Copy,Debug)]
struct Change { vertex: u32,seam: usize,into: usize }

/// A stretch of the ball's centre: the faces it touches, their offsets' meeting, the spine curve it
/// runs along and the curve's parameters at its ends.
struct Stretch { faces: [usize;2],onto: super::super::geom::Traced,curve: Curve,t: [f64;2],guide: Option<BSpline> }

impl Stretch {
    /// The ball's centre at `s` in `[0, 1]` along the stretch: on a closed form, at its own
    /// parameter; on a traced meeting, a smooth guide's point projected back onto the meeting.
    fn centre(&self,s: f64) -> V {
        let s = s.clamp(0.,1.);
        match &self.guide {
            Some(g) => self.onto.project(g.point(s)),
            None => self.curve.point(self.t[0]+(self.t[1]-self.t[0])*s),
        }
    }
}

/// The two faces' outward normals at `p` one: `1 - n·m` within a millionth, a seam's normals read
/// where its faces meet tangent.
fn tangent_at(b: &Brep,f: usize,g: usize,p: V) -> bool {
    let (n,m) = (unit(b.faces()[f].outward_gradient(p)),unit(b.faces()[g].outward_gradient(p)));
    1.-dot(n,m) <= 1e-6
}

/// **The smooth crease a run is one stretch of** (`roll_on`): the run walked on across each vertex
/// where both its faces go on tangent into others, to where its two sides turn tangent to one
/// another at both ends; in order from its end of the lesser vertex, its side of the lesser face
/// first, whichever run of it is asked; where each side changes face, and each side's faces in turn.
/// Or, at an end, to where a face meets it at an angle and cuts it off there (`cut`, #1154 item
/// 2a); or on round a loop that closes back onto the run asked (`closed`, #1154 item 2b: no ends,
/// walked from the least of its edges, so every run of it rolls the one canal). Refused where the
/// crease branches or goes on across no seam — but, `bare`, a crease cut off at both its ends
/// (`rolls_cut`).
#[derive(Clone)]
pub(super) struct Crease { links: Vec<Link>,ends: [u32;2],cut: [bool;2],closed: bool,changes: [Vec<Change>;2],side_faces: [Vec<usize>;2],
    alike: [Vec<usize>;2] }

impl Crease {
    /// Whether the crease is cut off by a face at an end or closes round a loop (#1154 item 2):
    /// built by `roll` and by the lowering's runs (`roll_whole`), and by `roll` only where `roll_on`
    /// builds it — a run it refuses is left to the run's own construction, as before.
    pub(super) fn whole(&self) -> bool { self.closed || self.cut.iter().any(|&c| c) }
}

/// The vertex link `l` is walked to (`last`) or from.
fn end_of(b: &Brep,l: &Link,last: bool) -> u32 { let v = b.edges()[l.edge].v; if l.back == last { v[0].raw() } else { v[1].raw() } }

fn crease(b: &Brep,m: &Meeting,tol: f64,bare: bool) -> Result<Crease,KernelError> {
    let names = &m.names;
    if m.stops.len() != 2 {
        return Err(KernelError::failed(format!("the fillet of {names} runs on across a seam round a loop that closes, which is not built yet")))
    }
    // which side a face of the run's own is on
    let side_of = |f: usize| (0..2).find(|&k| m.sides_faces[k].contains(&f));
    // **the run in order**, from its first stop to its second, each edge with its two faces
    let mut links: Vec<Link> = Vec::new();
    let mut tip = VertexId(m.stops[0]);
    let mut left = m.chain.clone();
    while let Some(i) = left.iter().position(|&e| b.edges()[e].v.contains(&tip)) {
        let e = left.remove(i);
        let ed = &b.edges()[e];
        let back = ed.v[1] == tip && ed.v[0] != tip;
        let [x,y] = [m.uses[e][0].0,m.uses[e][1].0];
        let faces = if side_of(x) == Some(0) { [x,y] } else { [y,x] };
        links.push(Link {edge:e,faces,back});
        tip = ed.v[usize::from(!back)];
    }
    // **on across each end**: at its vertex, the crease goes on along the one edge whose faces go
    // on tangent from each side (a side's own face where its seam does not start there), and ends
    // where the two sides turn tangent to one another
    let mut ends: [u32;2] = [0,0];
    let mut cut = [false,false];
    let mut closed = false;
    for forward in [true,false] {
        if closed { break }
        loop {
            let last = if forward { *links.last().unwrap() } else { links[0] };
            let v = end_of(b,&last,forward);
            let p = b.vertices()[v as usize].p;
            if tangent_at(b,last.faces[0],last.faces[1],p) {
                ends[usize::from(forward)] = v;
                break;
            }
            // the faces at `v` going on from each side, the side's own face among them
            let at_v: Vec<usize> = (0..b.edges().len()).filter(|&e| b.edges()[e].v.contains(&VertexId(v))).collect();
            let faces_at = others_at(b,&m.by,&[],v);
            let going = |k: usize| -> Vec<usize> {
                faces_at.iter().copied().filter(|&g| g == last.faces[k] || tangent_at(b,last.faces[k],g,p)).collect()
            };
            let [ga,gb] = [going(0),going(1)];
            // **a face meeting it at an angle cuts it off there** (#1154 item 2a): the end is the
            // vertex, the ball rolled on past it and its piece cut off as `roll` cuts a run off
            // (`end_at`); a side going on tangent there too is not built yet
            if faces_at.iter().any(|g| !ga.contains(g) && !gb.contains(g)) {
                if ga.len() > 1 || gb.len() > 1 {
                    return Err(KernelError::failed(format!("the fillet of {names} runs on across a seam to {p:?}, where a face cuts it \
                        off and a side goes on tangent too, which is not built yet")))
                }
                ends[usize::from(forward)] = v;
                cut[usize::from(forward)] = true;
                break;
            }
            let next: Vec<(usize,[usize;2])> = at_v.iter().copied().filter(|&e| e != last.edge).filter_map(|e| {
                let [x,y] = match m.by[e][..] { [x,y] if x != y => [x,y],_ => return None };
                if ga.contains(&x) && gb.contains(&y) { Some((e,[x,y])) }
                else if ga.contains(&y) && gb.contains(&x) { Some((e,[y,x])) } else { None }
            }).collect();
            let [(e,faces)] = next[..] else {
                return Err(KernelError::failed(format!("the fillet of {names} runs on across a seam at {p:?}, where its crease goes on along \
                    {} edges, not one",next.len())))
            };
            // **round a loop that closes** (#1154 item 2b): back onto the run's first edge, its sides
            // as they were
            if forward && e == links[0].edge && faces == links[0].faces {
                closed = true;
                break;
            }
            if links.iter().any(|l| l.edge == e) {
                return Err(KernelError::failed(format!("the fillet of {names} runs on across its seams back onto itself")))
            }
            let ed = &b.edges()[e];
            let back = if forward { ed.v[1] == VertexId(v) && ed.v[0] != VertexId(v) } else { ed.v[0] == VertexId(v) && ed.v[1] != VertexId(v) };
            let link = Link {edge:e,faces,back};
            if forward { links.push(link) } else { links.insert(0,link) }
        }
    }
    // **one piece, whichever run it is asked of**: the crease walked from its end of the lesser
    // vertex, its side of the lesser face first, so every run of one crease (each a region of its
    // own to the lowering) rolls the one canal and their pieces lie on one surface where they meet
    // (round a loop, from its least edge, the way its lesser neighbour lies)
    let reverse = if closed {
        let n = links.len();
        let i = (0..n).min_by_key(|&i| links[i].edge).unwrap();
        links.rotate_left(i);
        links[1].edge > links[n-1].edge
    } else { ends[0] > ends[1] };
    if reverse {
        links.reverse();
        for l in &mut links { l.back = !l.back }
        ends.swap(0,1);
        cut.swap(0,1);
        if closed { links.rotate_right(1) }
    }
    if links[0].faces[0] > links[0].faces[1] {
        for l in &mut links { l.faces.swap(0,1) }
    }
    // **a side's pieces of one surface are one face to it** (#1161): a face a Boolean left split
    // along an edge parting nothing of the side — the cap a concave round's piece lays on the face
    // its run is cut off by, beside that face's own piece, across the stretch of the crease the
    // round filled — is no seam the ball crosses, its offset the same surface: each link read on
    // the piece of it the crease came on first, the others kept as the side's (`alike`)
    let mut alike: [Vec<usize>;2] = [Vec::new(),Vec::new()];
    let own: Vec<[usize;2]> = links.iter().map(|l| l.faces).collect();
    for i in 1..links.len() {
        for k in 0..2 {
            let (from,into) = (links[i-1].faces[k],links[i].faces[k]);
            if from == into || !super::one_surface(b,from,into,tol) { continue }
            if !alike[k].contains(&into) { alike[k].push(into) }
            links[i].faces[k] = from;
        }
    }
    // where a side goes on into another face: the seam between them at the vertex the links share
    // (between the faces the links lie on, whichever piece of one surface each is read on)
    let mut changes: [Vec<Change>;2] = [Vec::new(),Vec::new()];
    let n = links.len();
    let mut pairs: Vec<[usize;2]> = (1..n).map(|i| [i-1,i]).collect();
    if closed { pairs.push([n-1,0]) }
    for &[i,j] in &pairs {
        let v = end_of(b,&links[i],true);
        for k in 0..2 {
            let (from,into) = (links[i].faces[k],links[j].faces[k]);
            if from == into { continue }
            let (x,y) = (own[i][k],own[j][k]);
            let seams = seams_between(b,m,v,x,y,[links[i].edge,links[j].edge])
                .ok_or_else(|| KernelError::failed(format!("the fillet of {names} goes on from `{}` into `{}` along no seam",
                    b.faces()[from].name,b.faces()[into].name)))?;
            let last = seams.len()-1;
            changes[k].extend(seams.into_iter().enumerate().map(|(n,(seam,g))| Change {vertex:v,seam,into:if n == last { into } else { g }}));
        }
    }
    let faces_of = |k: usize| -> Vec<usize> {
        let mut fs = vec![links[0].faces[k]];
        fs.extend(changes[k].iter().map(|c| c.into));
        fs
    };
    let side_faces = [faces_of(0),faces_of(1)];
    if side_faces.iter().all(|fs| fs.len() == 1) && !(bare && cut[0] && cut[1]) {
        return Err(KernelError::failed(format!("the fillet of {names} goes on across no seam")))
    }
    Ok(Crease {links,ends,cut,closed,changes,side_faces,alike})
}

/// **A crease closing on itself between two faces alone**, across no seam (a boss's foot standing whole
/// on one face): what `apart` rolls where the ball's contact runs off a face across a seam the crease
/// comes near, or touches, and does not cross. None where a side is several faces, or the run ends.
fn ring(m: &Meeting,b: &Brep) -> Option<Crease> {
    let (&[f],&[g]) = (&m.sides_faces[0][..],&m.sides_faces[1][..]) else { return None };
    if !m.stops.is_empty() { return None }
    let faces = [f.min(g),f.max(g)];
    // from its least edge on, each edge from where the last one ends
    let mut left = m.chain.clone();
    let mut links = vec![Link {edge:left.remove(0),faces,back:false}];
    while !left.is_empty() {
        let tip = VertexId(end_of(b,links.last().unwrap(),true));
        let edge = left.remove(left.iter().position(|&e| b.edges()[e].v.contains(&tip))?);
        links.push(Link {edge,faces,back:b.edges()[edge].v[0] != tip});
    }
    Some(Crease {links,ends:[0,0],cut:[false,false],closed:true,changes:[Vec::new(),Vec::new()],side_faces:[vec![faces[0]],vec![faces[1]]],
        alike:[Vec::new(),Vec::new()]})
}

/// **The seams face `x` goes on into face `y` across at vertex `v`**, each with the face past it: the
/// one between them, or, where they meet at the vertex alone (a crease along a tangent seam up to the
/// corner four faces of a side meet tangent at, and off it along the opposite face's edge, #948), each
/// of those round the vertex from one to the other, off the crease's own edges there. None where the
/// way round crosses an edge that is no tangent seam.
fn seams_between(b: &Brep,m: &Meeting,v: u32,x: usize,y: usize,crease: [usize;2]) -> Option<Vec<(usize,usize)>> {
    let at: Vec<usize> = (0..b.edges().len()).filter(|&e| b.edges()[e].v.contains(&VertexId(v))).collect();
    if let Some(&e) = at.iter().find(|&&e| m.by[e].contains(&x) && m.by[e].contains(&y)) { return Some(vec![(e,y)]) }
    let mut seams: Vec<(usize,usize)> = Vec::new();
    let mut f = x;
    while f != y {
        let mut on = at.iter().filter_map(|&e| match m.by[e][..] {
            [p,q] if p != q && (p == f || q == f) && !crease.contains(&e) && seams.iter().all(|s| s.0 != e) => Some((e,if p == f { q } else { p })),
            _ => None,
        });
        let (Some((e,g)),None) = (on.next(),on.next()) else { return None };
        if !super::overrun::seam(b,e,f,g) { return None }
        seams.push((e,g));
        f = g;
    }
    Some(seams)
}

/// The way of the crease along its link `l`, at the vertex it is walked to (`last`) or from.
fn way_at(b: &Brep,l: &Link,last: bool,names: &str) -> Result<V,KernelError> {
    let ed = &b.edges()[l.edge];
    let EdgeCurve::Curve(c) = &ed.curve else { return Err(KernelError::failed(format!("{names} meet at a point"))) };
    let t = if l.back == last { ed.t[0] } else { ed.t[1] };
    Ok(scale(unit(c.tangent(t)),if l.back { -1. } else { 1. }))
}

/// A smooth guide over a stretch of a traced meeting; none over a closed form's.
fn guide_of(curve: &Curve,t: [f64;2]) -> Result<Option<BSpline>,KernelError> {
    Ok(match curve {
        Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) => None,
        _ => Some(smooth_guide(curve,t[0],t[1]-t[0]).ok_or_else(|| KernelError::failed("the spine could not be read smoothly"))?),
    })
}

/// The meeting of two faces' offsets through a point (`Ball::meeting_at`): the offsets, their
/// meeting, its curve there, the curve's parameter at the point and the way along it.
type Met = (Surface,Surface,super::super::geom::Traced,Curve,f64,f64);

/// The ball of radius `r` rolling on the faces of `b`, inside the corner (`concave`) or outside.
struct Ball<'b> { b: &'b Brep,names: &'b str,concave: bool,r: f64,tol: f64,
    /// The turned faces' offsets once read (`offset`): a profile's run on and its parallel are made anew.
    turned: std::cell::RefCell<std::collections::BTreeMap<usize,Surface>> }

impl<'b> Ball<'b> {
    fn new(b: &'b Brep,names: &'b str,concave: bool,r: f64,tol: f64) -> Ball<'b> { Ball {b,names,concave,r,tol,turned:Default::default()} }

    /// Which way face `f`'s surface is offset toward the ball.
    fn side(&self,f: usize) -> f64 {
        let out = if self.b.faces()[f].reversed { -1. } else { 1. };
        if self.concave { out } else { -out }
    }

    /// Face `f`'s offset toward the ball by its radius.
    fn offset(&self,f: usize) -> Result<Surface,KernelError> {
        let (b,names,r) = (self.b,self.names,self.r);
        if let Some(s) = self.turned.borrow().get(&f) { return Ok(s.clone()) }
        if !b.faces()[f].surface.has_parallel() {
            return Err(KernelError::failed(format!("`{}` ({}) has no offset read yet, so no ball rolls on it",b.faces()[f].name,b.faces()[f].surface.kind())))
        }
        // (a sheet's ball rolls on past its patch over the sheet as it is read there, run on along
        // its tangents, `geom::run_on_net`, as its strip and its caps are: carried on by its own
        // polynomials, its offset bends away from them. A rational sheet by its own, and one closing on
        // itself round itself, `geom::run_on_kept`)
        let own = &b.faces()[f].surface;
        let read = match own {
            Surface::BSpline(frame,n) => crate::geom::run_on_kept(n).map(|n| Surface::BSpline(*frame,n)),
            // (a turned spline's profile likewise)
            _ => super::turned_on(own),
        };
        match read.as_ref().unwrap_or(own).parallel(self.side(f)*r,self.tol) {
            Some(Offset::Surface(s)) => {
                if matches!(own,Surface::Revolution(..)) { self.turned.borrow_mut().insert(f,s.clone()); }
                Ok(s)
            }
            _ => Err(KernelError::failed(format!("the ball of {names} of radius {r} closes `{}`'s offset onto a curve or a point: a ball \
                standing still is not rolled on across a seam",b.faces()[f].name))),
        }
    }

    /// Whether `faces` hold the ball about `c` on their offsets (`within_reach`).
    fn holds(&self,faces: [usize;2],c: V) -> Result<(),KernelError> {
        super::held_by(self.b,self.names,faces.map(|f| (f,&self.b.faces()[f].surface)),c,self.r,self.tol)
    }

    /// The way from the ball's centre `c`, on face `f`'s offset `o`, to its contact with the face.
    fn toward(&self,o: &Surface,f: usize,c: V) -> V { scale(unit(o.gradient(c)),-self.side(f)) }

    /// The ball's contacts with `faces` from its centre `c` on their offsets `oa` and `ob`.
    fn contacts(&self,oa: &Surface,ob: &Surface,faces: [usize;2],c: V) -> [V;2] {
        [add(c,scale(self.toward(oa,faces[0],c),self.r)),add(c,scale(self.toward(ob,faces[1],c),self.r))]
    }

    /// **The meeting of a pair's offsets through `c`**, the one going on along `way` there: the
    /// offsets, their meeting, its curve, the curve's parameter at `c` and the way along it. A
    /// trace is read within `grow` of the pair's own faces.
    fn meeting_at(&self,faces: [usize;2],c: V,way: V,grow: f64) -> Result<Met,KernelError> {
        let (b,names,tol) = (self.b,self.names,self.tol);
        let (oa,ob) = (self.offset(faces[0])?,self.offset(faces[1])?);
        self.holds(faces,c)?;
        let onto = super::super::geom::Traced::new(oa.clone(),ob.clone(),Vec::new(),false);
        let curves = match super::super::ssi::intersect(&oa,&ob,tol) {
            super::super::ssi::Ssi::Curves(cs) => cs,
            super::super::ssi::Ssi::Same => return Err(KernelError::failed(format!("{names} lie on one surface"))),
            super::super::ssi::Ssi::Traced => {
                // (within reach of the pair's own faces: the ball's centre stands `r` from contacts
                // on them, and rolls on `beyond` past a cut end; the offsets read on past the faces
                // may meet anywhere, shallow far off where the ball never comes)
                let (mut lo,mut hi) = super::super::flush::face_box(b,&b.faces()[faces[0]]);
                let (lo1,hi1) = super::super::flush::face_box(b,&b.faces()[faces[1]]);
                for k in 0..3 { lo[k] = lo[k].min(lo1[k])-grow; hi[k] = hi[k].max(hi1[k])+grow }
                super::super::ssi::trace(&oa,&ob,&[c],lo,hi,tol)
                    .map_err(|e| { let said = format!("the ball of {names} rolls nowhere: {e:?}"); KernelError::from(e).saying(|_| said) })?
            }
        };
        let near = |cv: &Curve| { let t = cv.inverse(c); (distance(cv.point(t),c),t) };
        let (curve,t,dir) = curves.into_iter().filter_map(|cv| {
            let (off,t) = near(&cv);
            if off > super::on_bar(tol) { return None }
            let d = cv.tangent(t);
            let along = dot(unit(d),way);
            Some((cv,t,along))
        }).max_by(|x,y| x.2.abs().total_cmp(&y.2.abs()))
            .map(|(cv,t,along)| (cv,t,if along < 0. { -1. } else { 1. }))
            .ok_or_else(|| KernelError::failed(format!("the ball of {names} rolls off its offsets' meeting")))?;
        Ok((oa,ob,onto,curve,t,dir))
    }

    /// Whether the ball's whole section over `c` — its centre, its arc and the corner across it —
    /// lies past `trim` by a tenth of its radius, `x` its contacts.
    fn past(&self,trim: &Trim,c: V,x: [V;2]) -> bool {
        let e = x.map(|x| unit(sub(x,c)));
        let corner = across(c,e,self.r);
        trim.past((0..=8).map(|i| add(c,scale(slerp(e[0],e[1],i as f64/8.),self.r))).chain([c,corner]),0.1*self.r)
    }

    /// **Refused where the ball rolled on past an end comes back onto the side `trim` keeps** (#1906),
    /// its centre over `c` now, no whole section of it having lain past the cut: what is rolled from
    /// there on is no run's, and the cut would leave it standing. `gone` whether it has stood past the
    /// cut before, by a tenth of its radius as `past` reads it.
    fn comes_back(&self,trim: &Trim,c: V,gone: &mut bool) -> Result<(),KernelError> {
        let kept = trim.cuts.iter().map(|x| x.kept(c)).fold(f64::INFINITY,f64::min);
        *gone |= kept < -0.1*self.r;
        if !(*gone && kept > 0.1*self.r) { return Ok(()) }
        Err(KernelError::failed(format!("the ball of {}, of radius {}, rolled on past where its run is cut off at {:.4?}, comes back \
            there with no section of it cut off whole",self.names,crate::util::json::fmt_g(self.r,6),trim.o))
            .at(Witness::Point(trim.o)).during(super::PAST_END))
    }
}

/// **Where along `[0, 1]` each stretch of the ball's centre lies**: over a share as long as it is.
fn shares(stretches: &[Stretch]) -> Vec<f64> {
    let lengths: Vec<f64> = stretches.iter()
        .map(|s| polyline_length(&(0..=64).map(|i| s.centre(i as f64/64.)).collect::<Vec<_>>())).collect();
    let total: f64 = lengths.iter().sum();
    let mut bounds = vec![0.];
    for l in &lengths { bounds.push(bounds.last().unwrap()+l/total); }
    *bounds.last_mut().unwrap() = 1.;
    bounds
}

/// The stretch `u` lies on, of those `bounds` part (`shares`), and where along it.
fn share_at(bounds: &[f64],u: f64) -> (usize,f64) {
    let (u,n) = (u.clamp(0.,1.),bounds.len()-1);
    let i = (0..n).find(|&i| u <= bounds[i+1]).unwrap_or(n-1);
    (i,(u-bounds[i])/(bounds[i+1]-bounds[i]))
}

/// Where in `(0, 1)` the closed contact `on` crosses the iso line of `s` through `at`, its first
/// parameter's: none where the surface does not close round it, or the contact starts on it.
fn iso_crossing(s: &Surface,at: V,on: &dyn Fn(f64) -> V) -> Option<f64> {
    let period = s.periods()[0]?;
    let u_v = s.inverse(at)[0];
    let off = |x: f64| {
        let d = (s.inverse(on(x))[0]-u_v).rem_euclid(period);
        if d > 0.5*period { d-period } else { d }
    };
    let n = 256;
    let xs: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
    let gs: Vec<f64> = xs.iter().map(|&x| off(x)).collect();
    if gs[0].abs() <= 1e-9 || gs[n].abs() <= 1e-9 { return None }
    (0..n).find(|&i| gs[i]*gs[i+1] <= 0. && (gs[i]-gs[i+1]).abs() < 0.5*period)
        .map(|i| crate::util::roots::bracketed_root(|x| Some(off(x)),xs[i],gs[i],xs[i+1],gs[i+1],1e-15))
        .filter(|&x| x > 1e-9 && x < 1.-1e-9)
}

/// **`piece` cut off about each end alone** by `trims`, each with the way `outward` off the crease
/// there and how far the ball rolled on past it, its section reaching `reach`: the crease runs on far
/// from an end, and the face that cuts it off there may bound the body about it alone (a carrier's
/// cylinder the band's stern stands out of, an aft block holding it there), so what an end's cuts
/// take is taken within a cube about its vertex, as far as the ball rolls on past it and its section
/// reaches (an end cut off by a sheet, one reaching on past it as far as the ball rolls on and back
/// over the crease only as far as its section reaches: the sheet run on past its face meets the
/// other end's run on, which is not this end's to cut). Where the crease goes across a cut again
/// within that cube — a boss's foot come round to the other side of a rib across it — what
/// it takes is taken within the box about what the ball rolled on past this end alone
/// (`Trim::about_end`, #1871), read off the canal's `sections`.
#[allow(clippy::too_many_arguments)]
fn cut_about_ends(b: &Brep,chain: &[usize],piece: Brep,trims: &[Trim],ran_on: &[(V,f64,bool)],reach: f64,r: f64,tol: f64,sections: &dyn Fn() -> Vec<Vec<V>>)
    -> Result<Brep,KernelError> {
    let read = std::cell::OnceCell::new();
    let bar = super::on_bar(tol);
    let near: Vec<[V;2]> = trims.iter().zip(ran_on).map(|(t,&(outward,on,last))| {
        let (o,h) = if t.cuts.iter().any(|c| matches!(c,Cut::Sheet {..})) {
            (add(t.o,scale(outward,0.5*on)),0.5*on+2.*(reach+r))
        } else { (t.o,on+2.*(reach+r)) };
        let wide = [o.map(|x| x-h),o.map(|x| x+h)];
        if !t.crossed_again(b,chain,Some(wide),bar) { return Ok(wide) }
        t.about_end(b,chain,read.get_or_init(sections),last,r,bar)
    }).collect::<Result<_,_>>()?;
    trimmed_near(piece,trims,&near)
}

/// **`x`, where the ball touches the body wherever nothing cuts it off**: each contact its ends' cuts
/// leave (`Trim`; all of it round a loop) lies on a face of `b`, or no ball rolls there — it runs past
/// an edge a face ends at, over a surface run on past its face, or rolled on past an end it came round
/// over the body and back onto the side kept (#1906). But a convex
/// crease's may stand over a hole in a face of its side (`filled`), in the open there: the round
/// takes material off, and what it leaves is the edge rounded and then bored. Nor is a piece its cuts
/// leave nothing of any round. Read on the faces `near` first, those it is known to roll on: of a
/// large body the others are asked only of a contact none of those holds.
pub(super) fn on_body<'b>(b: &'b Brep,m: &dyn Fn() -> Result<Meeting<'b>,KernelError>,near: &[usize],x: Rolled,tol: f64) -> Result<Rolled,KernelError> {
    on_body_at(b,m,near,x,None,tol)
}

/// `on_body`, the ball touching the body at `touches` where those are not the piece's own contacts.
pub(super) fn on_body_at<'b>(b: &'b Brep,m: &dyn Fn() -> Result<Meeting<'b>,KernelError>,near: &[usize],x: Rolled,
    touches: Option<Vec<V>>,tol: f64) -> Result<Rolled,KernelError> {
    let bar = 10.*tol.max(1e-7*b.size());
    let n = 256;
    if x.piece.faces().is_empty() {
        let at = x.spine.point(0.5*(x.spine.domain()[0]+x.spine.domain()[1]));
        return Err(KernelError::failed(format!("the ball of {}, of radius {}, leaves nothing between the faces that cut its run off: \
            they end lower than it touches",m()?.names,x.r)).at(Witness::Point(at)))
    }
    let left = |p: V| x.trims.iter().flat_map(|t| &t.cuts).all(|c| c.kept(p) > bar);
    let doubtful: Vec<V> = {
        let located = super::super::query::Located::new(b,bar);
        let on = |p: V| near.iter().any(|&i| { let s = &b.faces()[i].surface;
            distance(s.point(s.inverse(p)),p) <= bar && located.face_place(i,p) != super::super::query::Place::Out });
        let own = || x.contacts.iter().flat_map(|c| { let [a,z] = c.domain(); (0..=n).map(move |i| c.point(a+(z-a)*i as f64/n as f64)) }).collect();
        touches.unwrap_or_else(own).into_iter().filter(|&p| left(p) && !on(p)).collect()
    };
    if doubtful.is_empty() { return Ok(x) }
    let m = &m()?;
    let chain = &x.chain;
    let located = super::super::query::Located::new(b,bar);
    let touches = |p: V| b.faces().iter().enumerate().any(|(i,f)|
        distance(f.surface.point(f.surface.inverse(p)),p) <= bar && located.face_place(i,p) != super::super::query::Place::Out);
    let holed = std::cell::OnceCell::new();
    let over_hole = |p: V| !x.concave && {
        let (side,whole) = holed.get_or_init(|| { let side = side_of(b,m,chain);
            let whole = super::super::query::Located::owned(filled(b,m,&side),bar); (side,whole) });
        side.iter().any(|&i| { let s = &b.faces()[i].surface;
            distance(s.point(s.inverse(p)),p) <= bar && whole.face_place(i,p) == super::super::query::Place::In })
            && located.solid_place(p) == super::super::query::Place::Out
    };
    // (a round that ends takes nothing off in the open, past a body's own end or over a notch, and its
    // contact there matters nothing; a fill's off the body is always wrong, in the open or in the solid,
    // where the ball would stand in the body)
    let idle = |p: V| !x.trims.is_empty() && !x.concave && located.solid_place(p) == super::super::query::Place::Out;
    if let Some(&p) = doubtful.iter().find(|&&p| !touches(p) && !idle(p) && !over_hole(p)) {
        return Err(KernelError::failed(format!("the ball of {}, of radius {}, is larger than the faces round it can hold: \
            it touches none of them at {p:.4?}, where they end short of it",m.names,x.r)).at(Witness::Point(p)))
    }
    Ok(x)
}

/// Whether edge `e`, of `f` and `g`, is one a face ends at: no tangent seam.
fn sharp(b: &Brep,m: &Meeting,e: usize) -> bool {
    match m.by[e][..] { [f,g] if f != g => !super::overrun::seam(b,e,f,g),_ => false }
}

/// The faces of a smooth crease's sides: from the crease's own, out across tangent seams.
fn side_of(b: &Brep,m: &Meeting,chain: &[usize]) -> Vec<usize> {
    let mut side: Vec<usize> = chain.iter().flat_map(|&e| m.by[e].iter().copied()).collect();
    side.sort_unstable();
    side.dedup();
    let mut i = 0;
    while i < side.len() {
        for c in b.faces()[side[i]].loops.iter().flatten() {
            let e = c.edge.index();
            if chain.contains(&e) || matches!(b.edges()[e].curve,EdgeCurve::Degenerate) || sharp(b,m,e) { continue }
            for &g in &m.by[e] { if !side.contains(&g) { side.push(g) } }
        }
        i += 1;
    }
    side
}

/// **`b` with the holes in the faces `side` filled**, to read a point against those faces alone: a
/// hole is a loop that runs the other way round than the face's outline, closing without going round
/// the surface, every edge of it convex — the face across it goes down into the material. So a
/// boss's foot is no hole, nor the edge a wall ends at, nor a rim round a cylinder. (Of a surface
/// closed both ways, whose loops tell no inside from outside, none is.)
fn filled(b: &Brep,m: &Meeting,side: &[usize]) -> Brep {
    let mut whole = b.clone().edit();
    for &i in side {
        let f = &b.faces()[i];
        if f.surface.periods()[1].is_some() { continue }
        let falls = |c: &crate::topo::Coedge| {
            let (e,ed) = (c.edge.index(),&b.edges()[c.edge.index()]);
            if !matches!(ed.curve,EdgeCurve::Curve(_)) || !sharp(b,m,e) { return false }
            let Some(g) = m.by[e].iter().copied().find(|&g| g != i) else { return false };
            [0.25,0.5,0.75].iter().all(|&s| {
                let at = |s: f64| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*s,b.vertices());
                let (p,way) = (at(s),sub(at(s+1e-3),at(s-1e-3)));
                let way = if c.reversed { scale(way,-1.) } else { way };
                // (the face lies to the left of its loops, seen from outside)
                let inward = unit(cross(f.outward_gradient(p),way));
                dot(unit(b.faces()[g].outward_gradient(p)),inward) < -1e-6
            })
        };
        let hole = |l: &Vec<crate::topo::Coedge>| {
            let round = |c: &crate::topo::Coedge| { let ed = &b.edges()[c.edge.index()]; (0..16).map(|k| {
                let s = if c.reversed { 1.-k as f64/16. } else { k as f64/16. };
                ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*s,b.vertices()) }).collect::<Vec<V>>() };
            l.iter().all(falls) && !winds(&f.surface,&l.iter().flat_map(round).collect::<Vec<V>>())
                && (b.loop_area(f,l) < 0.) != f.reversed
        };
        if f.loops.iter().any(hole) {
            whole.set_face_loops(crate::topo::FaceId(i as u32),f.loops.iter().filter(|l| !hole(l)).cloned().collect());
        }
    }
    whole.finish()
}

/// **No sharp edge of a side's faces runs into the strip a concave round fills** (#948): between the
/// crease and each contact a side goes on, across tangent seams alone, so an edge of its faces
/// inside `x`'s own faces there is one the ball meets, or rolls past onto a face that is not there —
/// a pocket in the wall under a boss's foot, its contact carried on over the wall's plane as if it
/// were whole. Refused as `holds_ball` refuses it of a run no seam crosses. Read between the
/// crease's two `ends` alone (its vertices; none round a loop), by where along the ball's spine an
/// edge's point stands, and no edge of a face the crease ends at: past them the ball rolls on for what
/// cuts it off to take, off the body's own end where a face meets the run at a shallow crease. A convex
/// edge's round takes material off, and over a hole in the side there is none to take: it is what
/// rounding the edge first and boring after leaves (Benchy's hawse holes through its well's rim), and
/// is let stand.
fn over_no_edge(b: &Brep,m: &Meeting,chain: &[usize],ends: &[u32],x: Rolled,tol: f64) -> Result<Rolled,KernelError> {
    if !x.concave { return Ok(x) }
    let bar = 10.*tol.max(1e-7*b.size());
    let located = super::super::query::Located::new(&x.piece,bar);
    let side = side_of(b,m,chain);
    let ending: Vec<usize> = ends.iter().flat_map(|&v| super::others_at(b,&m.by,&side,v)).collect();
    // (a face's box first: most of an edge's points are by none of the piece's faces, and the foot of
    // each on the canal was a search of its whole sheet)
    let covers = |p: V| x.piece.faces().iter().enumerate().any(|(i,f)| located.face_gap(i,p) <= 2.*bar &&
        distance(f.surface.point(f.surface.inverse(p)),p) <= bar && located.face_place(i,p) == super::super::query::Place::In);
    // (read every sixteenth of a radius along an edge, and only within the ball's reach of its spine)
    let spine: Vec<V> = (0..=256).map(|i| x.spine.point(i as f64/256.)).collect();
    let grow = x.reach+x.r+bar;
    let [lo,hi] = [(f64::min as fn(f64,f64) -> f64,-grow),(f64::max,grow)].map(|(most,give)|
        [0,1,2].map(|k| spine.iter().map(|p| p[k]).reduce(most).unwrap()+give));
    let near = |p: V| (0..3).all(|k| lo[k] <= p[k] && p[k] <= hi[k]);
    let along = |p: V| (0..spine.len()).min_by(|&i,&j| distance(spine[i],p).total_cmp(&distance(spine[j],p))).unwrap();
    let stretch: Vec<usize> = ends.iter().map(|&v| along(b.vertices()[v as usize].p)).collect();
    let between = |p: V| match stretch[..] { [i,j] => (i.min(j)..=i.max(j)).contains(&along(p)),_ => true };
    for &f in &side {
        for c in b.faces()[f].loops.iter().flatten() {
            let e = c.edge.index();
            let ed = &b.edges()[e];
            if chain.contains(&e) || matches!(ed.curve,EdgeCurve::Degenerate) || !sharp(b,m,e)
                || m.by[e].iter().any(|g| ending.contains(g)) { continue }
            let at = |i: usize,n: usize| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*i as f64/n as f64,b.vertices());
            let long: f64 = (0..32).map(|i| distance(at(i,32),at(i+1,32))).sum();
            let n = ((16.*long/x.r).ceil() as usize).clamp(64,1<<14);
            for i in 1..n {
                let p = at(i,n);
                if near(p) && between(p) && covers(p) {
                    let across = m.by[e].iter().copied().find(|&g| g != f).unwrap_or(f);
                    return Err(KernelError::failed(format!("the ball of {}, of radius {}, is larger than `{}` can hold: `{}` ends at \
                        its edge with `{}` at {p:.4?}, short of where the ball touches it",m.names,x.r,b.faces()[f].name.joined(),
                        b.faces()[f].name.joined(),b.faces()[across].name.joined())).at(Witness::Point(p)).of(About::Face(f)))
                }
            }
        }
    }
    Ok(x)
}

/// `rolled_or_apart`, and what neither builds said as `says` does.
pub(super) fn roll_on(b: &Brep,m: &Meeting,crease: Crease,r: f64,tol: f64) -> Result<Rolled,KernelError> {
    rolled_or_apart(b,m,crease.clone(),r,tol).map_err(|e| says(b,m,&crease,r,tol,e))
}

/// `e`, what `rolled_or_apart` refuses `crease` by, or what is said of the wall where that is thinner
/// than the ball (`thin::wall`): the walks' own words, that the ball rolls off its offsets' meeting,
/// name no cause. Of a ball come back past an end (`Ball::comes_back`), what is said of the face that
/// cuts it off there (`turned_back`).
pub(super) fn says(b: &Brep,m: &Meeting,crease: &Crease,r: f64,tol: f64,e: KernelError) -> KernelError {
    let chain: Vec<usize> = crease.links.iter().map(|l| l.edge).collect();
    match thin::wall(b,m,&chain,r,tol) {
        // (its own error, with its own place: where the walks stopped is no place of what it says)
        Some(thin::Thin {at,face,thick}) => KernelError::failed(format!("the ball of {}, of radius {r}, is larger than the wall at \
            {at:.4?} can hold: behind `{}` it is {} thick at the most, and the ball is {} across",m.names,b.faces()[face].name.joined(),
            (1e3*thick).round()/1e3,2.*r)).at(Witness::Point(at)).of(About::Face(face))
            .being(crate::Kind::Impossible),
        None if e.phase == Some(super::PAST_END) => turned_back(b,m,crease,r,tol).unwrap_or(e),
        None => e,
    }
}

/// `roll` along a smooth crease (`rolled_along`), and one a face cuts off at both its ends, or that
/// closes round a loop, with each
/// side's contact and crease walked over their faces apart (`apart`): first where the ball stands on
/// another face than the crease's own over an end, and where `rolled_along` refuses it.
pub(super) fn rolled_or_apart(b: &Brep,m: &Meeting,crease: Crease,r: f64,tol: f64) -> Result<Rolled,KernelError> {
    let chain: Vec<usize> = crease.links.iter().map(|l| l.edge).collect();
    let ends = if crease.closed { Vec::new() } else { crease.ends.to_vec() };
    let clear = |x: Rolled| over_no_edge(b,m,&chain,&ends,x,tol);
    let near: Vec<usize> = crease.side_faces.iter().chain(&crease.alike).flatten().copied().collect();
    let on = |x: Rolled| on_body(b,&|| Ok(m.clone()),&near,x,tol);
    if !(crease.closed || crease.cut == [true,true]) { return rolled_along(b,m,crease,r,tol).and_then(clear).and_then(on) }
    // (one across no seam is here for its contact's alone, `ring`)
    if crease.closed && crease.changes.iter().all(|c| c.is_empty()) {
        return apart::roll(b,m,&crease,r,tol).and_then(clear).and_then(on)
    }
    let parted = apart::parted(b,m,&crease,r,tol);
    // (whatever builds it is held to the body: with a loop's crease touching a seam and not crossing
    // it, `rolled_along` went on over the wall's surface run on past it; and past an end a face cuts
    // it off at lower than the ball, the ball came round over the body and back, #1906)
    let held = |x: Rolled| clear(x).and_then(on);
    let apart = || apart::roll(b,m,&crease,r,tol).and_then(held);
    if parted {
        match apart() { Ok(rolled) => return Ok(rolled),Err(why) if !why.about.is_empty() => return Err(why),Err(_) => {} }
    }
    // (what neither builds is refused as the crease's own construction says it)
    rolled_along(b,m,crease.clone(),r,tol).and_then(held)
        .or_else(|refused| if parted || !refused.about.is_empty() { Err(refused) } else { apart().map_err(|_| refused) })
}

fn rolled_along(b: &Brep,m: &Meeting,crease: Crease,r: f64,tol: f64) -> Result<Rolled,KernelError> {
    let names = &m.names;
    let concave = m.concave;
    let Crease {links,ends,cut,closed,changes,side_faces,alike} = crease;
    // (what is a side's at an end and beside the crease: its faces, and its pieces of one surface)
    let sides_all: [Vec<usize>;2] = [0,1].map(|k| side_faces[k].iter().chain(&alike[k]).copied().collect());
    // a face's offset toward the ball, and the way from the ball's centre to its contact with it
    let ball = Ball::new(b,names,concave,r,tol);
    let offset = |f: usize| ball.offset(f);
    let toward = |o: &Surface,f: usize,c: V| ball.toward(o,f,c);
    let chain: Vec<usize> = links.iter().map(|l| l.edge).collect();
    // each end of an open crease: its link, its vertex, the two faces' offsets and the ways from
    // the ball's centre to its contacts there
    let end_frame = |j: usize| -> Result<(Link,V,[Surface;2],[V;2]),KernelError> {
        let l = if j == 0 { links[0] } else { *links.last().unwrap() };
        let p = b.vertices()[ends[j] as usize].p;
        let o = [offset(l.faces[0])?,offset(l.faces[1])?];
        let ways = [0,1].map(|k| scale(toward(&o[k],l.faces[k],p),-1.));
        Ok((l,p,o,ways))
    };
    let framed = if closed { Vec::new() } else { vec![end_frame(0)?,end_frame(1)?] };
    // the ball's centre over each end, `r` off both faces there: where they are tangent, along
    // either's normal; where a face cuts the crease off, across the corner the two make there
    let centre_over = |j: usize| -> V {
        let (l,p,o,ways) = &framed[j];
        if !cut[j] { return sub(*p,scale(toward(&o[0],l.faces[0],*p),r)) }
        super::super::geom::Traced::new(o[0].clone(),o[1].clone(),Vec::new(),false).project(across(*p,*ways,r))
    };
    // (round a loop, the ball over the middle of its first edge, where it starts and ends)
    let middle = || -> Result<(V,V),KernelError> {
        let l = links[0];
        let ed = &b.edges()[l.edge];
        let EdgeCurve::Curve(cv) = &ed.curve else { return Err(KernelError::failed(format!("{names} meet at a point"))) };
        let t = 0.5*(ed.t[0]+ed.t[1]);
        let p = cv.point(t);
        let o = [offset(l.faces[0])?,offset(l.faces[1])?];
        let ways = [0,1].map(|k| scale(toward(&o[k],l.faces[k],p),-1.));
        let [oa,ob] = o;
        let c = super::super::geom::Traced::new(oa,ob,Vec::new(),false).project(across(p,ways,r));
        Ok((c,scale(unit(cv.tangent(t)),if l.back { -1. } else { 1. })))
    };
    let middle = if closed { Some(middle()?) } else { None };
    let (c_start,c_end) = match middle { Some((c,_)) => (c,c), None => (centre_over(0),centre_over(1)) };
    // **where a face cuts the crease off, what cuts the run off there** (`end_at`, as `roll` cuts
    // one off), and the most the ball rolls on past it, its section cut off whole sooner (`walk`):
    // `4 r` over the sine the cut meets the run at
    let mut trims: Vec<Trim> = Vec::new();
    let mut ending: Vec<usize> = Vec::new();
    let mut beyond = [0.;2];
    let mut outward = [[0.;3];2];
    for j in 0..2 {
        if !cut[j] { continue }
        let (l,_,o,ways) = &framed[j];
        let section = |_: usize,_: usize,_: V| -> Result<Cut,KernelError> {
            Err(KernelError::failed(format!("the fillet of {names} is cut off where a side goes on tangent, which is not built yet")))
        };
        let (trim,faces) = end_at(b,&m.by,&sides_all,&chain,ends[j],*ways,tol,names,r,true,concave,&section,None)?;
        ending.extend(faces);
        let c = [c_start,c_end][j];
        let e = [toward(&o[0],l.faces[0],c),toward(&o[1],l.faces[1],c)];
        let along = unit(cross(e[0],e[1]));
        beyond[j] = trim.cuts.iter().map(|x| x.beyond(trim.o,along,r)).fold(0.,f64::max);
        // (the way off the crease there: away from its other end)
        let other = b.vertices()[ends[1-j] as usize].p;
        outward[j] = if dot(along,sub(b.vertices()[ends[j] as usize].p,other)) >= 0. { along } else { scale(along,-1.) };
        trims.push(trim);
    }
    let ran_on = beyond;
    let crease_way = |l: &Link,at_end: bool| way_at(b,l,at_end,names);
    let size = b.size();
    // **each seam's side**: from the seam toward the face going on, square to it in the faces'
    // common tangent plane, read off the crease's way across it at its vertex
    #[derive(Clone)]
    struct Seam { curve: Curve,sign: f64,from: usize }
    let seams: [Vec<Seam>;2] = {
        let mut out: [Vec<Seam>;2] = [Vec::new(),Vec::new()];
        for k in 0..2 {
            for (i,c) in changes[k].iter().enumerate() {
                let EdgeCurve::Curve(curve) = &b.edges()[c.seam].curve else {
                    return Err(KernelError::failed(format!("the fillet of {names} goes on across a seam of no curve")))
                };
                let from = side_faces[k][i];
                let p = b.vertices()[c.vertex as usize].p;
                let t = curve.inverse(p);
                let w = cross(curve.tangent(t),b.faces()[from].outward_gradient(p));
                let li = links.iter().position(|l| end_of(b,l,true) == c.vertex).unwrap();
                let way = crease_way(&links[li],true)?;
                let sign = if dot(w,way) > 0. { 1. } else { -1. };
                if dot(unit(w),way).abs() < 1e-6 {
                    return Err(KernelError::failed(format!("the crease of {names} runs along a seam it goes on across")))
                }
                out[k].push(Seam {curve:curve.clone(),sign,from});
            }
        }
        out
    };
    // how far a contact `q` (on the side's face `from`, before seam `s`) stands past the seam
    let past = |s: &Seam,q: V| -> f64 {
        let t = s.curve.inverse(q);
        let at = s.curve.point(t);
        let w = unit(cross(s.curve.tangent(t),b.faces()[s.from].outward_gradient(at)));
        s.sign*dot(sub(q,at),w)
    };
    let step = r/16.;
    let grow = 4.*r+beyond[0].max(beyond[1]);
    let meeting_at = |faces: [usize;2],c: V,way: V| ball.meeting_at(faces,c,way,grow);
    let contacts_on = |oa: &Surface,ob: &Surface,faces: [usize;2],c: V| ball.contacts(oa,ob,faces,c);
    // **past a cut end, each side's seams onward** (#1154 item 2c): the ball rolled on past the
    // vertex stands against each side's smooth surface as the field reads it (`a.smooth`), so where
    // a contact crosses a seam of its face into a face going on from it tangent — the band's ramp
    // into the knuckle rounding it into the bow, past the carrier that cuts its crease off at a few
    // degrees — it rolls on against that face.  Each tangent seam of side `k`'s face `f` off the
    // crease into a face of neither the side's pieces of one surface nor the other side, of nothing
    // ending the run and not walked into already — a face the side goes on into elsewhere along the
    // crease is one too, across the very seam it does (a band's upper crease reaching its knuckle at
    // one end, cut off short of it at the other, the seam one edge across the band) — with the face
    // it goes on into; its side read so that `inside`, a point of `f`, stands short of it (a seam
    // behind the end, the crease's own, the contact rolling away from it never crosses)
    let onward = |k: usize,f: usize,inside: V,walked: &[usize]| -> Vec<(Seam,usize)> {
        let mut out: Vec<(Seam,usize)> = Vec::new();
        for co in b.faces()[f].loops.iter().flatten() {
            let e = co.edge.index();
            if chain.contains(&e) { continue }
            let [x,y] = m.uses[e].as_slice() else { continue };
            let g = if x.0 == f { y.0 } else { x.0 };
            if g == f || alike[k].contains(&g) || sides_all[1-k].contains(&g) || ending.contains(&g) || walked.contains(&g)
                || out.iter().any(|(_,h)| *h == g) { continue }
            let EdgeCurve::Curve(curve) = &b.edges()[e].curve else { continue };
            if !super::overrun::seam(b,e,f,g) { continue }
            let t = curve.inverse(inside);
            let at = curve.point(t);
            let w = unit(cross(curve.tangent(t),b.faces()[f].outward_gradient(at)));
            let d = dot(sub(inside,at),w);
            if d.abs() <= 1e-9*(1.+norm(inside)) { continue }
            out.push((Seam {curve:curve.clone(),sign:if d > 0. { -1. } else { 1. },from:f},g));
        }
        out
    };
    // **rolled on past a cut end until its whole section lies beyond the cut** (its centre, arc and
    // corner, as `roll` reads a run's), at most `length`: a carrier the crease skims at a few
    // degrees may curve back across the rolled-on canal, which `4 r` over the sine overshoots into
    // and ends on.  From `t` along `curve` the way `dir` goes, in steps of `step`, to where the
    // section is past `trim`, or a contact (`contacts`) first crosses one of each side's seams
    // onward: where it stops, how far it rolled, and the side and the seam crossed. Refused where it
    // comes back first (`Ball::comes_back`)
    let walk = |curve: &Curve,t: f64,dir: f64,length: f64,contacts: &dyn Fn(V) -> [V;2],ahead: &[Vec<(Seam,usize)>;2],
        trim: &Trim| -> Result<(f64,f64,Option<(usize,usize)>),KernelError> {
        let cut_off = |c: V| ball.past(trim,c,contacts(c));
        let (mut t,mut walked,mut gone) = (t,0.,false);
        while walked < length {
            if cut_off(curve.point(t)) { return Ok((t,walked,None)) }
            ball.comes_back(trim,curve.point(t),&mut gone)?;
            let t1 = t+dir*step/norm(curve.tangent(t)).max(1e-300);
            let mut first: Option<(f64,usize,usize)> = None;
            for k in 0..2 {
                for (i,(s,_)) in ahead[k].iter().enumerate() {
                    let g = |x: f64| past(s,contacts(curve.point(x))[k]);
                    let (g0,g1) = (g(t),g(t1));
                    if !(g0 <= 0. && g1 > 0.) { continue }
                    let root = crate::util::roots::bracketed_root(|x| Some(g(x)),t,g0,t1,g1,1e-15*(1.+t.abs()));
                    // (where the contact crosses the seam itself, not its line run on far off: a face
                    // with a seam at either end, the far one's plane cut across the near end's roll)
                    let x = contacts(curve.point(root))[k];
                    if distance(x,s.curve.point(s.curve.inverse(x))) > r { continue }
                    if first.is_none_or(|f| (root-f.0)*dir < 0.) { first = Some((root,k,i)) }
                }
            }
            if let Some((root,k,i)) = first { return Ok((root,walked+step*(root-t)/(t1-t),Some((k,i)))) }
            t = t1;
            walked += step;
        }
        Ok((t,walked,None))
    };
    // **on across the seams onward**, from where a contact crossed one (side `k`, seam `i` of
    // `ahead`) at the ball over `c`, rolling the way `way`, `left` still to roll: each stretch, in
    // the order rolled, and each switch — the side, its seam (its side read from the face it leaves
    // into the face it enters), the face entered and the contact where it crossed
    let cascade = |mut cur: [usize;2],mut c: V,mut way: V,mut left: f64,mut hit: (usize,usize),mut ahead: [Vec<(Seam,usize)>;2],
        trim: &Trim| -> Result<(Vec<Stretch>,Vec<(usize,Seam,usize,V)>),KernelError> {
        let (mut out,mut switched): (Vec<Stretch>,Vec<(usize,Seam,usize,V)>) = (Vec::new(),Vec::new());
        let mut walked: [Vec<usize>;2] = [vec![cur[0]],vec![cur[1]]];
        loop {
            let (k,i) = hit;
            let (seam,g) = ahead[k].swap_remove(i);
            cur[k] = g;
            walked[k].push(g);
            let (oa,ob,onto,curve,t,dir) = meeting_at(cur,c,way)?;
            let contacts = |x: V| contacts_on(&oa,&ob,cur,x);
            let at = contacts(c)[k];
            switched.push((k,seam,g,at));
            ahead[k] = onward(k,g,at,&walked[k]);
            let (t_x,rolled,next) = walk(&curve,t,dir,left,&contacts,&ahead,trim)?;
            out.push(Stretch {faces:cur,onto,curve:curve.clone(),t:[t,t_x],guide:guide_of(&curve,[t,t_x])?});
            left -= rolled;
            match next {
                Some(h) if left > 0. => {
                    hit = h;
                    c = curve.point(t_x);
                    way = scale(unit(curve.tangent(t_x)),dir);
                }
                _ => break,
            }
        }
        Ok((out,switched))
    };
    // **the ball's stretches**: from the start, on each pair's offsets' meeting, to where a contact
    // crosses its side's next seam, or to the end — and past a cut end, on across the seams onward
    // (rolled back from a cut start first, the stretches before it turned to run forward)
    let mut stretches: Vec<Stretch> = Vec::new();
    let mut before: Vec<(usize,Seam,usize,V)> = Vec::new();
    let mut after: Vec<(usize,Seam,usize,V)> = Vec::new();
    let mut start_at: Option<V> = None;
    let mut start_rolled = beyond[0];
    // (the trim at end `j`: `trims` holds the cut ends' alone)
    let trim_at = |j: usize| &trims[(0..j).filter(|&i| cut[i]).count()];
    if cut[0] && !closed {
        let faces = links[0].faces;
        let way = scale(crease_way(&links[0],false)?,-1.);
        let (oa,ob,_,curve,t,dir) = meeting_at(faces,c_start,way)?;
        let contacts = |x: V| contacts_on(&oa,&ob,faces,x);
        let p = b.vertices()[ends[0] as usize].p;
        let ahead = [0,1].map(|k| onward(k,faces[k],p,&[]));
        let (t_x,rolled,hit) = walk(&curve,t,dir,beyond[0],&contacts,&ahead,&trims[0])?;
        start_rolled = rolled;
        if let Some(h) = hit {
            let x = curve.point(t_x);
            start_at = Some(x);
            let (mut back,switched) = cascade(faces,x,scale(unit(curve.tangent(t_x)),dir),beyond[0]-rolled,h,ahead,&trims[0])?;
            back.reverse();
            for s in &mut back {
                s.t.swap(0,1);
                s.guide = guide_of(&s.curve,s.t)?;
            }
            stretches = back;
            before = switched;
        }
    }
    let rolled_back = stretches.len();
    let mut at_face = [0usize,0usize];
    let (mut c,mut way) = (c_start,match middle { Some((_,way)) => way, None => crease_way(&links[0],false)? });
    let most = (64.*size/step) as usize;
    let mut onward_end: Option<((usize,usize),[Vec<(Seam,usize)>;2],f64)> = None;
    loop {
        let faces = [side_faces[0][at_face[0]],side_faces[1][at_face[1]]];
        let (oa,ob,onto,curve,t0,dir) = meeting_at(faces,c,way)?;
        // (`length` along the curve from `t` the way `dir` goes, in steps of `step`)
        let on = |cv: &Curve,t: f64,dir: f64,length: f64| {
            let (mut t,mut walked) = (t,0.);
            while walked < length { t += dir*step/norm(cv.tangent(t)).max(1e-300); walked += step }
            t
        };
        // (a start a face cuts off rolled from `beyond` before it, or from where a contact rolled
        // back crossed a seam onward)
        let t0 = if stretches.len() == rolled_back && cut[0] {
            match start_at { Some(x) => curve.inverse(x), None => on(&curve,t0,-dir,start_rolled) }
        } else { t0 };
        let centre = |t: f64| curve.point(t);
        let contacts = |c: V| contacts_on(&oa,&ob,faces,c);
        // what ends this stretch between `t` and `t'`: a contact crossing its next seam, the end
        let last_pair = (0..2).all(|k| at_face[k]+1 == side_faces[k].len());
        // (on a closed curve, the end's parameter the first one reached going `dir` from `t0`)
        let t_end = last_pair.then(|| {
            let te = curve.inverse(c_end);
            match curve.period() { Some(p) => t0+dir*((te-t0)*dir).rem_euclid(p),None => te }
        });
        let crossing = |k: usize,t: f64| -> Option<f64> {
            seams[k].get(at_face[k]).map(|s| past(s,contacts(centre(t))[k]))
        };
        let mut t = t0;
        let mut found: Option<(f64,[bool;2])> = None;
        for _ in 0..most {
            let speed = norm(curve.tangent(t)).max(1e-300);
            let t1 = t+dir*step/speed;
            if let Some(te) = t_end {
                if (te-t)*dir >= 0. && (te-t1)*dir <= 0. {
                    if distance(centre(te),c_end) > 1e3*tol.max(1e-9*(1.+norm(c_end))) {
                        return Err(KernelError::failed(format!("the ball of {names} misses the end of its run")))
                    }
                    // (an end a face cuts off rolled on `beyond` past it, to where a contact crosses
                    // a seam onward)
                    let t_on = if cut[1] {
                        let p = b.vertices()[ends[1] as usize].p;
                        let ahead = [0,1].map(|k| onward(k,faces[k],p,&[]));
                        let (t_x,rolled,hit) = walk(&curve,te,dir,beyond[1],&contacts,&ahead,trim_at(1))?;
                        if let Some(h) = hit { onward_end = Some((h,ahead,beyond[1]-rolled)) }
                        t_x
                    } else { te };
                    found = Some((t_on,[false,false]));
                    break;
                }
            }
            let mut hits: Vec<(f64,usize)> = Vec::new();
            for k in 0..2 {
                let (Some(g0),Some(g1)) = (crossing(k,t),crossing(k,t1)) else { continue };
                if g0 <= 0. && g1 > 0. {
                    let root = crate::util::roots::bracketed_root(|x| crossing(k,x),t,g0,t1,g1,1e-15*(1.+t.abs()));
                    hits.push((root,k));
                }
            }
            if !hits.is_empty() {
                hits.sort_by(|x,y| ((x.0-t)*dir).total_cmp(&((y.0-t)*dir)));
                let first = hits[0].0;
                // (both sides crossing within a hair of one section, as a symmetric crease's do,
                // change face together)
                let near = 1e-9*(1.+norm(centre(first)));
                let mut both = [false,false];
                for &(x,k) in &hits { if distance(centre(x),centre(first)) <= near { both[k] = true } }
                found = Some((first,both));
                break;
            }
            t = t1;
        }
        let Some((t_out,switch)) = found else {
            return Err(KernelError::failed(format!("the ball of {names} rolls on and never reaches its run's end")))
        };
        let guide = guide_of(&curve,[t0,t_out])?;
        stretches.push(Stretch {faces,onto,curve:curve.clone(),t:[t0,t_out],guide});
        if !switch.iter().any(|&s| s) {
            if let Some((hit,ahead,left)) = onward_end.take() {
                let (more,switched) = cascade(faces,curve.point(t_out),scale(unit(curve.tangent(t_out)),dir),left,hit,ahead,trim_at(1))?;
                stretches.extend(more);
                after = switched;
            }
            break
        }
        c = curve.point(t_out);
        way = scale(unit(curve.tangent(t_out)),dir);
        for k in 0..2 { if switch[k] { at_face[k] += 1 } }
    }
    for s in &stretches { for i in 0..=32 { ball.holds(s.faces,s.centre(i as f64/32.))?; } }
    // **each side's faces in turn and the seams between them**: the crease's own, and before and
    // after them those a contact crossed onward past a cut end — each seam with the crease's vertex
    // it starts at, none for one onward (it starts where the crease carried on meets it, `onward_v`)
    let mut faces_in_turn: [Vec<usize>;2] = side_faces.clone();
    let mut seams_in_turn: [Vec<Seam>;2] = seams.clone();
    let mut starts_at: [Vec<Option<u32>>;2] = [0,1].map(|k| changes[k].iter().map(|c| Some(c.vertex)).collect());
    let mut rolled_before = [0usize;2];
    for (k,seam,g,_) in &before {
        faces_in_turn[*k].insert(0,*g);
        seams_in_turn[*k].insert(0,Seam {curve:seam.curve.clone(),sign:-seam.sign,from:*g});
        starts_at[*k].insert(0,None);
        rolled_before[*k] += 1;
    }
    for (k,seam,g,_) in &after {
        faces_in_turn[*k].push(*g);
        seams_in_turn[*k].push(seam.clone());
        starts_at[*k].push(None);
    }
    // **the run's parameter**: each stretch over a share of `[0, 1]` as long as it is
    let bounds = shares(&stretches);
    let stretch_at = |u: f64| share_at(&bounds,u);
    // the ball over `u` on its stretch's faces
    let on_faces = |u: f64| -> (V,[V;2]) {
        let u = u.clamp(0.,1.);
        let (i,s) = stretch_at(u);
        let st = &stretches[i];
        let c = if u == 0. && !cut[0] { c_start } else if u == 1. && !cut[1] { c_end } else { st.centre(s) };
        (c,[toward(&st.onto.a,st.faces[0],c),toward(&st.onto.b,st.faces[1],c)])
    };
    // **where a contact runs off its face across a seam beside the crease** (`overrun`): there the
    // ball on the face beyond's offset and the other side's face's in its stretch, each stretch of
    // it within one of the crease's
    // (tangent seams alone: no lip is rolled against beside a smooth crease)
    // (a face gone on into onward is a side's, no seam beside it)
    let sides_beside: [Vec<usize>;2] = [0,1].map(|k| sides_all[k].iter().chain(&faces_in_turn[k]).copied().collect());
    let beside: Vec<_> = super::overrun::seams_beside(b,&m.uses,&sides_beside,&chain,&ending,tol).into_iter()
        .filter(|x| x.tangent).collect();
    let over = if beside.is_empty() { Vec::new() } else { super::overrun::overruns(b,&beside,&on_faces,&|_,_| None,r,tol,[false;2],[false;2],false).0 };
    let meets: Vec<(usize,super::super::geom::Traced)> = over.iter().map(|o| {
        let i = stretch_at(o.at[0]).0;
        if stretch_at(o.at[1]).0 != i {
            return Err(KernelError::failed(format!("the ball of {names} runs across a seam beside its crease where its other side \
                changes face, which is not built yet")))
        }
        // (it comes back across the seam it left by: a contact going on from the face beyond into a
        // third reads as back where the reading's own way turns over, off the seam, and is walked
        // over its faces for itself, `apart`)
        let off = o.at.iter().filter(|&&u| u > 0. && u < 1.).map(|&u| {
            let (c,w) = on_faces(u);
            let p = add(c,scale(w[o.k],r));
            let ed = &b.edges()[o.seam];
            match &ed.curve { EdgeCurve::Curve(cv) => distance(p,cv.point(cv.inverse(p))),_ => 0. }
        }).fold(0.,f64::max);
        if off > (1e3*tol).max(1e-6*r) {
            return Err(KernelError::failed(format!("the ball of {names} runs across a seam beside its crease and leaves the face \
                beyond elsewhere, which is not built yet")))
        }
        let st = &stretches[i];
        let mut s = [st.onto.a.clone(),st.onto.b.clone()];
        s[o.k] = o.offset.clone();
        let [x,y] = s;
        Ok((i,super::super::geom::Traced::new(x,y,Vec::new(),false)))
    }).collect::<Result<_,KernelError>>()?;
    let frames = std::cell::RefCell::new(std::collections::BTreeMap::<u64,(V,[V;2])>::new());
    let frame_at = |u: f64| -> (V,[V;2]) {
        let u = u.clamp(0.,1.);
        if let Some(&f) = frames.borrow().get(&u.to_bits()) { return f }
        let f = match over.iter().position(|o| o.holds(u)) {
            Some(j) => {
                let (o,(i,meeting)) = (&over[j],&meets[j]);
                let st = &stretches[*i];
                let k = 1-o.k;
                o.frame(meeting,on_faces(u).0,&|c| toward(if k == 0 { &st.onto.a } else { &st.onto.b },st.faces[k],c))
            }
            None => on_faces(u),
        };
        frames.borrow_mut().insert(u.to_bits(),f);
        f
    };
    // how far the corner stands from the centre at most (`corner_reach`), the arc turning through
    // nothing at the ends alone, where the crease comes to nothing
    let reach = corner_reach_over(&frame_at,&|_| r,names,usize::from(!cut[0])..256+usize::from(cut[1]))?;
    let bar = tol.max(1e-7*size);
    // (broken where a side changes face, and where a contact runs onto a face beyond a seam and back)
    let breaks: Vec<f64> = bounds[1..bounds.len()-1].iter().copied().chain(over.iter().flat_map(|o| o.at)).collect();
    let Canal {net,err:net_err,spine,spine_err,contacts} =
        canal_fitted(&|u| { let (c,e) = frame_at(u); (c,e,r) },tol,size,&breaks).ok_or_else(|| KernelError::failed("the canal could not be fitted"))?;
    if net_err > bar { return Err(KernelError::failed(format!("the canal between {names} misses its fit by {net_err:e}"))) }
    if spine_err > bar { return Err(KernelError::failed(format!("the spine between {names} misses its fit by {spine_err:e}"))) }
    // **the piece**: the canal, closing on a point at each end where the crease comes to nothing,
    // and on each face of each side the strip between the crease, its seams and the contact; at an
    // end a face cuts off, the canal's arc there, the cap in its section (square to the arc's
    // plane through the ball's centre) and the crease carried on along the two faces' meeting from
    // the cap's corner to the vertex, as `build_open` ends a run, the whole cut off by `trims`
    let [[u0,u1],[v0,v1]] = net.domain();
    let at_u = |u: f64| u0+(u1-u0)*u;
    let (last_u,last_v) = (net.poles.len()-1,net.poles[0].len()-1);
    let mut out = Brep::editor();
    let (copied,mut run) = copy_run(b,&chain,&mut out);
    let mut worst = net_err;
    // each end's vertex of each contact (one, the canal's point, where the crease comes to
    // nothing), the edge across the canal there, and at a cut end the cap's curves on each side
    // and the crease carried on to the vertex
    let mut starts: [[VertexId;2];2];
    let mut across_ends: [EdgeId;2];
    let mut cap_curves: [[Option<usize>;2];2] = [[None;2];2];
    // (at a cut end, the crease carried on: each piece of it, with the index of the face in turn it
    // lies on on each side)
    let mut run_on: Vec<(usize,[usize;2])> = Vec::new();
    // (at a cut end, each face's surface as the ball rolls on past the vertex: a sheet run on along
    // its tangents past its edge as far as the cap reaches, `run_on_past`, as `roll` rolls a run on —
    // by each side and its face's index in turn)
    let mut carried_on: std::collections::BTreeMap<(usize,usize),Surface> = std::collections::BTreeMap::new();
    // (where the crease carried on meets each seam onward: by its side and its index in turn)
    let mut onward_v: std::collections::BTreeMap<(usize,usize),VertexId> = std::collections::BTreeMap::new();
    if closed {
        let v = [0,1].map(|k| out.vertex(net.point(u0,[v0,v1][k])));
        starts = [v,v];
        let seam = out.edge(EdgeCurve::Curve(super::row(&net,0)),[v0,v1],v);
        across_ends = [seam,seam];
    } else {
        starts = [[copied[&ends[0]];2],[copied[&ends[1]];2]];
        across_ends = [EdgeId(0);2];
        for j in 0..2 {
            if !cut[j] {
                let v = starts[j][0];
                across_ends[j] = out.edge(EdgeCurve::Degenerate,[v0,v1],[v,v]);
                continue
            }
            let end = [u0,u1][j];
            let cv = [0,1].map(|k| out.vertex(net.point(end,[v0,v1][k])));
            starts[j] = cv;
            let arc = out.edge(EdgeCurve::Curve(super::row(&net,[0,last_u][j])),[v0,v1],cv);
            across_ends[j] = arc;
            // the two faces at this end, their meeting carried on past the vertex — and past each
            // seam onward a contact crossed, the meeting of the faces gone on into
            let vertex = b.vertices()[ends[j] as usize].p;
            let pts: Vec<V> = (0..=8).flat_map(|i| [0,1].map(|k| net.point(end+(at_u(0.5)-end)*i as f64/64.,[v0,v1][k]))).chain([vertex]).collect();
            let (c,e) = frame_at([0.,1.][j]);
            let reach: Vec<V> = pts.iter().copied().chain([across(c,e,r)]).collect();
            let carry = |f: usize| { let s = &b.faces()[f].surface; match s {
                Surface::Extrusion(..) => super::carried_on(s,&reach),
                _ => super::run_on_past(s,&reach,false).unwrap_or_else(|| reframed(s,&pts)),
            } };
            let mut at: [usize;2] = [0,1].map(|k| if j == 0 { rolled_before[k] } else { rolled_before[k]+side_faces[k].len()-1 });
            let mut surfaces = [0,1].map(|k| carry(faces_in_turn[k][at[k]]));
            for k in 0..2 { carried_on.entry((k,at[k])).or_insert_with(|| surfaces[k].clone()); }
            let (mut from_v,mut from_p) = (copied[&ends[j]],vertex);
            for (k,seam,g,x) in [&before,&after][j] {
                let k = *k;
                // where the crease carried on meets the seam: the point of the seam's curve, nearest
                // where the contact crossed it, on the other side's surface
                let o = &surfaces[1-k];
                let t_x = seam.curve.inverse(*x);
                // (within `4 r` of it, or as far again as the contact stands off the other side's
                // surface: where the two faces meet shallow, the crease runs `r` over the tangent of
                // half their angle off the contact — 1.2 at a round of 0.2 on a bow's wall meeting a
                // side's plane at 19°)
                let speed = norm(seam.curve.tangent(t_x)).max(1e-300);
                let f = |t: f64| o.implicit(seam.curve.point(t));
                let span = (4.*r).max(4.*f(t_x).abs())/speed;
                const N: usize = 64;
                let root = (1..=N).find_map(|i| [-1.,1.].into_iter().find_map(|w: f64| {
                    let (a,z) = (t_x+w*span*(i-1) as f64/N as f64,t_x+w*span*i as f64/N as f64);
                    let (fa,fz) = (f(a),f(z));
                    (fa*fz <= 0.).then(|| crate::util::roots::bracketed_root(|t| Some(f(t)),a,fa,z,fz,1e-15*(1.+t_x.abs())))
                })).ok_or_else(|| KernelError::failed(format!("the crease of {names} carried on past its end meets no seam its contact \
                    crosses onward")))?;
                let p = seam.curve.point(root);
                let pv = out.vertex(p);
                let meeting = super::super::geom::Traced::new(surfaces[0].clone(),surfaces[1].clone(),Vec::new(),false);
                let (curve,err) = super::fitted(&meeting,from_p,p,&|s| crate::util::space::lerp(from_p,p,s),tol)?;
                worst = worst.max(err);
                let piece = out.edge(EdgeCurve::Curve(curve),[0.,1.],[from_v,pv]).index();
                run.push(piece);
                run_on.push((piece,at));
                onward_v.insert((k,if j == 0 { at[k]-1 } else { at[k] }),pv);
                at[k] = if j == 0 { at[k]-1 } else { at[k]+1 };
                surfaces[k] = carry(*g);
                carried_on.entry((k,at[k])).or_insert_with(|| surfaces[k].clone());
                (from_v,from_p) = (pv,p);
            }
            let meeting = super::super::geom::Traced::new(surfaces[0].clone(),surfaces[1].clone(),Vec::new(),false);
            // the section at the end: through the ball's centre, square to its arc's plane, its normal
            // away from the run
            let (c,e) = frame_at([0.,1.][j]);
            let inward = sub(frame_at([1./64.,63./64.][j]).0,c);
            let n = unit(cross(e[0],e[1]));
            let n = if dot(n,inward) > 0. { scale(n,-1.) } else { n };
            let k_end = super::crossing_plane(&meeting,c,n,across(c,e,r));
            let k_v = out.vertex(k_end);
            let (curve,err) = super::fitted(&meeting,k_end,from_p,&|s| crate::util::space::lerp(k_end,from_p,s),tol)?;
            worst = worst.max(err);
            let ext = out.edge(EdgeCurve::Curve(curve),[0.,1.],[k_v,from_v]).index();
            run.push(ext);
            run_on.push((ext,at));
            let cap_plane = Surface::Plane(Frame::about(c,n));
            let mut cap = vec![arc.index()];
            for k in 0..2 {
                let on = super::super::geom::Traced::new(surfaces[k].clone(),cap_plane.clone(),Vec::new(),false);
                let q = out.vertices()[cv[k].index()].p;
                let (curve,err) = super::fitted(&on,q,k_end,&|s| crate::util::space::lerp(q,k_end,s),tol)?;
                worst = worst.max(err);
                let e = out.edge(EdgeCurve::Curve(curve),[0.,1.],[cv[k],k_v]).index();
                cap_curves[j][k] = Some(e);
                cap.push(e);
            }
            super::face_out(&mut out,cap_plane,n,&cap,["start","end"][j])?;
        }
    }
    // each side's switches along the run: the bounds where its face changes
    let switches: [Vec<f64>;2] = {
        let mut out: [Vec<f64>;2] = [Vec::new(),Vec::new()];
        for i in 1..stretches.len() {
            for k in 0..2 { if stretches[i].faces[k] != stretches[i-1].faces[k] { out[k].push(bounds[i]) } }
        }
        out
    };
    if (0..2).any(|k| switches[k].len() != seams_in_turn[k].len()) {
        return Err(KernelError::failed(format!("the ball of {names} changes face other than where its seams are")))
    }
    let mut seam_edges: [Vec<Option<usize>>;2] = [Vec::new(),Vec::new()];
    let mut contact_edges: [Vec<(EdgeId,[f64;2])>;2] = [Vec::new(),Vec::new()];
    // each face's pieces of the contact (in order along it), and the seams beside the crease its
    // contact runs across (`overrun`); and on each face beyond such a seam, its stretch of the
    // contact and the seam
    let mut on_face: [Vec<Vec<(EdgeId,[f64;2])>>;2] = [Vec::new(),Vec::new()];
    let mut seams_crossed: [Vec<Vec<usize>>;2] = [Vec::new(),Vec::new()];
    let mut beyond: Vec<(&super::overrun::Overrun,EdgeId,usize)> = Vec::new();
    // **round a loop on one face of a surface closed round its first parameter**, a ring between
    // the crease and the contact (`strip`), joined by a seam along the surface's iso line through
    // the crease's vertex: the contact's own vertex on that line, where the contact crosses it —
    // the ball's section at the start crossing the surface's lines aslant wherever the crease does
    // (a rod's foot rounded where it stands through a leaning wall)
    let iso_at: [Option<f64>;2] = [0,1].map(|k| {
        if !closed || side_faces[k].len() != 1 { return None }
        let at = b.vertices()[b.edges()[links[0].edge].v[0].index()].p;
        iso_crossing(&b.faces()[side_faces[k][0]].surface,at,&|x| net.point(at_u(x),[v0,v1][k]))
    });
    for k in 0..2 {
        // a piece of the contact from `prev` to `u` (at `to`), the face `i`'s, split where it runs
        // across a seam beside the crease and back
        let mut piece = |out: &mut Editor,prev: (VertexId,f64),to: VertexId,u: f64,i: usize| -> Result<(),KernelError> {
            while on_face[k].len() <= i { on_face[k].push(Vec::new()); seams_crossed[k].push(Vec::new()); }
            let mut at = prev;
            for o in over.iter().filter(|o| o.k == k && at_u(o.at[0]) > prev.1 && at_u(o.at[1]) < u) {
                let us = o.at.map(at_u);
                let vs = us.map(|x| out.vertex(net.point(x,[v0,v1][k])));
                let ed = &b.edges()[o.seam];
                let EdgeCurve::Curve(c) = &ed.curve else { return Err(KernelError::failed("a seam a round's contact crosses is degenerate")) };
                let ts = vs.map(|v| c.inverse(out.vertices()[v.index()].p));
                let seam = if ts[0] <= ts[1] { out.edge(EdgeCurve::Curve(c.clone()),ts,vs) }
                    else { out.edge(EdgeCurve::Curve(c.clone()),[ts[1],ts[0]],[vs[1],vs[0]]) }.index();
                let before = out.edge(EdgeCurve::Curve(column(&net,[0,last_v][k])),[at.1,us[0]],[at.0,vs[0]]);
                let over_it = out.edge(EdgeCurve::Curve(column(&net,[0,last_v][k])),us,vs);
                contact_edges[k].extend([(before,[at.1,us[0]]),(over_it,us)]);
                on_face[k][i].push((before,[at.1,us[0]]));
                seams_crossed[k][i].push(seam);
                beyond.push((o,over_it,seam));
                at = (vs[1],us[1]);
            }
            let e = out.edge(EdgeCurve::Curve(column(&net,[0,last_v][k])),[at.1,u],[at.0,to]);
            contact_edges[k].push((e,[at.1,u]));
            on_face[k][i].push((e,[at.1,u]));
            Ok(())
        };
        let mut prev = (starts[0][k],at_u(0.));
        for (i,&u) in switches[k].iter().enumerate() {
            // where the fitted contact crosses the seam: the ball's own crossing read again on the
            // contact the canal touches the face along, which its fit leaves a hair off (7e-7 on
            // #3DBenchy's well, the contact on the wall running on past the seam that much, a sliver
            // the Boolean refused)
            let on = |u: f64| past(&seams_in_turn[k][i],net.point(at_u(u),[v0,v1][k]));
            let reach = 1e-4;
            let u = match (on(u-reach),on(u+reach)) {
                (a,z) if a*z < 0. => crate::util::roots::bracketed_root(|x| Some(on(x)),u-reach,a,u+reach,z,1e-15),
                _ => u,
            };
            let x = net.point(at_u(u),[v0,v1][k]);
            // (the crease's vertex the seam starts at, or where the crease carried on meets one onward)
            let v = match starts_at[k][i] { Some(vertex) => copied[&vertex], None => onward_v[&(k,i)] };
            let vp = out.vertices()[v.index()].p;
            // the contact crossing the seam at the crease's vertex itself: no seam between them
            let (xv,seam) = if distance(x,vp) <= 1e3*tol.max(1e-12*(1.+norm(vp))) { (v,None) } else {
                let xv = out.vertex(x);
                let curve = &seams_in_turn[k][i].curve;
                let (tv,tx) = (curve.inverse(vp),curve.inverse(x));
                let e = if tv <= tx { out.edge(EdgeCurve::Curve(curve.clone()),[tv,tx],[v,xv]) }
                    else { out.edge(EdgeCurve::Curve(curve.clone()),[tx,tv],[xv,v]) };
                (xv,Some(e.index()))
            };
            piece(&mut out,prev,xv,at_u(u),i)?;
            seam_edges[k].push(seam);
            prev = (xv,at_u(u));
        }
        if let Some(x) = iso_at[k] {
            let xv = out.vertex(net.point(at_u(x),[v0,v1][k]));
            piece(&mut out,prev,xv,at_u(x),switches[k].len())?;
            prev = (xv,at_u(x));
        }
        piece(&mut out,prev,starts[1][k],at_u(1.),switches[k].len())?;
    }
    surface_face_of(&mut out,&net,[&contact_edges[0],&contact_edges[1]],across_ends,None);
    for k in 0..2 {
        // round a loop, a side of one face is a ring: between the crease and the contact
        if closed && side_faces[k].len() == 1 {
            let f = side_faces[k][0];
            let surface = b.faces()[f].surface.clone();
            let crease: Vec<usize> = run.iter().copied().take(links.len()).collect();
            let walk: Vec<usize> = on_face[k].iter().flatten().map(|&(e,_)| e.index())
                .chain(seams_crossed[k].iter().flatten().copied()).collect();
            super::strip(&mut out,&walk,&crease,&surface,b.faces()[f].reversed != concave,["a","b"][k])?;
            continue
        }
        // each link's stretch of the side: the faces the side has crossed into before it (a face
        // the side comes back to is a strip of its own each time), round a loop the last stretch
        // the first's where the side comes back onto the face it started on
        // (each face in turn: those gone on into onward before the crease's own first)
        let n = faces_in_turn[k].len();
        let mut stretch = rolled_before[k];
        let visits: Vec<usize> = links.iter().enumerate().map(|(j,l)| {
            if j > 0 && l.faces[k] != links[j-1].faces[k] { stretch += 1 }
            if closed && n > 1 && stretch+1 == n { 0 } else { stretch }
        }).collect();
        for (i,&f) in faces_in_turn[k].iter().enumerate() {
            // (round a loop, the face it started on and comes back to is one strip, built at the
            // start)
            let back = closed && i > 0 && i+1 == n;
            if back { continue }
            // the crease's edges on this stretch, its seams at either end, its stretch of the contact
            let mut es: Vec<usize> = links.iter().zip(&run).zip(&visits).filter(|(_,&s)| s == i).map(|((_,&e),_)| e).collect();
            if i > 0 { es.extend(seam_edges[k][i-1]) }
            if i < seam_edges[k].len() { es.extend(seam_edges[k][i]) }
            es.extend(on_face[k][i].iter().map(|&(e,_)| e.index()));
            es.extend(seams_crossed[k][i].iter().copied());
            if closed && i == 0 {
                es.extend(seam_edges[k][n-2]);
                es.extend(on_face[k][n-1].iter().map(|&(e,_)| e.index()));
                es.extend(seams_crossed[k][n-1].iter().copied());
            }
            // (at an end a face cuts off, the crease carried on and the cap's curve)
            es.extend(run_on.iter().filter(|(_,at)| at[k] == i).map(|&(e,_)| e));
            for (j,last) in [(0,i == 0),(1,i+1 == n)] {
                if last { es.extend(cap_curves[j][k]) }
            }
            let (edges,vertices) = (out.edges(),out.vertices());
            let pts: Vec<V> = es.iter().flat_map(|&e| { let ed = &edges[e];
                (0..8).map(move |j| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*j as f64/8.,vertices)) }).collect();
            // (a face the crease is carried on past a cut end on: the surface it was carried on —
            // a sheet's run on past every edge its strip reaches, the contact running on past both
            // of a crease's ends on its one face)
            let carried = carried_on.get(&(k,i)).cloned();
            let own = &b.faces()[f].surface;
            let surface = super::run_on_past(own,&pts,false).or(carried).unwrap_or_else(|| reframed(own,&pts));
            let reversed = b.faces()[f].reversed != concave;
            let l = closed_loop(out.as_brep(),&es,&surface)?;
            out.face(Face {surface,reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],
                name:["a","b"][k].into()});
        }
    }
    // on each face beyond a seam, the stretch between the seam and the contact
    for &(o,piece,seam) in &beyond {
        let reversed = b.faces()[o.into].reversed != concave;
        let l = closed_loop(out.as_brep(),&[piece.index(),seam],&o.surface)?;
        out.face(Face {surface:o.surface.clone(),reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],
            name:["a","b"][o.k].into()});
    }
    out.measure_tolerances();
    // what the Booleans after it know of its canal: its contact with each face's surface, the
    // stretch of the contact on that face, and on a sheet what of it lies within its edges (`on_sheet`)
    let canal = out.faces().iter().map(|f| &f.surface).find(|s| matches!(s,Surface::BSpline(_,n) if **n == net)).cloned();
    if let Some(canal) = canal {
        for k in 0..2 {
            // (each surface once, however many of its faces the contact runs over)
            for (i,&f) in faces_in_turn[k].iter().enumerate() {
                let s = &b.faces()[f].surface;
                let same = |g: usize| b.faces()[g].surface == *s;
                if faces_in_turn[k][..i].iter().any(|&g| same(g)) { continue }
                let on: Vec<[f64;2]> = faces_in_turn[k].iter().zip(&on_face[k]).filter(|(&g,_)| same(g))
                    .flat_map(|(_,on)| on.iter().map(|&(_,span)| span)).collect();
                let contact: Vec<BSpline> = on.iter().map(|&span| contacts[k].segment(span)).collect();
                // (and where the canal crosses it past the face, the ball off it; a sheet ends at its
                // edge, and what of the contact lies on it is the whole of their meeting)
                let known = if analytic(s) { super::past::crossed(&net,s,k,&on,tol).map(|past| (contact,past)) }
                    else { contact.iter().map(|c| super::on_sheet(c,s,tol)).collect::<Option<Vec<_>>>().map(|on| (on.concat(),Vec::new())) };
                let Some((contact,past)) = known else { continue };
                let curves = contact.into_iter().map(|c| Curve::BSpline(Arc::new(c))).chain(past).collect();
                out.give(super::super::topo::Given {surfaces:[canal.clone(),s.clone()],curves,touches:Vec::new()});
            }
        }
        // and a face at an end tangent to both sides there (the top face where a crease between its
        // rounds comes to nothing): the canal touches it at that end alone, its ball's foot
        for (j,&v) in ends.iter().enumerate() {
            if cut[j] || closed { continue }
            let p = b.vertices()[v as usize].p;
            let at_end = links[[0,links.len()-1][j]].faces;
            for g in others_at(b,&m.by,&at_end,v) {
                let s = &b.faces()[g].surface;
                if !analytic(s) || !tangent_at(b,at_end[0],g,p) { continue }
                if out.given().iter().any(|x| x.surfaces[1] == *s && x.curves.is_empty()) { continue }
                out.give(super::super::topo::Given {surfaces:[canal.clone(),s.clone()],curves:Vec::new(),
                    touches:vec![p]});
            }
        }
    }
    let piece = out.finish_checked(10.*tol.max(worst))?;
    let on: Vec<(V,f64,bool)> = (0..2).filter(|&j| cut[j]).map(|j| (outward[j],ran_on[j],j == 1)).collect();
    let piece = cut_about_ends(b,&chain,piece,&trims,&on,reach,r,tol,&|| super::sections_along(&frame_at,&|_| r))?;
    Ok(Rolled {piece,chain,spine,contacts,concave,r,reach,trims})
}

/// Where the centre of a ball of `r` on both faces of `m` runs: where the two it is `r` off meet.
fn spine_of(m: &Meeting,r: f64,tol: f64) -> Option<super::super::geom::Traced> {
    let [Some(Offset::Surface(oa)),Some(Offset::Surface(ob))] = [0,1].map(|k| m.surfaces[k].parallel(m.sides[k]*r,tol))
        else { return None };
    Some(super::super::geom::Traced::new(oa,ob,Vec::new(),false))
}

/// The way from a centre `c` of the ball on `onto` (`spine_of`) to its contact on side `k`.
fn toward(m: &Meeting,onto: &super::super::geom::Traced,k: usize,c: V) -> V {
    scale(unit([&onto.a,&onto.b][k].gradient(c)),-m.sides[k])
}

/// **Whether the ball rolled along the run of `m` goes on across a seam**, and the smooth crease it
/// goes on along (`roll_part` asks it before it reads the run's ends, then `roll_on`): an end of
/// the run where a side goes on tangent into another face, the ball's contact there crossing the
/// seam in another section than the vertex's (`seam_aligned` refusing) or standing past the seam's
/// end on a face beyond both (`apart::beyond`), and its crease
/// (`crease`) coming to nothing or cut off by a face at each end, or closing round a loop.
pub(super) fn carried(b: &Brep,m: &Meeting,r: f64,tol: f64) -> Option<Crease> {
    let onto = spine_of(m,r,tol)?;
    let toward = |k: usize,c: V| toward(m,&onto,k,c);
    let sides: Vec<usize> = m.sides_faces.iter().flatten().copied().collect();
    let misaligned = m.stops.iter().any(|&v| {
        let p = b.vertices()[v as usize].p;
        let n = [0,1].map(|k| scale(toward(k,p),-1.));
        // (a crease coming to nothing, its two sides tangent there: its spine ends, and only the
        // canal along the whole crease ends with it)
        if tangent(n[0],n[1]) { return true }
        let c = onto.project(across(p,n,r));
        let e = [toward(0,c),toward(1,c)];
        let mut goes_on = false;
        others_at(b,&m.by,&sides,v).into_iter().any(|f| {
            let g = unit(b.faces()[f].surface.gradient(p));
            (0..2).any(|k| tangent(n[k],g) && {
                goes_on = true;
                seam_aligned(b,&m.uses,&m.sides_faces[k],f,v,add(c,scale(e[k],r)),tol,&m.names).is_err()
            })
        }) || goes_on && {
            // (or in the seam's line past where the seam ends, the ball on a face beyond both)
            let there = others_at(b,&m.by,&[],v);
            let own = [0,1].map(|k| m.sides_faces[k].iter().copied().find(|f| there.contains(f)));
            matches!(own,[Some(x),Some(y)] if apart::beyond(b,m,[x,y],v,c,r,tol))
        }
    });
    if misaligned { crease(b,m,tol,false).ok() } else { None }
}

/// **Where the ball along the run of `b` nearest `at` goes on across a seam** (`carried`): the
/// smooth crease it rolls along, its ends — the two vertices where it comes to nothing or a face
/// cuts it off (none round a loop) — and whether it is whole, cut off by a face at an end or
/// closing round a loop (`Crease::whole`); `None` where it does not go on. The lowering asks it of
/// a run before it builds one piece of its own (`Rolled`), so that each run of a smooth crease is
/// a stretch of that crease's one piece, cut at its own ends but these: rolled as `roll_across`
/// rolls it, or along the whole crease (`roll_whole`).
pub fn rolls_on(b: &Brep,at: V,r: f64,tol: f64) -> Option<(Vec<u32>,bool)> {
    let (own,b) = (b,&*one_faced(b,tol));
    let m = meeting(b,at,tol).ok()?;
    let crease = carried(b,&m,r,tol)?;
    // (its ends as `b`'s own vertices: joining its faces moves none, and numbers them anew)
    let own = |v: u32| own.vertices().iter().position(|w| w.p == b.vertices()[v as usize].p).map(|k| k as u32);
    let ends = if crease.closed { Vec::new() } else { crease.ends.iter().map(|&v| own(v)).collect::<Option<_>>()? };
    Some((ends,crease.whole()))
}

/// **A run cut off by a face at both its ends, going on across no seam** (`rolls_on`'s other
/// whole crease): the run of `b` nearest `at` is a crease of its own, its two vertices where faces
/// cut it off, and rolled along whole (`roll_whole`) it is that one canal carried on past each end
/// and cut off about it alone, as a smooth crease cut off at an end is. Asked where a face meets it
/// at a shallow crease (`SHALLOW_CUT`), along which the ball rolls on round its spine's whole loop
/// before its section clears the cut: the lowering asks it of a run whose own construction is
/// refused, and one cut off squarely has nothing more to be built by.
pub fn rolls_cut(b: &Brep,at: V,tol: f64) -> bool {
    let b = &*one_faced(b,tol);
    let Ok(m) = meeting(b,at,tol) else { return false };
    let Ok(c) = crease(b,&m,tol,true) else { return false };
    let sides: Vec<usize> = c.side_faces.iter().chain(&c.alike).flatten().copied().collect();
    c.cut == [true,true] && [(c.links.first(),false),(c.links.last(),true)].into_iter().any(|(l,last)| {
        let Some(EdgeCurve::Curve(curve)) = l.map(|l| &b.edges()[l.edge].curve) else { return false };
        let v = c.ends[usize::from(last)];
        let p = b.vertices()[v as usize].p;
        let way = unit(curve.tangent(curve.inverse(p)));
        super::others_at(b,&m.by,&sides,v).into_iter().any(|f| dot(unit(b.faces()[f].surface.gradient(p)),way).abs() < SHALLOW_CUT)
    })
}

/// **Where a straight run hands its ball on to the whole smooth crease it goes on along** at vertex
/// `v`, the run of `b` nearest `at` (#1980): the last point of its edge, going to `v`, in whose
/// section the ball still touches both of the run's own faces. Up to there the run's piece is a
/// prism of that one section and the crease's canal the same cylinder, its ball rolled on the same
/// two faces; so the two are cut there and glued (`recipe`'s joins), their contact one circle known
/// by construction. Past a seam that leans back over the run the ball is on the next face before
/// the edge reaches the vertex, and a prism carried on to the vertex stands off the canal there.
/// The vertex itself where each contact is on its own face there. None where the run is not
/// straight between planes and cylinders along it, or the ball is on its own faces nowhere along it.
pub fn hands_on(b: &Brep,at: V,v: u32,r: f64,tol: f64) -> Option<V> {
    let m = meeting(b,at,tol).ok()?;
    let edge = m.chain.iter().map(|&e| &b.edges()[e]).find(|e| e.v.contains(&VertexId(v)))?;
    let (EdgeCurve::Curve(line @ Curve::Line {..}),Some(p)) = (&edge.curve,b.vertices().get(v as usize).map(|v| v.p)) else { return None };
    // the way back along the edge from the vertex, and how far it goes
    let sign = if edge.v[0].raw() == v { 1. } else { -1. };
    let (way,long) = (scale(unit(line.tangent(edge.t[0])),sign),distance(line.point(edge.t[0]),line.point(edge.t[1])));
    if m.surfaces.iter().any(|s| match s { Surface::Plane(_) => false,Surface::Cylinder(f,_) => dot(f.z,way).abs() < 1.-1e-9,_ => true }) { return None }
    let onto = spine_of(&m,r,tol)?;
    let toward = |k: usize,c: V| toward(&m,&onto,k,c);
    let n = [0,1].map(|k| scale(toward(k,p),-1.));
    if tangent(n[0],n[1]) { return None }
    let c = onto.project(across(p,n,r));
    let sides: Vec<usize> = m.sides_faces.iter().flatten().copied().collect();
    let going = others_at(b,&m.by,&sides,v);
    let mut back: f64 = 0.;
    for k in 0..2 {
        let contact = add(c,scale(toward(k,c),r));
        for &f in going.iter().filter(|&&f| tangent(n[k],unit(b.faces()[f].surface.gradient(p)))) {
            for e in (0..b.edges().len()).filter(|&e| b.edges()[e].v.contains(&VertexId(v)) && m.by[e].contains(&f)
                && m.by[e].iter().any(|g| m.sides_faces[k].contains(g))) {
                let EdgeCurve::Curve(seam) = &b.edges()[e].curve else { continue };
                // how far past the seam the contact stands, `s` back along the run
                let past = |s: f64| {
                    let q = add(contact,scale(way,s));
                    let t = seam.inverse(q);
                    let w = unit(cross(seam.tangent(t),n[k]));
                    let d = dot(sub(q,seam.point(t)),w);
                    if dot(w,way) < 0. { d } else { -d }
                };
                if past(0.) <= super::on_bar(tol) { continue }
                // (the first place back from the vertex it is on the run's own face)
                let step = r/16.;
                let (mut s,mut over) = (0.,past(0.));
                loop {
                    if s >= long { return None }
                    let (s1,over1) = (s+step,past(s+step));
                    if over1 <= 0. {
                        back = back.max(crate::util::roots::bracketed_root(|x| Some(past(x)),s,over,s1,over1,1e-15*(1.+long)));
                        break;
                    }
                    (s,over) = (s1,over1);
                }
            }
        }
    }
    (back < long).then(|| add(p,scale(way,back)))
}

/// The ball of radius `r` rolled round the run of `b` nearest `at`, a `ring`, its contact walked over
/// the faces it touches: none where the run is no ring.
pub(super) fn round_ring(b: &Brep,at: V,r: f64,tol: f64) -> Option<Result<Rolled,KernelError>> {
    let m = meeting(b,at,tol).ok()?;
    let crease = ring(&m,b)?;
    Some(roll_on(b,&m,crease,r,tol))
}

/// **Whether the ball of radius `r` rolled round the run of `b` nearest `at` runs off its own faces
/// across a seam its crease does not cross** (`ring`): the crease closes on itself between two faces
/// alone, and somewhere over it the ball stands on another. The lowering asks it of a run that ends
/// nowhere, to roll it whole (`roll_whole`).
pub fn rolls_over(b: &Brep,at: V,r: f64,tol: f64) -> bool {
    let b = &*one_faced(b,tol);
    let Ok(m) = meeting(b,at,tol) else { return false };
    ring(&m,b).is_some_and(|c| apart::leaves(b,&m,&c,r,tol))
}

/// The sine under which a face cuts a run off at a shallow crease (`rolls_cut`): the ball rolls on
/// past it eight radii and more (`4 r` over the sine).
const SHALLOW_CUT: f64 = 0.5;

/// **The ball rolled along the whole smooth crease of the run of `b` nearest `at`** (`rolls_on`'s
/// whole crease): round its loop, or on past its ends to where a face cuts it off, one canal
/// (`roll_on`) — and so a run cut off at both its ends going on across no seam (`rolls_cut`) —
/// rolled once of a boundary whatever run of it asks (`Brep::kept_of`).
pub(crate) fn roll_whole(b: &Brep,at: V,r: f64,tol: f64) -> Result<std::sync::Arc<Rolled>,KernelError> {
    let (own,b) = (b,&*one_faced(b,tol));
    let (m,crease,key) = whole(b,at,r,tol)?;
    own.kept_of(key,|| roll_on(b,&m,crease,r,tol))
}

/// The whole smooth crease of the run of `b` nearest `at` (`roll_whole`), its meeting there, and
/// what its roll is kept by.
fn whole(b: &Brep,at: V,r: f64,tol: f64) -> Result<(Meeting<'_>,Crease,String),KernelError> {
    let m = meeting(b,at,tol)?;
    let crease = carried(b,&m,r,tol).filter(Crease::whole)
        .or_else(|| crease(b,&m,tol,true).ok().filter(|c| c.cut == [true,true]))
        .or_else(|| ring(&m,b))
        .ok_or_else(|| KernelError::failed(format!("the fillet of {} rolls along no whole smooth crease",m.names)))?;
    let edges: Vec<usize> = crease.links.iter().map(|l| l.edge).collect();
    let key = format!("whole {edges:?} {r:?} {tol:?}");
    Ok((m,crease,key))
}

/// What `roll_whole` keeps the roll of the run nearest `at` by: runs of one crease have one.
pub(crate) fn whole_key(b: &Brep,at: V,r: f64,tol: f64) -> Option<String> {
    whole(&one_faced(b,tol),at,r,tol).ok().map(|(_,_,key)| key)
}

/// `piece` less what each of `trims` cuts off (`trimmed`) within each box `near` (its two corners:
/// about the trim's vertex, or reaching on past it), and nothing of it farther off.
/// What a trim cuts off within its box is the box on the far side of each of its cuts, each cut
/// straight from the cube (the cube less what the trim keeps of it would be a difference of two
/// solids flush over five faces); a section's, kept only within its reach, is the cube less what
/// the trim keeps of it.
pub(super) fn trimmed_near(mut piece: Brep,trims: &[Trim],near: &[[V;2]]) -> Result<Brep,KernelError> {
    use crate::boolean::{combined,Op};
    let said = |m: KernelError| m.saying(|m| format!("a fillet's run cannot be cut off where it ends: {m}"));
    let far = |c: &Cut| match c {
        Cut::Plane {o,keep} => Some(Cut::Plane {o:*o,keep:keep.map(|x| -x)}),
        Cut::Solid {surface,inside} => Some(Cut::Solid {surface:surface.clone(),inside:!inside}),
        Cut::Sheet {surface,keep} => Some(Cut::Sheet {surface:surface.clone(),keep:-keep}),
        Cut::Section {..} => None,
    };
    for (t,&[lo,hi]) in trims.iter().zip(near) {
        let cube = crate::build::block(lo,hi)?;
        let aways: Vec<Brep> = match t.cuts.iter().map(far).collect::<Option<Vec<Cut>>>() {
            Some(fars) => fars.into_iter().map(|c| super::trimmed(cube.clone(),&[Trim {vertex:t.vertex,o:t.o,cuts:vec![c]}]))
                .collect::<Result<_,_>>()?,
            None => {
                let kept = super::trimmed(cube.clone(),std::slice::from_ref(t))?;
                vec![combined(&cube,&kept,Op::Cut,0.).map_err(said)?]
            }
        };
        for away in aways {
            if away.faces().is_empty() { continue }
            piece = combined(&piece,&away,Op::Cut,0.).map_err(said)?;
        }
    }
    Ok(piece)
}

/// **`b` as the ball rolled along a whole crease reads it** (`fit::on_nets`), its faces on one plane
/// that meet edge to edge one face (`boolean::planes_joined`) and the edges parted there one edge: a
/// side a Boolean left in pieces is one face to the ball, and a line drawn over it no end of a run.
/// `b` as it is where joining them is refused.
fn one_faced(b: &Brep,tol: f64) -> std::sync::Arc<Brep> {
    let b = &*crate::fit::on_nets(b);
    b.kept_of(format!("one-faced {tol:?}"),|| {
        let joined = crate::boolean::planes_joined(b,crate::tolerant::Tol::new(tol))?;
        Ok(if joined.faces().len() == b.faces().len() { joined } else { crate::boolean::rejoined(joined.compacted()) })
    }).unwrap_or_else(|_| std::sync::Arc::new(b.clone()))
}
