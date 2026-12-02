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
//! Built where the crease comes to nothing at both its ends, its two sides turning tangent to one
//! another there (a cross's inside corner between its bars' rounds of their top edges, thinning to
//! nothing at the top face): the canal closes on a point there, its arc of no turn. A run carried
//! across a seam and cut off by a face at an end is not built yet.
use super::*;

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

/// The two faces' outward normals at `p` one (either way): `1 - |n·m|` within a millionth, a
/// seam's normals read where its faces meet tangent.
fn tangent_at(b: &Brep,f: usize,g: usize,p: V) -> bool {
    let (n,m) = (unit(b.faces[f].outward_gradient(p)),unit(b.faces[g].outward_gradient(p)));
    1.-dot(n,m) <= 1e-6
}

/// **The smooth crease a run is one stretch of** (`roll_on`): the run walked on across each vertex
/// where both its faces go on tangent into others, to where its two sides turn tangent to one
/// another at both ends; in order from its end of the lesser vertex, its side of the lesser face
/// first, whichever run of it is asked; where each side changes face, and each side's faces in turn.
/// Refused where the crease is cut off by a face at an end, closes round a loop, branches, or goes
/// on across no seam.
struct Crease { links: Vec<Link>,ends: [u32;2],changes: [Vec<Change>;2],side_faces: [Vec<usize>;2] }

/// The vertex link `l` is walked to (`last`) or from.
fn end_of(b: &Brep,l: &Link,last: bool) -> u32 { let v = b.edges[l.edge].v; if l.back == last { v[0] } else { v[1] } }

fn crease(b: &Brep,m: &Meeting) -> Result<Crease,String> {
    let names = &m.names;
    if m.stops.len() != 2 {
        return Err(format!("the fillet of {names} runs on across a seam round a loop that closes, which is not built yet"))
    }
    // which side a face of the run's own is on
    let side_of = |f: usize| (0..2).find(|&k| m.sides_faces[k].contains(&f));
    // **the run in order**, from its first stop to its second, each edge with its two faces
    let mut links: Vec<Link> = Vec::new();
    let mut tip = m.stops[0];
    let mut left = m.chain.clone();
    while let Some(i) = left.iter().position(|&e| b.edges[e].v.contains(&tip)) {
        let e = left.remove(i);
        let ed = &b.edges[e];
        let back = ed.v[1] == tip && ed.v[0] != tip;
        let [x,y] = [m.uses[e][0].0,m.uses[e][1].0];
        let faces = if side_of(x) == Some(0) { [x,y] } else { [y,x] };
        links.push(Link {edge:e,faces,back});
        tip = ed.v[usize::from(!back)];
    }
    // **on across each end**: at its vertex, the crease goes on along the one edge whose faces go
    // on tangent from each side (a side's own face where its seam does not start there), and ends
    // where the two sides turn tangent to one another
    let end_of = |l: &Link,last: bool| end_of(b,l,last);
    let mut ends: [u32;2] = [0,0];
    for forward in [true,false] {
        loop {
            let last = if forward { *links.last().unwrap() } else { links[0] };
            let v = end_of(&last,forward);
            let p = b.vertices[v as usize].p;
            if tangent_at(b,last.faces[0],last.faces[1],p) {
                ends[usize::from(forward)] = v;
                break;
            }
            // the faces at `v` going on from each side, the side's own face among them
            let at_v: Vec<usize> = (0..b.edges.len()).filter(|&e| b.edges[e].v.contains(&v)).collect();
            let faces_at: std::collections::BTreeSet<usize> = at_v.iter().flat_map(|&e| m.by[e].iter().copied()).collect();
            let going = |k: usize| -> Vec<usize> {
                faces_at.iter().copied().filter(|&g| g == last.faces[k] || tangent_at(b,last.faces[k],g,p)).collect()
            };
            let [ga,gb] = [going(0),going(1)];
            if let Some(&g) = faces_at.iter().find(|g| !ga.contains(g) && !gb.contains(g)) {
                return Err(format!("the fillet of {names} runs on across a seam to where `{}` cuts it off, which is not \
                    built yet: a run carried across a seam is built where its crease comes to nothing at both ends",
                    b.faces[g].name))
            }
            let next: Vec<(usize,[usize;2])> = at_v.iter().copied().filter(|&e| e != last.edge).filter_map(|e| {
                let [x,y] = match m.by[e][..] { [x,y] if x != y => [x,y],_ => return None };
                if ga.contains(&x) && gb.contains(&y) { Some((e,[x,y])) }
                else if ga.contains(&y) && gb.contains(&x) { Some((e,[y,x])) } else { None }
            }).collect();
            let [(e,faces)] = next[..] else {
                return Err(format!("the fillet of {names} runs on across a seam at {p:?}, where its crease goes on along \
                    {} edges, not one",next.len()))
            };
            if links.iter().any(|l| l.edge == e) {
                return Err(format!("the fillet of {names} runs on across its seams round a loop that closes, which is \
                    not built yet"))
            }
            let ed = &b.edges[e];
            let back = if forward { ed.v[1] == v && ed.v[0] != v } else { ed.v[0] == v && ed.v[1] != v };
            let link = Link {edge:e,faces,back};
            if forward { links.push(link) } else { links.insert(0,link) }
        }
    }
    // **one piece, whichever run it is asked of**: the crease walked from its end of the lesser
    // vertex, its side of the lesser face first, so every run of one crease (each a region of its
    // own to the lowering) rolls the one canal and their pieces lie on one surface where they meet
    if ends[0] > ends[1] {
        links.reverse();
        for l in &mut links { l.back = !l.back }
        ends.swap(0,1);
    }
    if links[0].faces[0] > links[0].faces[1] {
        for l in &mut links { l.faces.swap(0,1) }
    }
    // where a side goes on into another face: the seam between them at the vertex the links share
    let mut changes: [Vec<Change>;2] = [Vec::new(),Vec::new()];
    for w in links.windows(2) {
        let v = end_of(&w[0],true);
        for k in 0..2 {
            let (from,into) = (w[0].faces[k],w[1].faces[k]);
            if from == into { continue }
            let seam = (0..b.edges.len()).find(|&e| b.edges[e].v.contains(&v) && m.by[e].contains(&from) && m.by[e].contains(&into))
                .ok_or_else(|| format!("the fillet of {names} goes on from `{}` into `{}` along no seam",
                    b.faces[from].name,b.faces[into].name))?;
            changes[k].push(Change {vertex:v,seam,into});
        }
    }
    let faces_of = |k: usize| -> Vec<usize> {
        let mut fs = vec![links[0].faces[k]];
        fs.extend(changes[k].iter().map(|c| c.into));
        fs
    };
    let side_faces = [faces_of(0),faces_of(1)];
    // (a side's face changing only across a seam: one face of a side the crease leaves and comes
    // back to is no strip of one face)
    for k in 0..2 {
        if (1..side_faces[k].len()).any(|i| side_faces[k][..i].contains(&side_faces[k][i])) {
            return Err(format!("the fillet of {names} goes on across a seam back onto a face it left"))
        }
    }
    if side_faces.iter().all(|fs| fs.len() == 1) {
        return Err(format!("the fillet of {names} goes on across no seam"))
    }
    Ok(Crease {links,ends,changes,side_faces})
}

/// `roll` along a crease that runs on tangent across its vertices, the ball's contacts crossing
/// the seams there in other sections than the vertices' (see the module).
pub(super) fn roll_on(b: &Brep,at: V,r: f64,tol: f64) -> Result<Rolled,String> {
    let m = meeting(b,at,tol)?;
    let names = m.names.clone();
    let concave = m.concave;
    let Crease {links,ends,changes,side_faces} = crease(b,&m)?;
    let end_of = |l: &Link,last: bool| end_of(b,l,last);
    // a face's offset toward the ball, and the way from the ball's centre to its contact with it
    let side = |f: usize| { let out = if b.faces[f].reversed { -1. } else { 1. }; if concave { out } else { -out } };
    let offset = |f: usize| -> Result<Surface,String> {
        if !b.faces[f].surface.has_parallel() {
            return Err(format!("`{}` ({}) has no offset read yet, so no ball rolls on it",b.faces[f].name,b.faces[f].surface.kind()))
        }
        match b.faces[f].surface.parallel(side(f)*r,tol) {
            Some(Offset::Surface(s)) => Ok(s),
            _ => Err(format!("the ball of {names} of radius {r} closes `{}`'s offset onto a curve or a point: a ball \
                standing still is not rolled on across a seam",b.faces[f].name)),
        }
    };
    let toward = |o: &Surface,f: usize,c: V| scale(unit(o.gradient(c)),-side(f));
    // the ball's centre over each end, `r` off both faces there (they are tangent, so from either)
    let centre_over = |v: u32,f: usize| -> Result<V,String> {
        let p = b.vertices[v as usize].p;
        Ok(sub(p,scale(toward(&offset(f)?,f,p),r)))
    };
    let c_start = centre_over(ends[0],links[0].faces[0])?;
    let c_end = centre_over(ends[1],links.last().unwrap().faces[0])?;
    // the crease's way at its start, into the run
    let crease_way = |l: &Link,at_end: bool| -> Result<V,String> {
        let ed = &b.edges[l.edge];
        let EdgeCurve::Curve(c) = &ed.curve else { return Err(format!("{names} meet at a point")) };
        let t = if l.back == at_end { ed.t[0] } else { ed.t[1] };
        Ok(scale(unit(c.tangent(t)),if l.back { -1. } else { 1. }))
    };
    let size = b.size();
    // **each seam's side**: from the seam toward the face going on, square to it in the faces'
    // common tangent plane, read off the crease's way across it at its vertex
    struct Seam { curve: Curve,sign: f64,from: usize }
    let seams: [Vec<Seam>;2] = {
        let mut out: [Vec<Seam>;2] = [Vec::new(),Vec::new()];
        for k in 0..2 {
            for (i,c) in changes[k].iter().enumerate() {
                let EdgeCurve::Curve(curve) = &b.edges[c.seam].curve else {
                    return Err(format!("the fillet of {names} goes on across a seam of no curve"))
                };
                let from = side_faces[k][i];
                let p = b.vertices[c.vertex as usize].p;
                let t = curve.inverse(p);
                let w = cross(curve.tangent(t),b.faces[from].outward_gradient(p));
                let li = links.iter().position(|l| end_of(l,true) == c.vertex).unwrap();
                let way = crease_way(&links[li],true)?;
                let sign = if dot(w,way) > 0. { 1. } else { -1. };
                if dot(unit(w),way).abs() < 1e-6 {
                    return Err(format!("the crease of {names} runs along a seam it goes on across"))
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
        let w = unit(cross(s.curve.tangent(t),b.faces[s.from].outward_gradient(at)));
        s.sign*dot(sub(q,at),w)
    };
    // **the ball's stretches**: from the start, on each pair's offsets' meeting, to where a contact
    // crosses its side's next seam, or to the end
    let mut stretches: Vec<Stretch> = Vec::new();
    let mut at_face = [0usize,0usize];
    let (mut c,mut way) = (c_start,crease_way(&links[0],false)?);
    let step = r/16.;
    let most = (64.*size/step) as usize;
    loop {
        let faces = [side_faces[0][at_face[0]],side_faces[1][at_face[1]]];
        let (oa,ob) = (offset(faces[0])?,offset(faces[1])?);
        let onto = super::super::geom::Traced::new(oa.clone(),ob.clone(),Vec::new(),false);
        // the offsets' meeting through `c`, the one going on along `way` there
        let curves = match super::super::ssi::intersect(&oa,&ob,tol) {
            super::super::ssi::Ssi::Curves(cs) => cs,
            super::super::ssi::Ssi::Same => return Err(format!("{names} lie on one surface")),
            super::super::ssi::Ssi::Traced => {
                let grow = 4.*r+size;
                let (lo,hi) = b.bounds();
                super::super::ssi::trace(&oa,&ob,&[c],lo.map(|x| x-grow),hi.map(|x| x+grow),tol)
                    .map_err(|e| format!("the ball of {names} rolls nowhere: {e:?}"))?
            }
        };
        let near = |cv: &Curve| { let t = cv.inverse(c); (distance(cv.point(t),c),t) };
        let bar = 1e-6*(1.+norm(c));
        let (curve,t0,dir) = curves.into_iter().filter_map(|cv| {
            let (off,t) = near(&cv);
            if off > bar.max(1e3*tol) { return None }
            let d = cv.tangent(t);
            let along = dot(unit(d),way);
            Some((cv,t,along))
        }).max_by(|x,y| x.2.abs().total_cmp(&y.2.abs()))
            .map(|(cv,t,along)| (cv,t,if along < 0. { -1. } else { 1. }))
            .ok_or_else(|| format!("the ball of {names} rolls off its offsets' meeting"))?;
        let centre = |t: f64| curve.point(t);
        let contacts = |c: V| [add(c,scale(toward(&oa,faces[0],c),r)),add(c,scale(toward(&ob,faces[1],c),r))];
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
                        return Err(format!("the ball of {names} misses the end of its run"))
                    }
                    found = Some((te,[false,false]));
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
            return Err(format!("the ball of {names} rolls on and never reaches its run's end"))
        };
        let guide = match &curve {
            Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) => None,
            _ => Some(smooth_guide(&curve,t0,t_out-t0).ok_or("the spine could not be read smoothly")?),
        };
        stretches.push(Stretch {faces,onto,curve:curve.clone(),t:[t0,t_out],guide});
        if !switch.iter().any(|&s| s) { break }
        c = curve.point(t_out);
        way = scale(unit(curve.tangent(t_out)),dir);
        for k in 0..2 { if switch[k] { at_face[k] += 1 } }
    }
    // **the run's parameter**: each stretch over a share of `[0, 1]` as long as it is
    let lengths: Vec<f64> = stretches.iter().map(|s| (0..64).map(|i| distance(s.centre(i as f64/64.),
        s.centre((i+1) as f64/64.))).sum::<f64>()).collect();
    let total: f64 = lengths.iter().sum();
    let mut bounds = vec![0.];
    for l in &lengths { bounds.push(bounds.last().unwrap()+l/total); }
    *bounds.last_mut().unwrap() = 1.;
    let breaks: Vec<f64> = bounds[1..bounds.len()-1].to_vec();
    let stretch_at = |u: f64| -> (usize,f64) {
        let u = u.clamp(0.,1.);
        let i = (0..stretches.len()).find(|&i| u <= bounds[i+1]).unwrap_or(stretches.len()-1);
        (i,(u-bounds[i])/(bounds[i+1]-bounds[i]))
    };
    let frames = std::cell::RefCell::new(std::collections::BTreeMap::<u64,(V,[V;2])>::new());
    let frame_at = |u: f64| -> (V,[V;2]) {
        let u = u.clamp(0.,1.);
        if let Some(&f) = frames.borrow().get(&u.to_bits()) { return f }
        let (i,s) = stretch_at(u);
        let st = &stretches[i];
        let c = if u == 0. { c_start } else if u == 1. { c_end } else { st.centre(s) };
        let f = (c,[toward(&st.onto.a,st.faces[0],c),toward(&st.onto.b,st.faces[1],c)]);
        frames.borrow_mut().insert(u.to_bits(),f);
        f
    };
    // how far the corner stands from the centre at most (`corner_reach`), the arc turning through
    // nothing at the ends alone, where the crease comes to nothing
    let mut reach: f64 = r;
    for k in 1..256 {
        let (_,e) = frame_at(k as f64/256.);
        let w = dot(e[0],e[1]).clamp(-1.,1.).acos();
        if !(w > 0. && w < std::f64::consts::PI-MIN_TURN) {
            return Err(format!("the ball between {names} wedges flat somewhere along their meeting"));
        }
        reach = reach.max(r/(0.5*w).cos());
    }
    let bar = tol.max(1e-7*size);
    let Canal {net,err:net_err,spine,spine_err,contacts} =
        canal_fitted(&|u| { let (c,e) = frame_at(u); (c,e,r) },tol,size,&breaks).ok_or("the canal could not be fitted")?;
    if net_err > bar { return Err(format!("the canal between {names} misses its fit by {net_err:e}")) }
    if spine_err > bar { return Err(format!("the spine between {names} misses its fit by {spine_err:e}")) }
    // **the piece**: the canal, closing on a point at each end, and on each face of each side the
    // strip between the crease, its seams and the contact
    let [[u0,u1],[v0,v1]] = net.domain();
    let at_u = |u: f64| u0+(u1-u0)*u;
    let last_v = net.poles[0].len()-1;
    let mut out = Brep::default();
    let chain: Vec<usize> = links.iter().map(|l| l.edge).collect();
    let (copied,run) = copy_run(b,&chain,&mut out);
    let point_ends = [copied[&ends[0]],copied[&ends[1]]];
    // each side's switches along the run: the bounds where its face changes
    let switches: [Vec<f64>;2] = {
        let mut out: [Vec<f64>;2] = [Vec::new(),Vec::new()];
        for i in 1..stretches.len() {
            for k in 0..2 { if stretches[i].faces[k] != stretches[i-1].faces[k] { out[k].push(bounds[i]) } }
        }
        out
    };
    let mut seam_edges: [Vec<Option<usize>>;2] = [Vec::new(),Vec::new()];
    let mut contact_edges: [Vec<(u32,[f64;2])>;2] = [Vec::new(),Vec::new()];
    for k in 0..2 {
        let mut prev = (point_ends[0],at_u(0.));
        for (i,&u) in switches[k].iter().enumerate() {
            let x = net.point(at_u(u),[v0,v1][k]);
            let change = &changes[k][i];
            let v = copied[&change.vertex];
            let vp = b.vertices[change.vertex as usize].p;
            // the contact crossing the seam at the crease's vertex itself: no seam between them
            let (xv,seam) = if distance(x,vp) <= 1e3*tol.max(1e-12*(1.+norm(vp))) { (v,None) } else {
                let xv = out.vertex(x);
                let EdgeCurve::Curve(curve) = &b.edges[change.seam].curve else { unreachable!() };
                let (tv,tx) = (curve.inverse(vp),curve.inverse(x));
                let e = if tv <= tx { out.edge(EdgeCurve::Curve(curve.clone()),[tv,tx],[v,xv]) }
                    else { out.edge(EdgeCurve::Curve(curve.clone()),[tx,tv],[xv,v]) };
                (xv,Some(e as usize))
            };
            let e = out.edge(EdgeCurve::Curve(column(&net,[0,last_v][k])),[prev.1,at_u(u)],[prev.0,xv]);
            contact_edges[k].push((e,[prev.1,at_u(u)]));
            seam_edges[k].push(seam);
            prev = (xv,at_u(u));
        }
        let e = out.edge(EdgeCurve::Curve(column(&net,[0,last_v][k])),[prev.1,at_u(1.)],[prev.0,point_ends[1]]);
        contact_edges[k].push((e,[prev.1,at_u(1.)]));
    }
    let caps = point_ends.map(|v| out.edge(EdgeCurve::Degenerate,[v0,v1],[v,v]));
    surface_face_of(&mut out,&net,[&contact_edges[0],&contact_edges[1]],caps,None);
    for k in 0..2 {
        for (i,&f) in side_faces[k].iter().enumerate() {
            // the crease's edges on this face, its seams at either end, its stretch of the contact
            let mut es: Vec<usize> = links.iter().zip(&run).filter(|(l,_)| l.faces[k] == f).map(|(_,&e)| e).collect();
            if i > 0 { es.extend(seam_edges[k][i-1]) }
            if i < seam_edges[k].len() { es.extend(seam_edges[k][i]) }
            es.push(contact_edges[k][i].0 as usize);
            let (edges,vertices) = (&out.edges,&out.vertices);
            let pts: Vec<V> = es.iter().flat_map(|&e| { let ed = &edges[e];
                (0..8).map(move |j| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*j as f64/8.,vertices)) }).collect();
            let surface = reframed(&b.faces[f].surface,&pts);
            let reversed = b.faces[f].reversed != concave;
            let l = closed_loop(&out,&es,&surface)?;
            out.faces.push(Face {surface,reversed,loops:vec![turned(l.coedges,(l.area > 0.) == reversed)],
                name:["a","b"][k].into()});
        }
    }
    out.measure_tolerances();
    for es in &contact_edges { for &(e,_) in es { let ed = &mut out.edges[e as usize]; ed.tol = ed.tol.max(net_err) } }
    out.check(10.*tol.max(net_err))?;
    // what the Booleans after it know of its canal: its contact with each analytic face's surface,
    // the stretch of the contact on that face
    let canal = out.faces.iter().map(|f| &f.surface).find(|s| matches!(s,Surface::BSpline(_,n) if **n == net)).cloned();
    if let Some(canal) = canal {
        let analytic = |s: &Surface| matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..)
            | Surface::Sphere(..) | Surface::Torus(..));
        for k in 0..2 {
            for (i,&f) in side_faces[k].iter().enumerate() {
                let s = &b.faces[f].surface;
                if !analytic(s) { continue }
                let piece = contacts[k].segment(contact_edges[k][i].1);
                out.given.push(super::super::boolean::Given {surfaces:[canal.clone(),s.clone()],
                    curves:vec![Curve::BSpline(Arc::new(piece))],touches:Vec::new()});
            }
        }
        // and a face at an end tangent to both sides there (the top face where a crease between its
        // rounds comes to nothing): the canal touches it at that end alone, its ball's foot
        for (j,&v) in ends.iter().enumerate() {
            let p = b.vertices[v as usize].p;
            let at_end = links[[0,links.len()-1][j]].faces;
            let others: std::collections::BTreeSet<usize> = (0..b.edges.len()).filter(|&e| b.edges[e].v.contains(&v))
                .flat_map(|e| m.by[e].iter().copied()).filter(|g| !at_end.contains(g)).collect();
            for g in others {
                let s = &b.faces[g].surface;
                if !analytic(s) || !tangent_at(b,at_end[0],g,p) { continue }
                if out.given.iter().any(|x| x.surfaces[1] == *s && x.curves.is_empty()) { continue }
                out.given.push(super::super::boolean::Given {surfaces:[canal.clone(),s.clone()],curves:Vec::new(),
                    touches:vec![p]});
            }
        }
    }
    Ok(Rolled {piece:out,chain,spine,contacts,concave,r,reach,trims:Vec::new()})
}

/// **Whether the ball rolled along the run of `b` nearest `at` goes on across a seam** (`roll`,
/// then `roll_on`): an end of the run where a side goes on tangent into another face, the ball's
/// contact there crossing the seam in another section than the vertex's (`seam_aligned` refusing),
/// and its crease coming to nothing at both ends (`crease`): one a face cuts off is left to the
/// ends' own constructions, as before. The lowering asks it of a run before it builds one piece of its own (`Rolled`), so that each run
/// of a smooth crease is that crease's one piece cut at its own ends.
pub fn rolls_on(b: &Brep,at: V,r: f64,tol: f64) -> bool {
    let Ok(m) = meeting(b,at,tol) else { return false };
    let [Some(Offset::Surface(oa)),Some(Offset::Surface(ob))] = [0,1].map(|k| m.surfaces[k].parallel(m.sides[k]*r,tol))
        else { return false };
    let onto = super::super::geom::Traced::new(oa,ob,Vec::new(),false);
    let toward = |k: usize,c: V| scale(unit([&onto.a,&onto.b][k].gradient(c)),-m.sides[k]);
    let sides: Vec<usize> = m.sides_faces.iter().flatten().copied().collect();
    let misaligned = m.stops.iter().any(|&v| {
        let p = b.vertices[v as usize].p;
        let n = [0,1].map(|k| scale(toward(k,p),-1.));
        // (a crease coming to nothing, its two sides tangent there, goes on across nothing)
        if tangent(n[0],n[1]) { return false }
        let c = onto.project(across(p,n,r));
        let e = [toward(0,c),toward(1,c)];
        others_at(b,&m.by,&sides,v).into_iter().any(|f| {
            let g = unit(b.faces[f].surface.gradient(p));
            (0..2).any(|k| tangent(n[k],g)
                && seam_aligned(b,&m.uses,&m.sides_faces[k],f,v,add(c,scale(e[k],r)),tol,&m.names).is_err())
        })
    });
    // (and only a crease that comes to nothing at both ends: one a face cuts off is the ends'
    // own to build, a ball standing there or the run cut at its section)
    misaligned && crease(b,&m).is_ok()
}

/// Whether the run through `at` goes on across its faces' seams to where its crease comes to
/// nothing at both ends (`crease`): where `roll_on` builds rather than refuses.
pub(super) fn carries_on(b: &Brep,at: V,tol: f64) -> bool {
    meeting(b,at,tol).is_ok_and(|m| crease(b,&m).is_ok())
}
