//! **Faces drafted** (brep-bench's `draft/` cases; OCCT's `BRepOffsetAPI_DraftAngle` studied for
//! what is asked, not how): faces of a solid turned about where they cross a neutral plane until
//! they lean from a pull direction by an angle, the faces round them run on or trimmed to meet them.
//!
//! **What a face drafted is.** The neutral plane stands square to the pull through a point given.
//! A face drafted by `a` keeps the curve where it crosses that plane, and leans there from the pull
//! by `a`, its outward normal turned toward the pull: a positive draft takes a side into its
//! material as it rises along the pull (a boss narrows, a hole and a pocket widen toward their
//! openings), a negative one out of it. A plane is turned about its neutral line to the plane
//! through that line whose normal is its own, square to the pull, turned toward the pull by `a`; a
//! cylinder about an axis along the pull is the cone through its circle at the neutral plane whose
//! rulings lean `a` from its axis. Faces on one surface are drafted as one. A draft **parted** at
//! the neutral plane drafts each side away from it, the side behind the plane as pulled back
//! along the pull (a forging's sides at its die's parting line): each face then has two drafted
//! surfaces, one each side, meeting in a crease along the neutral line; else every side is pulled
//! one way, and a face the plane crosses leans out behind it where it leans in past it.
//!
//! **As a set.** As a face turns it sweeps the wedge between its surface and its drafted one, as
//! far across as its edges reach: each edge stays on the face round it there, which for a face
//! round it not drafted is that face's own surface run on past it, and for one drafted that face's
//! drafted surface. So the solid, each drafted surface over the whole of the solid's reach, and
//! each face round a drafted one run on (`defeature::run_on`, `defeature::sheet`) part space into
//! cells (`boolean::arrangement`); a drafted face's **wedge** is every cell on the material side of
//! its surface and outside its drafted one (or the reverse), reached from a piece of the face
//! across nothing that bounds the wedge's sides — no face of the solid, not the face's drafted
//! surface, and neither the drafted surface of a face round it nor a face round it run on. A
//! cell is in the wedge where a point inside the piece of the complex it is reached across is (and
//! a piece of the face moves the cell behind it where the piece stands outside the drafted surface,
//! the cell in front where inside), so a cell several wedges share — four sides leaning out make
//! one ring round the box — is read through each face's own pieces. Parted, each side's wedge is
//! read on its side of the neutral plane alone. The
//! result is the solid less every wedge taken into it and with every wedge taken out of it: a side
//! leaning in, the material between it and its plane given up; leaning out, the air taken in, the
//! faces round it run on to close over it. Where the neutral plane crosses a face its wedge is two,
//! one in and one out. Nothing is classified by shape: where drafted sides close over a top and
//! meet in a ridge, the cells past the ridge lie in both sides' wedges and go with them.
//!
//! **Refused**, naming the face: a face whose surface is not a plane or a cylinder about an axis
//! along the pull, a face square to the pull (it has no neutral line), a draft of a right angle or
//! more, and a face whose wedge reaches no bound — the faces round it, run on as far as the sheets
//! reach, do not close it.
use std::collections::{BTreeMap,BTreeSet};

use super::boolean::{arrangement,face_parameters,members,selection_by};
use super::defeature::{laid_between,named,run_on,sheet};
use super::fillet::one_surface;
use super::geom::{Frame,Surface,V};
use super::mesh::mesh_with;
use super::topo::Brep;
use super::{KernelError,Kind};
use crate::util::fmath::Det;
use crate::util::space::{add,cross,dot,norm,scale,sub,unit};

/// **A draft**: the pull direction, a point of the neutral plane (which stands square to the
/// pull), and the angle a drafted face leans from the pull (radians; positive into its material
/// as it rises along the pull).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Draft {
    pub pull: V,pub neutral: V,pub angle: f64,
    /// Each side of the neutral plane drafted away from it — the side past it along the pull as
    /// pulled along it, the side behind it as pulled back — as a forging's sides part at its die's
    /// parting line; else every side as pulled along the pull, leaning out behind the plane where
    /// it leans in past it.
    pub parted: bool,
}

/// **`solid` with `faces` drafted** as `draft` says (the module's account), to `tol`.
pub fn drafted(solid: &Brep,faces: &[usize],draft: &Draft,tol: f64) -> Result<Brep,KernelError> {
    let failed = |m: String| KernelError::new(Kind::Failed,m);
    let turned: BTreeSet<usize> = faces.iter().copied().collect();
    if turned.is_empty() || draft.angle == 0. { return Ok(solid.clone()) }
    if let Some(&f) = turned.iter().find(|&&f| f >= solid.faces.len()) {
        return Err(failed(format!("there is no face {f} to draft: the solid has {}",solid.faces.len())))
    }
    if !(draft.angle.abs() < std::f64::consts::FRAC_PI_2) {
        return Err(failed(format!("a draft of {:.4}° leans a face as far as the pull's square or past it",draft.angle.to_degrees())))
    }
    if !(norm(draft.pull) > 0.) { return Err(failed("a draft's pull has no direction".into())) }
    let pull = unit(draft.pull);
    // the faces drafted, a class for each surface they lie on (facing one way), each class's
    // drafted surface; and the faces round them, a class for each surface, each run on
    let classes = |set: &BTreeSet<usize>| {
        let mut classes: Vec<Vec<usize>> = Vec::new();
        for &f in set {
            let face = &solid.faces[f];
            match classes.iter_mut().find(|c| solid.faces[c[0]].reversed == face.reversed && one_surface(solid,c[0],f,tol)) {
                Some(c) => c.push(f),
                None => classes.push(vec![f]),
            }
        }
        classes
    };
    let drafted_classes = classes(&turned);
    // each class's drafted surfaces, a **lean** each: one, or, parted, one for each side of the
    // neutral plane (past it along the pull, `Some(true)`) — its class, its side, its surface
    let halves: &[Option<bool>] = if draft.parted { &[Some(true),Some(false)] } else { &[None] };
    let mut leans: Vec<(usize,Option<bool>,Surface)> = Vec::new();
    for (i,c) in drafted_classes.iter().enumerate() {
        let face = &solid.faces[c[0]];
        for &half in halves {
            let pulled = if half == Some(false) { scale(pull,-1.) } else { pull };
            let s = leaned(&face.surface,face.reversed,pulled,draft.neutral,draft.angle)
                .map_err(|m| failed(format!("{} drafted: {m}",named(face))))?;
            leans.push((i,half,s));
        }
    }
    let uses = solid.uses();
    let mut round: BTreeSet<usize> = BTreeSet::new();
    // each class's faces round it, by face
    let mut beside: Vec<BTreeSet<usize>> = vec![BTreeSet::new();drafted_classes.len()];
    for u in &uses {
        for &(f,..) in u {
            let Some(i) = drafted_classes.iter().position(|c| c.contains(&f)) else { continue };
            for &(g,..) in u { if !drafted_classes[i].contains(&g) { beside[i].insert(g); } }
            round.extend(u.iter().map(|&(g,..)| g).filter(|g| !turned.contains(g)));
        }
    }
    let round_classes = classes(&round);
    // the sheets: each drafted surface, then each face round them run on, over the solid's reach
    // and half its size again
    let size = solid.size();
    let (lo,hi) = solid.bounds();
    let grow = size/2.;
    let reach: Vec<V> = (0..8).map(|k| [0,1,2].map(|i| if k>>i & 1 == 1 { hi[i]+grow } else { lo[i]-grow })).collect();
    let mut sheets: Vec<Brep> = Vec::new();
    for (i,_,s) in &leans {
        let c = &drafted_classes[*i];
        let face = &solid.faces[c[0]];
        // the drafted surface's parameters where the face's own points stand on it
        let own: Vec<[[f64;2];2]> = c.iter().map(|&f| {
            let [u,v] = face_parameters(solid,f);
            let at = face.surface.point([(u[0]+u[1])/2.,(v[0]+v[1])/2.]);
            let [a,b] = s.inverse(at);
            [[a,a],[b,b]]
        }).collect();
        let [u,v] = run_on(s,&own,&reach,size).map_err(|m| failed(format!("{} drafted: {m}",named(face))))?;
        let mut b = sheet(s,face.reversed,u,v).map_err(|m| failed(format!("{} drafted: {m}",named(face))))?;
        b.faces[0].name = face.name.clone();
        sheets.push(b);
    }
    for c in &round_classes {
        let face = &solid.faces[c[0]];
        let own: Vec<[[f64;2];2]> = c.iter().map(|&f| face_parameters(solid,f)).collect();
        let [u,v] = run_on(&face.surface,&own,&reach,size).map_err(|m| failed(format!("{} round the faces drafted: {m}",named(face))))?;
        let mut b = sheet(&face.surface,face.reversed,u,v).map_err(|m| failed(format!("{} run on: {m}",named(face))))?;
        b.faces[0].name = face.name.clone();
        sheets.push(b);
    }
    let n = leans.len();
    let mut operands: Vec<&Brep> = vec![solid];
    operands.extend(sheets.iter());
    let complex = arrangement(&operands,tol).map_err(failed)?;
    let inside = members(&complex,&[solid],tol).map_err(failed)?;
    let cells = complex.cells().map_err(failed)?;
    // which class a face of the solid is drafted in or run on in
    let drafted_in = |f: usize| drafted_classes.iter().position(|c| c.contains(&f));
    let round_in = |f: usize| round_classes.iter().position(|c| c.contains(&f));
    // what bounds lean l's wedge: a face of the solid, its class's own drafted surfaces, and a face
    // round it, run on or drafted
    let bounds = |l: usize,f: usize| complex.origins[f].iter().any(|o| match o.operand {
        0 => true,
        k if k <= n => {
            let (i,j) = (leans[l].0,leans[k-1].0);
            i == j || drafted_classes[j].iter().any(|g| beside[i].contains(g))
        }
        k => round_classes[k-1-n].iter().any(|g| beside[leans[l].0].contains(g)),
    });
    // which side of the neutral plane a point stands on: past it along the pull or not, or on it
    let past = |p: V| { let h = dot(sub(p,draft.neutral),pull); (h.abs() > tol).then_some(h > 0.) };
    // which side of lean l's wedge a point stands in: into the material (`Some(true)`), out of it
    // (`Some(false)`), or neither (or on the other side of the neutral plane from a half's)
    let side = |l: usize,p: V| -> Option<bool> {
        let (i,half,ref s) = leans[l];
        if half.is_some() && past(p) != half { return None }
        let face = &solid.faces[drafted_classes[i][0]];
        let out = if face.reversed { -1. } else { 1. };
        let (was,is) = (face.surface.implicit(p)*out,s.implicit(p)*out);
        if was < 0. && is > 0. { Some(true) } else if was > 0. && is < 0. { Some(false) } else { None }
    };
    // a point inside each piece of the complex asked about (`piece_point`), read once
    let mut points: BTreeMap<usize,Option<V>> = BTreeMap::new();
    let mut point = |f: usize| -> Option<V> { *points.entry(f).or_insert_with(|| piece_point(&complex.b,f,size)) };
    let mut flipped = vec![false;cells.len()];
    for l in 0..n {
        // each piece of the class's faces (on the lean's side) outside its drafted surface gives up
        // the material behind it, and each inside takes in the air in front of it: the cell there
        // is in the wedge
        let (i,half,ref s) = leans[l];
        let mut seen: BTreeSet<usize> = BTreeSet::new();
        let mut todo: Vec<(usize,bool)> = Vec::new();
        let face = &solid.faces[drafted_classes[i][0]];
        let out = if face.reversed { -1. } else { 1. };
        for f in 0..complex.b.faces.len() {
            if !complex.origins[f].iter().any(|o| o.operand == 0 && drafted_in(o.face) == Some(i)) { continue }
            let Some(p) = point(f) else { continue };
            if half.is_some() && past(p) != half { continue }
            let is = s.implicit(p)*out;
            if is.abs() <= tol { continue }
            let into = is > 0.;
            for c in complex.sides(f).map_err(failed)? {
                if c != 0 && inside[c][0] == into && seen.insert(c) { todo.push((c,into)); }
            }
        }
        // and every cell reached from them across a piece in the wedge that bounds nothing of it
        while let Some((c,into)) = todo.pop() {
            flipped[c] = true;
            for (f,_) in complex.cell_sides(cells,c) {
                if bounds(l,f) { continue }
                let [a,b] = complex.sides(f).map_err(failed)?;
                let d = if a == c { b } else { a };
                if d == c || seen.contains(&d) { continue }
                let Some(p) = point(f) else { continue };
                if side(l,p) != Some(into) { continue }
                if d == 0 {
                    return Err(failed(format!("{} drafted sweeps a wedge nothing closes: the faces round it, run on, do not bound it",
                        named(face))))
                }
                seen.insert(d);
                todo.push((d,into));
            }
        }
    }
    let keep: Vec<bool> = (0..cells.len()).map(|c| c != 0 && inside[c][0] != flipped[c]).collect();
    if crate::debug() {
        for c in 1..cells.len() { eprintln!("drafted: cell {c}, volume {}, inside {}, flipped {}",cells[c].volume,inside[c][0],flipped[c]) }
    }
    // a drafted face left between a cell kept and one not is one its wedge did not take
    for f in 0..complex.b.faces.len() {
        let Some(o) = complex.origins[f].iter().find(|o| o.operand == 0 && drafted_in(o.face).is_some()) else { continue };
        let [a,b] = complex.sides(f).map_err(failed)?;
        if keep[a] != keep[b] {
            return Err(failed(format!("{} drafted is left standing: the wedge it sweeps is not bounded by the faces round it",
                named(&solid.faces[o.face]))))
        }
    }
    // each sheet's piece a piece of the face it stands for: a drafted surface's its own, one run on
    // its class's first face's, as each face of a class on that face's own surface is
    let host_of: BTreeMap<usize,usize> = round_classes.iter()
        .flat_map(|c| c.iter().filter(|&&f| solid.faces[f].surface == solid.faces[c[0]].surface).map(move |&f| (f,c[0]))).collect();
    let first = |f: usize| (complex.origins[f][0].operand,complex.origins[f][0].face);
    let origin = |f: usize| match first(f) {
        (0,g) => match round_in(g) { Some(_) => (0,host_of.get(&g).copied().unwrap_or(g)),None => (0,g) },
        (k,_) if k <= n => (k,0),
        (k,_) => (0,round_classes[k-1-n][0]),
    };
    let laid = laid_between(&complex,&origin);
    let out = selection_by(&complex,&|c| keep[c],&origin,&|e| laid[e]).map_err(failed)?;
    out.check(tol).map_err(|e| e.saying(|m| format!("faces drafted: {m}")))?;
    Ok(out)
}

/// **The surface `s` drafted** (its face `reversed` as given): the plane or cone through where it
/// crosses the neutral plane through `neutral` square to `pull` (unit), leaning `angle` from the
/// pull, its outward normal turned toward the pull. Its frame faces as `s`'s does, so a face on it
/// faces out the way the face drafted did.
pub fn leaned(s: &Surface,reversed: bool,pull: V,neutral: V,angle: f64) -> Result<Surface,String> {
    let out = if reversed { -1. } else { 1. };
    let (sa,ca) = angle.dsin_cos();
    // the height of `p` above the neutral plane
    let height = |p: V| dot(sub(p,neutral),pull);
    match *s {
        Surface::Plane(ref f) => {
            let n = scale(f.z,out);
            let level = sub(n,scale(pull,dot(n,pull)));
            if norm(level) <= 1e-9 { return Err("a face square to the pull crosses the neutral plane nowhere: it has no draft".into()) }
            let level = unit(level);
            // the steepest line of the plane, which reaches the neutral plane from the frame's origin
            let up = sub(pull,scale(f.z,dot(pull,f.z)));
            let o = add(f.o,scale(up,-height(f.o)/dot(up,pull)));
            let normal = add(scale(level,ca),scale(pull,sa));
            Ok(Surface::Plane(Frame::new(o,scale(normal,out),cross(pull,normal))))
        }
        Surface::Cylinder(ref f,r) => {
            if norm(cross(f.z,pull)) > 1e-9 { return Err("a cylinder whose axis does not run along the pull is not drafted".into()) }
            let o = add(f.o,scale(f.z,-height(f.o)/dot(f.z,pull)));
            // the radius changes with height as tan α: the cone's natural normal, cos α out less
            // sin α along its axis, is the outward normal turned toward the pull where α = −a out
            Ok(Surface::Cone(Frame::new(o,pull,f.x),r,-out*angle))
        }
        _ => Err(format!("a {} face is not drafted",s.kind())),
    }
}

/// **A point inside face `f` of `b`**, well away from its edges: the middle of the largest triangle
/// of its mesh at a tenth of `size`, set on its surface; none where it meshes to nothing.
fn piece_point(b: &Brep,f: usize,size: f64) -> Option<V> {
    let m = mesh_with(b,size/10.,0.3,&|g| g == f,None).ok()?.0;
    let area = |t: &[u32;3]| { let [p,q,r] = t.map(|i| m.pts[i as usize]); norm(cross(sub(q,p),sub(r,p))) };
    let t = m.tris.iter().max_by(|a,b| area(a).total_cmp(&area(b)))?;
    let [p,q,r] = t.map(|i| m.pts[i as usize]);
    let middle = scale(add(add(p,q),r),1./3.);
    let s = &b.faces[f].surface;
    Some(s.point(s.inverse(middle)))
}
