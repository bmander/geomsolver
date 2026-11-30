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
use std::collections::BTreeSet;

use super::boolean::{arrangement,face_parameters,members};
use super::defeature::{first,hosts,named,reach,run_on,run_on_sheets,selected,sheet,surface_classes};
use super::geom::{Frame,Surface,V};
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
    // the faces drafted, a class for each surface they lie on, and each face's class
    let drafted_classes = surface_classes(solid,&turned,tol);
    let mut class_of: Vec<Option<usize>> = vec![None;solid.faces.len()];
    for (i,c) in drafted_classes.iter().enumerate() { for &f in c { class_of[f] = Some(i) } }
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
    // the faces round each class, and round any: each sharing an edge with a face of it
    let mut beside: Vec<BTreeSet<usize>> = vec![BTreeSet::new();drafted_classes.len()];
    for u in &solid.uses() {
        for &(f,..) in u {
            let Some(i) = class_of[f] else { continue };
            beside[i].extend(u.iter().map(|&(g,..)| g).filter(|&g| class_of[g] != Some(i)));
        }
    }
    let round: BTreeSet<usize> = beside.iter().flatten().filter(|g| class_of[**g].is_none()).copied().collect();
    let round_classes = surface_classes(solid,&round,tol);
    // the sheets: each drafted surface, named as the face it stands for, then each face round them
    // run on
    let reach = reach(solid);
    let mut sheets: Vec<Brep> = Vec::new();
    for (i,_,s) in &leans {
        let c = &drafted_classes[*i];
        let face = &solid.faces[c[0]];
        // the drafted surface's parameters where the face's own points stand on it
        let own: Vec<[[f64;2];2]> = c.iter().map(|&f| {
            let [u,v] = face_parameters(solid,f);
            let [a,b] = s.inverse(face.surface.point([(u[0]+u[1])/2.,(v[0]+v[1])/2.]));
            [[a,a],[b,b]]
        }).collect();
        let [u,v] = run_on(s,&own,&reach,solid.size()).map_err(|m| failed(format!("{} drafted: {m}",named(face))))?;
        let mut b = sheet(s,face.reversed,u,v).map_err(|m| failed(format!("{} drafted: {m}",named(face))))?;
        b.faces[0].name = face.name.clone();
        sheets.push(b);
    }
    sheets.extend(run_on_sheets(solid,&round_classes,&reach,"drafted").map_err(failed)?);
    let n = leans.len();
    let mut operands: Vec<&Brep> = vec![solid];
    operands.extend(sheets.iter());
    let complex = arrangement(&operands,tol).map_err(failed)?;
    let inside = members(&complex,&[solid],tol).map_err(failed)?;
    let cells = complex.cells().map_err(failed)?;
    // which operands bound each class's wedges: the solid, the class's own drafted surfaces, and a
    // face round it, run on or drafted
    let bounding: Vec<Vec<bool>> = (0..drafted_classes.len()).map(|i| (0..operands.len()).map(|k| match k {
        0 => true,
        k if k <= n => { let j = leans[k-1].0; i == j || drafted_classes[j].iter().any(|g| beside[i].contains(g)) }
        k => round_classes[k-1-n].iter().any(|g| beside[i].contains(g)),
    }).collect()).collect();
    // each class's pieces: the faces of the complex lying on a face of it
    let mut pieces: Vec<Vec<usize>> = vec![Vec::new();drafted_classes.len()];
    for (f,o) in complex.origins.iter().enumerate() {
        if let Some(i) = o.iter().find_map(|o| if o.operand == 0 { class_of[o.face] } else { None }) { pieces[i].push(f) }
    }
    // which side of the neutral plane a point stands on: past it along the pull or not, or on it
    let past = |p: V| { let h = dot(sub(p,draft.neutral),pull); (h.abs() > tol).then_some(h > 0.) };
    // each lean's class's face (what it was) and the sign its outward normal reads its surface by
    let out = |i: usize| if solid.faces[drafted_classes[i][0]].reversed { -1. } else { 1. };
    // which side of lean l's wedge a point stands in: into the material (`Some(true)`), out of it
    // (`Some(false)`), or neither (or on the other side of the neutral plane from a half's)
    let side = |l: usize,p: V| -> Option<bool> {
        let (i,half,ref s) = leans[l];
        if half.is_some() && past(p) != half { return None }
        let (was,is) = (solid.faces[drafted_classes[i][0]].surface.implicit(p)*out(i),s.implicit(p)*out(i));
        if was < 0. && is > 0. { Some(true) } else if was > 0. && is < 0. { Some(false) } else { None }
    };
    // a piece's point: the one the arrangement placed it by
    let point = |f: usize| complex.inner.get(f).copied().ok_or_else(|| failed("the arrangement read no point inside a piece".into()));
    let mut flipped = vec![false;cells.len()];
    for (l,(i,half,s)) in leans.iter().enumerate() {
        // each piece of the class's faces (on the lean's side) outside its drafted surface gives up
        // the material behind it, and each inside takes in the air in front of it: the cell there
        // is in the wedge
        let mut seen: BTreeSet<usize> = BTreeSet::new();
        let mut todo: Vec<(usize,bool)> = Vec::new();
        for &f in &pieces[*i] {
            let p = point(f)?;
            if half.is_some() && past(p) != *half { continue }
            let is = s.implicit(p)*out(*i);
            if is.abs() <= tol { continue }
            let into = is > 0.;
            for c in complex.sides(f).map_err(failed)? {
                if c != 0 && inside[c][0] == into && seen.insert(c) { todo.push((c,into)); }
            }
        }
        // and every cell reached from them across a piece in the wedge that bounds nothing of it
        while let Some((c,into)) = todo.pop() {
            flipped[c] = true;
            for &k in &cells[c].shells {
                for &(f,_) in &complex.shells[k] {
                    if complex.origins[f].iter().any(|o| bounding[*i][o.operand]) { continue }
                    let [a,b] = complex.sides(f).map_err(failed)?;
                    let d = if a == c { b } else { a };
                    if d == c || seen.contains(&d) || side(l,point(f)?) != Some(into) { continue }
                    if d == 0 {
                        return Err(failed(format!("{} drafted sweeps a wedge nothing closes: the faces round it, run on, do not bound it",
                            named(&solid.faces[drafted_classes[*i][0]]))))
                    }
                    seen.insert(d);
                    todo.push((d,into));
                }
            }
        }
    }
    let keep: Vec<bool> = (0..cells.len()).map(|c| c != 0 && inside[c][0] != flipped[c]).collect();
    if crate::debug() {
        for c in 1..cells.len() { eprintln!("drafted: cell {c}, volume {}, inside {}, flipped {}",cells[c].volume,inside[c][0],flipped[c]) }
    }
    // a drafted face left between a cell kept and one not is one its wedge did not take
    for (i,ps) in pieces.iter().enumerate() {
        for &f in ps {
            let [a,b] = complex.sides(f).map_err(failed)?;
            if keep[a] != keep[b] {
                return Err(failed(format!("{} drafted is left standing: the wedge it sweeps is not bounded by the faces round it",
                    named(&solid.faces[drafted_classes[i][0]]))))
            }
        }
    }
    // each drafted surface's piece a piece of its own face; each sheet run on, and each face of its
    // class on its first face's own surface, a piece of that first face
    let host_of = hosts(solid,&round_classes);
    let origin = |f: usize| match first(&complex,f) {
        (0,g) => (0,host_of.get(&g).copied().unwrap_or(g)),
        (k,_) if k <= n => (k,0),
        (k,_) => (0,round_classes[k-1-n][0]),
    };
    selected(&complex,&keep,&origin,tol,"faces drafted")
}

/// **The surface `s` drafted** (its face `reversed` as given): the plane or cone through where it
/// crosses the neutral plane through `neutral` square to `pull` (unit), leaning `angle` from the
/// pull, its outward normal turned toward the pull. Its frame faces as `s`'s does, so a face on it
/// faces out the way the face drafted did.
fn leaned(s: &Surface,reversed: bool,pull: V,neutral: V,angle: f64) -> Result<Surface,String> {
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

