//! What a solid reads (`reads`): every number it was built from, in one flat vector, and the
//! memo a result is remembered in against it (`MemoKey`, `Memo`).
#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;
use crate::envelope::Motion;
use super::document::{Put, Step};

/// **Every number a solid was built from**, in one flat vector — the memo key.
///
/// `curve_polyline`'s bargain: a result is remembered against what it reads rather than
/// invalidated by whoever writes, so a repaint over a drawing that has not changed costs a
/// comparison.  Every scalar of every edge of every face the term reaches, each plane's pose,
/// basis and origin, and every extent.
pub fn reads(sk: &Sketch, si: usize, unit: f64) -> Vec<f64> {
    reads_where(sk, si, unit, &|_| false, false)
}

/// What solid `si` reads of its own, following no other solid it names: a region's terms read
/// apart from the body whose faces they read (`MemoKey::own`, which keys that body apart).
pub fn reads_own(sk: &Sketch, si: usize, unit: f64) -> Vec<f64> {
    reads_where(sk, si, unit, &|_| true, false)
}

/// What a key holds for a number it cannot read (a placement whose motion refuses, a motion that
/// is not there): never a NaN, since a key must equal itself and `Vec<f64>`'s equality never holds
/// over one, which would build the solid again at every ask.
const UNREAD: f64 = f64::MAX;

/// `reads`, leaving out every solid but `si` that `skip` says (asked only of solids in range) and
/// what only they reach — and, where `taken`, out of every body's terms as well: what the drawing
/// with those solids taken out of every body reads (a stratum's, `faces::without`).
fn reads_where(sk: &Sketch, si: usize, unit: f64, skip: &dyn Fn(usize) -> bool, taken: bool)
    -> Vec<f64> {
    reads_from(sk, si, unit, skip, taken, &mut Poses::World, Motion::identity())
}

/// How a walk writes the pose of a plane it reads (#412).
enum Poses {
    /// In the world, with every other number: `reads`, the key every other cache keeps.
    World,
    /// In the world, what is built remembering no entity by its index (`MemoKey::boundary`): each
    /// entity numbered where the walk first meets it, by its kind and index here.
    Boundary(std::collections::BTreeMap<(u32, u32), usize>),
    /// Relative to the plane `to`, with `rigid` false once anything read stands in the world
    /// itself, and `reach` the largest number a pose was worked from: a `ShapeKey`'s.  `by` is
    /// the placement the solid in hand is read under (#697): each plane it reads is read where
    /// the placements above it put it, so a solid placed elsewhere is one shape moved.  `copies`
    /// are the placements whose sources are being read, the outermost first: one met again is of a
    /// solid made from itself, which is built nowhere (#1904), and is read no deeper.
    Relative { to: Basis, rigid: bool, reach: f64, by: Motion, copies: Vec<u32> },
}

impl Poses {
    /// Something read stands in the world and is not written relative to the reference (a curve's
    /// numbers, a family's stations, a march): a rigid move of the planes does not carry it, so
    /// the solid is not one that only moved.
    fn world(&mut self) {
        if let Poses::Relative { rigid, .. } = self {
            *rigid = false;
        }
    }

    /// Whether poses are written where they stand in the world.
    fn in_world(&self) -> bool { !matches!(self, Poses::Relative { .. }) }

    /// Entity `i` of kind `k` as the key says it: its index in the drawing, or how many entities
    /// the walk met before it — the same wherever the drawing puts others before it.
    fn id(&mut self, k: EntKind, i: usize) -> f64 {
        match self {
            Poses::Boundary(met) => { let n = met.len(); *met.entry((k as u32, i as u32)).or_insert(n) as f64 }
            _ => i as f64,
        }
    }

    /// Plane `b`'s pose into `v`: in the world, or relative to the reference where the
    /// placements above it put it.
    fn plane(&mut self, b: &Basis, v: &mut Vec<f64>) {
        match self {
            Poses::World | Poses::Boundary(_) => {
                v.extend(b.u);
                v.extend(b.v);
                v.extend(b.o);
            }
            Poses::Relative { to, reach, by, .. } => {
                let b = moved(b, *by);
                local(to, reach, &[b.u, b.v], b.o, v);
            }
        }
    }

    /// A placement's pose `pose` into `v`, under the placement it is itself placed by: in the
    /// world as it was stated, or relative to the reference as the two put it, which is the same
    /// wherever a solid moved with its reference is placed.
    fn placed(&mut self, pose: Motion, v: &mut Vec<f64>) {
        match self {
            Poses::World | Poses::Boundary(_) => v.extend(frame_of(pose).into_iter().flatten()),
            Poses::Relative { to, reach, by, .. } => {
                let [o, x, y, z] = frame_of(pose.then(*by));
                local(to, reach, &[x, y, z], o, v);
            }
        }
    }

    /// Point `x` of the world into `v`: where it stands, or relative to the reference where the
    /// placements above it put it.
    fn point(&mut self, x: [f64; 3], v: &mut Vec<f64>) {
        match self {
            Poses::World | Poses::Boundary(_) => v.extend(x),
            Poses::Relative { to, reach, by, .. } => local(to, reach, &[], by.point(x), v),
        }
    }

    /// Direction `d` of the world into `v`, as `point` writes a point.
    fn direction(&mut self, d: [f64; 3], v: &mut Vec<f64>) {
        match self {
            Poses::World | Poses::Boundary(_) => v.extend(d),
            Poses::Relative { to, by, .. } => {
                let d = by.vector(d);
                v.extend([to.u, to.v, to.normal()].map(|a| crate::plane::dot(a, d)));
            }
        }
    }

    /// Axis `a` in space into `v`: its foot and its direction.
    fn axis(&mut self, sk: &Sketch, a: &crate::model::AxisE, v: &mut Vec<f64>) {
        let at = |q: [u32; 3]| q.map(|p| sk.params[p as usize].value);
        self.point(at(a.a), v);
        self.direction(at(a.d), v);
    }

    /// Read what follows under the placement `pose`.
    fn under(&mut self, pose: Motion) {
        if let Poses::Relative { by, .. } = self {
            *by = pose;
        }
    }
}

/// Directions `axes` and the point `o` in the world into `v`, relative to the reference `to`,
/// `reach` the largest number a pose was worked from.
fn local(to: &Basis, reach: &mut f64, axes: &[[f64; 3]], o: [f64; 3], v: &mut Vec<f64>) {
    *reach = o.iter().fold(*reach, |m, x| m.max(x.abs()));
    let frame = [to.u, to.v, to.normal()];
    let local = |x: [f64; 3]| frame.map(|a| crate::plane::dot(a, x));
    for &a in axes { v.extend(local(a)); }
    v.extend(local(crate::space::sub(o, to.o)));
}

/// Where a placement puts the world: its origin, then its axes.
fn frame_of(m: Motion) -> [[f64; 3]; 4] {
    [m.point([0.; 3]), m.vector([1., 0., 0.]), m.vector([0., 1., 0.]), m.vector([0., 0., 1.])]
}

/// Plane `b` where the placement `m` puts it.
fn moved(b: &Basis, m: Motion) -> Basis {
    Basis { u: m.vector(b.u), v: m.vector(b.v), o: m.point(b.o) }
}

/// The plane face `f` is drawn in, in space: the page for a face of none.
pub(super) fn face_basis(sk: &Sketch, f: &crate::model::FaceE) -> Basis {
    match f.plane.filter(|&p| (p as usize) < sk.frames.len()) {
        Some(p) => sk.basis(p as usize),
        None => Basis::page(),
    }
}

/// **The reference plane of solid `si`** (#412): its first face's, found as its origin is
/// (`frame_origin`), where the placements above it put it (#697) — what its shape key reads every
/// other plane relative to, and what a rigid move of it is measured by.  For a solid of no face,
/// the first plane its regions' terms are drawn in (`drawn_on`, #1371), and the page for one of
/// neither.  Which plane it is decides what is reused and never what is right: one that does not
/// move with the solid leaves the numbers read relative to it moving.
fn reference(sk: &Sketch, si: usize) -> Basis {
    use super::document::first_placed;
    first_placed(sk, si, |s, by| {
        s.face().and_then(|f| sk.faces.get(f as usize)).map(|f| moved(&face_basis(sk, f), by))
    }).or_else(|| first_placed(sk, si, |s, by| match &s.def {
        SolidDef::Region { terms, .. } => {
            terms.iter().flat_map(|t| t.shape.entities()).find_map(|e| drawn_on(sk, e))
                .map(|b| moved(&b, by))
        }
        SolidDef::Given(_, at) if !at.world() => sk.stand_pose(at).map(|b| moved(&b, by)),
        _ => None,
    })).unwrap_or_else(|| moved(&Basis::page(), placing(sk, si)))
}

/// The plane entity `e` is or is drawn in: a frame's own, a face's, or that of the first of its
/// points drawn in one.
fn drawn_on(sk: &Sketch, e: EntRef) -> Option<Basis> {
    let plane = match e.kind {
        EntKind::Frame => Some(e.i()),
        EntKind::Face => sk.faces.get(e.i())?.plane.map(|p| p as usize),
        EntKind::Point => sk.plane_of(e.i()),
        EntKind::Solid => None,
        _ => sk.children(e).into_iter().filter(|c| c.kind == EntKind::Point)
            .find_map(|c| sk.plane_of(c.i())),
    };
    plane.filter(|&p| p < sk.frames.len()).map(|p| sk.basis(p))
}

/// Where the placements solid `si` is, one within another, put what they place: the page a solid
/// of no face is read relative to is carried by them, so a region placed elsewhere — a bevel
/// gear's member, cut by its crown's roll — is one shape moved, as a solid of faces is.
fn placing(sk: &Sketch, si: usize) -> Motion {
    let (mut by, mut i) = (Motion::identity(), si);
    while let Some((source, put)) =
        sk.solids.get(i).and_then(|s| super::document::copied(&s.def)) {
        match put.pose(sk) {
            Ok(pose) => by = pose.then(by),
            Err(_) => break,
        }
        i = source as usize;
    }
    by
}

/// Whether point `p` is drawn in `plane` (the page for none), its numbers that plane's own.
fn drawn_in(sk: &Sketch, p: usize, plane: Option<u32>) -> bool {
    sk.points.get(p).is_some_and(|q| q.z.is_none() && q.chart.is_none() && q.plane == plane)
}

/// `reads`, each plane's pose written as `poses` says.
fn reads_with(sk: &Sketch, si: usize, unit: f64, skip: &dyn Fn(usize) -> bool, poses: &mut Poses)
    -> Vec<f64> {
    reads_from(sk, si, unit, skip, false, poses, Motion::identity())
}

/// **Whether what the placement `copy` places, `source`, is read off what the copy is a term of**
/// (#1891): a tool with no end of its own is read with the material of the bodies its copies cut, and a
/// round there with the body it rounds, the copy among its terms.  Such a source is no solid that
/// moves with the copy, and reading it as one under each copy in turn never ends: it is keyed where
/// it stands.  Nothing else in a drawing is read off its own reader.
fn ended_by_reader(sk: &Sketch, copy: u32, source: u32) -> bool {
    (0..sk.solids.len()).any(|i| super::ends_nowhere(sk, i)) && super::document::made_from(sk, source, copy)
}

/// What a key says of the material of `body` tool `tool`, one with no end of its own, is ended by:
/// each source to be read (`source`), and where one read through a copy stands (`document::Stood`),
/// in the world — the source is read where it is found, and moves with nothing else that is.
fn ending_reads(sk: &Sketch, tool: u32, body: u32, v: &mut Vec<f64>, poses: &mut Poses,
                source: &mut dyn FnMut(u32)) {
    let Ok((ending, own)) = super::document::material_about(sk, tool as usize, body) else {
        return v.push(UNREAD);
    };
    // where the tool itself stands in it by a copy, which says how far this use of it goes (#1968)
    for stood in own.iter().filter(|s| !s.by.is_empty()) {
        poses.world();
        v.push(21.);
        match stood.pose(sk) {
            Ok(pose) => v.extend(pose.into_iter().flat_map(frame_of).flatten()),
            Err(_) => v.push(UNREAD),
        }
    }
    for stood in ending {
        match stood.pose(sk) {
            Ok(None) => {}
            Ok(Some(pose)) => {
                poses.world();
                v.push(18.);
                v.extend(stood.sources.iter().map(|&o| poses.id(EntKind::Solid, o as usize)));
                v.extend(frame_of(pose).into_iter().flatten());
            }
            Err(_) => v.push(UNREAD),
        }
        stood.sources.into_iter().for_each(&mut *source);
    }
}

/// What a key says of where tool `tool`, one with no end of its own, is ended: each body it is applied to,
/// the placements its copies stand there at as they are written — each motion read once — the bodies'
/// material, including changes to additions and placement (`source`), and what plain sets leave of it.
fn uses_read(sk: &Sketch, tool: u32, v: &mut Vec<f64>, poses: &mut Poses, source: &mut dyn FnMut(u32)) {
    let (mut bodies, mut motions) = (std::collections::BTreeSet::new(), std::collections::BTreeSet::new());
    super::document::each_use(sk, tool as usize, |body, chain| {
        v.extend([f64::from(body), chain.len() as f64]);
        for &put in chain {
            match put {
                Step::Put(Put::By(m, at)) => {
                    v.extend([f64::from(m), at]);
                    motions.insert(m);
                }
                Step::Put(Put::Across(axis)) => v.extend([-1., f64::from(axis)]),
                // read from outside a mirrored instance, where that stands
                image => {
                    poses.world();
                    v.push(-2.);
                    match image.pose(sk) {
                        Ok(pose) => v.extend(frame_of(pose).into_iter().flatten()),
                        Err(_) => v.push(UNREAD),
                    }
                }
            }
        }
        bodies.insert(body);
    });
    for m in motions { motion_reads(sk, m, v, poses); }
    for b in bodies {
        ending_reads(sk, tool, b, v, poses, source);
    }
    // and what plain sets leave of it, read where it stands (#1953)
    for b in super::document::closings(sk, tool as usize) {
        poses.world();
        v.push(19.);
        v.extend(b.lo);
        v.extend(b.hi);
    }
}

/// `reads_with`, solid `si` read under the placement `by`.
fn reads_from(sk: &Sketch, si: usize, unit: f64, skip: &dyn Fn(usize) -> bool, taken: bool,
              poses: &mut Poses, by: Motion) -> Vec<f64> {
    let mut v = vec![unit];
    // a flag per solid: a body rounded all over has a term per edge and corner
    let mut seen = vec![false; sk.solids.len()];
    // and, for a shape key, where the placements above each put it (#697): read under two, it is
    // not one that moves with either
    let mut placed_by = match poses {
        Poses::World | Poses::Boundary(_) => Vec::new(),
        Poses::Relative { .. } => vec![None; sk.solids.len()],
    };
    // each solid with the placement it is read under
    let mut stack = vec![(si as u32, by)];
    while let Some((s, by)) = stack.pop() {
        let Some(sol) = sk.solids.get(s as usize) else { continue };
        if let Some(was) = placed_by.get_mut(s as usize) {
            let f = frame_of(by);
            if *was.get_or_insert(f) != f { poses.world(); }
        }
        if std::mem::replace(&mut seen[s as usize], true) || (s as usize != si && skip(s as usize)) {
            continue;
        }
        poses.under(by);
        // what its operands are read under: a placement's, its own pose after the one above
        let mut under = by;
        v.push(poses.id(EntKind::Solid, s as usize));
        name_read(&sol.name, &mut v);
        // an operand a mirrored instance made is read reflected (#578), by the axis its image
        // reverses: the same numbers unmirrored are another body
        let mirror = sol.binding.as_ref().and_then(|b| b.mirror);
        if let Some(axis) = mirror.filter(|_| s as usize != si) {
            v.extend([9., f64::from(axis)]);
        }
        match &sol.def {
            SolidDef::Swept { source, motion, roll: Roll::Stated(r) } => {
                let [from, to] = r.radians();
                v.extend([6.,*source as f64,*motion as f64,from,to]);
                motion_reads(sk,*motion,&mut v,poses);
            }
            // a roll through everything reads the material of the bodies it is cut from, never
            // their cuts (`material_of`)
            SolidDef::Swept { source, motion, roll: Roll::Through } => {
                v.extend([8.,*source as f64,*motion as f64]);
                let bodies = super::applied_to(sk, s as usize);
                v.extend(bodies.iter().map(|&b| f64::from(b)));
                motion_reads(sk,*motion,&mut v,poses);
                for b in bodies {
                    ending_reads(sk, s, b, &mut v, poses, &mut |o| stack.push((o, by)));
                }
            }
            // a placement's value is read as the pose it puts its solid at, which relative to a
            // reference it moves is the same wherever it puts it (#697): a solid drawn in a frame
            // stood elsewhere is moved, not built again
            SolidDef::Placed { source, motion, at } => {
                v.extend([5.,*source as f64,*motion as f64]);
                if poses.in_world() { v.push(at.value); }
                match super::document::placement(sk,*motion,at.value) {
                    Ok(pose) => {
                        poses.placed(pose, &mut v);
                        under = pose.then(by);
                        // its source read relative to the reference where the placement puts
                        // it; and one that stands in the world of its own — a sweep reads its
                        // motion there — keyed as it is stated, in the world, beside the pose
                        // the placement puts it at relative to the reference: the same source
                        // at the same relative pose is the solid moved, wherever the placement
                        // has put it (a planetary's gears, cut by their hobs, rolled under a
                        // claim were each built again at every sample, where they are moved)
                        if !poses.in_world() && ended_by_reader(sk, s, *source) {
                            v.extend(reads_where(sk, *source as usize, unit, skip, taken));
                            continue;
                        }
                        if let Poses::Relative { to, reach, copies, .. } = poses {
                            if copies.contains(&s) {
                                v.push(UNREAD);
                                continue;
                            }
                            let copies = copies.iter().copied().chain([s]).collect();
                            let mut own = Poses::Relative { to: *to, rigid: true, reach: *reach,
                                                            by: under, copies };
                            let read = reads_from(sk, *source as usize, unit, skip, taken, &mut own,
                                                  under);
                            let Poses::Relative { rigid, reach: far, .. } = own else {
                                unreachable!()
                            };
                            match rigid {
                                true => {
                                    *reach = far;
                                    v.extend(read);
                                }
                                false => v.extend(reads_where(sk, *source as usize, unit, skip, taken)),
                            }
                            continue;
                        }
                    }
                    Err(_) => {
                        poses.world();
                        v.push(UNREAD);
                    }
                }
            }
            // a mirror image: what is reflected, read where it stands, and which way
            SolidDef::Mirrored { source, axis } => {
                v.extend([17., *source as f64, f64::from(*axis)]);
                let pose = super::document::reflection(*axis);
                poses.placed(pose, &mut v);
                under = pose.then(by);
            }
            // a region: each term's numbers and where what it measures stands
            SolidDef::Region { terms, .. } => {
                v.push(7.0);
                for t in terms {
                    // no NaN for an end not written: a key must equal itself
                    let hi = [f64::from(t.hi.is_some()), t.hi.unwrap_or(0.0)];
                    // an unknown's as solved; one nothing determines reads as a number no other
                    // key holds, and the solid refuses it where it is evaluated
                    let lo = t.lo.read(sk).unwrap_or(UNREAD);
                    let grow = t.grow_read(sk);
                    v.extend([t.cmp as u8 as f64, lo, hi[0], hi[1], grow.unwrap_or(UNREAD)]);
                    through_reads(sk, t, &mut v);
                    // which of a body's faces it reads, and what it calls the faces it makes: the
                    // body alone is every such region's, and a pass of the elaboration that reads
                    // one face more gives each region the next one's place
                    let faces = t.shape.faces();
                    if !faces.is_empty() {
                        let said: Vec<_> = faces.iter().map(|f| (&f.path, f.surface, f.smooth)).collect();
                        v.extend(digest_read(&format!("{said:?}{:?}", t.name)));
                    }
                    // a panel's band (#645): its rails as paths, read whole
                    if let crate::model::RegionShape::Sheet { rails, side } = &t.shape {
                        v.push(*side);
                        poses.world();
                        rails_reads(sk, rails, &mut v);
                        continue;
                    }
                    // a closed shell's inside (#953): each panel's rails as paths, each face's
                    // loops, as a band's and a section's are read
                    if let crate::model::RegionShape::Enclosed { members } = &t.shape {
                        v.push(15.0);
                        for m in members {
                            match m {
                                crate::model::Member::Sheet { rails, .. } => {
                                    poses.world();
                                    rails_reads(sk, rails, &mut v);
                                }
                                crate::model::Member::Face { face, .. } => {
                                    face_reads(sk, *face, &mut v, poses);
                                }
                            }
                        }
                        continue;
                    }
                    // a drawn face read as a set (#737): its loops, as a prism reads them
                    if let crate::model::RegionShape::Section { face } = t.shape {
                        v.push(11.0);
                        face_reads(sk, face, &mut v, poses);
                        continue;
                    }
                    // a join: each operand as it stands — its points, and its set's terms with
                    // their numbers — never the hull built of them; a body an operand reads keyed
                    // as the body is
                    if let crate::model::RegionShape::Join { of } = &t.shape {
                        v.push(14.0);
                        let mut bodies = Vec::new();
                        join_reads(sk, of, &mut v, &mut bodies, poses);
                        stack.extend(bodies.into_iter().map(|b| (b, by)));
                        continue;
                    }
                    // outside a set: what the set's own terms read, each with its numbers
                    if let crate::model::RegionShape::Outside { set } = &t.shape {
                        v.push(13.0);
                        if let crate::model::Target::Set { terms, .. } = set.as_ref() {
                            for u in terms {
                                v.extend([u.cmp as u8 as f64, u.lo.read(sk).unwrap_or(UNREAD),
                                          u.grow_read(sk).unwrap_or(UNREAD)]);
                                through_reads(sk, u, &mut v);
                            }
                        }
                        for e in set.entities() {
                            if let Some(b) = entity_reads(sk, e, &mut v, poses) {
                                stack.push((b, by));
                            }
                        }
                        continue;
                    }
                    // and its patch swept by a motion: the motion's pose wherever it reads
                    if let crate::model::RegionShape::Swept { motion, roll, face } = t.shape {
                        v.extend([12.0, motion as f64, roll[0], roll[1]]);
                        face_reads(sk, face, &mut v, poses);
                        motion_reads(sk, motion, &mut v, poses);
                        continue;
                    }
                    for e in t.shape.entities() {
                        // a body whose faces it reads (#183 F1): read as the body is
                        if let Some(b) = entity_reads(sk, e, &mut v, poses) { stack.push((b, by)); }
                    }
                }
                // one with no end, and where that is ended, as a prism through everything's is (#1968)
                if super::defined::kept_endless(sk, s as usize) {
                    v.push(20.0);
                    uses_read(sk, s, &mut v, poses, &mut |o| stack.push((o, by)));
                }
            }
            // a family's boundary is its stepping's, which is the same one exactly while what it
            // reads of the drawing is (`family::stepping`): told by identity, as a stratum is
            SolidDef::Family { .. } if matches!(poses, Poses::Boundary(_)) => {
                v.push(9.0);
                v.extend(sk.caches.held.family(s as usize, || super::family::boundary_reads(sk, s as usize)));
            }
            // a family reads what its stations are solved over: every parameter of the drawing
            // and every number a constraint states, since a dimension of the station's reads
            // the running number and so stands at none of the values it now holds
            SolidDef::Family { face, station, own: _, over, legs, under } => {
                poses.world();
                v.extend([9.0, station.len() as f64, over.from, over.to, legs.len() as f64]);
                name_read(&over.name, &mut v);
                face_reads(sk, *face, &mut v, poses);
                if let Some(m) = under { motion_reads(sk, *m, &mut v, poses); }
                for l in legs {
                    v.extend([l.at, l.ents.len() as f64]);
                    name_read(&l.held, &mut v);
                    face_reads(sk, l.face, &mut v, poses);
                }
                v.extend(station.iter().flat_map(|e| [e.kind as u32 as f64, e.i() as f64]));
                v.extend(sk.params.iter().flat_map(|p| [p.value, f64::from(u8::from(p.fixed))]));
                for c in &sk.constraints {
                    v.push(c.kind as u32 as f64);
                    v.extend(c.args.iter().map(|a| match a {
                        crate::constraints::Arg::Num(x) => *x,
                        crate::constraints::Arg::Expr(e) => e.value,
                        crate::constraints::Arg::Param(p) => -1.0 - f64::from(*p),
                        crate::constraints::Arg::Int(k) => *k as f64,
                        _ => 0.0,
                    }));
                }
            }
            // a body a file gives (#993 stage 2): the digest of its file (`halves`), and the
            // document's unit — every other solid's numbers are the document's own, so a
            // drawing in other units reads other numbers, but the file's are millimetres
            // whatever the document's unit, and its display is in the document's
            // — and where it stands (stage 5): in a frame, read as that plane, so one stood
            // elsewhere is moved and not built again; as the file has it, in the world
            SolidDef::Given(g, at) => {
                v.push(16.0);
                v.extend(halves(g.digest()));
                v.push(sk.units.mm_per());
                match sk.stand_pose(at) {
                    _ if at.world() => poses.world(),
                    Some(b) => poses.plane(&b, &mut v),
                    None => {
                        poses.world();
                        v.push(UNREAD);
                    }
                }
            }
            SolidDef::Prism { face, from, to, draft } => {
                v.push(0.0);
                v.push(from.value);
                v.push(to.value);
                v.push(draft.as_ref().map_or(0.0, |d| d.value));
                face_reads(sk, *face, &mut v, poses);
            }
            // through everything (#737): and where that is ended (`uses_read`)
            SolidDef::Through { face } => {
                v.push(3.0);
                face_reads(sk, *face, &mut v, poses);
                uses_read(sk, s, &mut v, poses, &mut |o| stack.push((o, by)));
            }
            SolidDef::Revolve { face, axis, sweep, sense } => {
                v.extend([1.0, axis.kind as u8 as f64, poses.id(axis.kind, axis.i())]);
                v.push(sweep.value);
                v.push(if *sense == Sense::Cw { -1.0 } else { 1.0 });
                face_reads(sk, *face, &mut v, poses);
                // a line's ends or an axis's direction and foot; the plane is the face's, read
                // (an axis's numbers are the world's, read relative below)
                if axis.kind != EntKind::Axis || poses.in_world() {
                    v.extend(sk.entity_params(*axis).iter().map(|&p| sk.params[p as usize].value));
                }
                // an axis stands in space, and a line in another plane is read in that one's
                let plane = sk.faces.get(*face as usize).and_then(|f| f.plane);
                let in_face = |(a, b): (u32, u32)| {
                    [a, b].iter().all(|&p| drawn_in(sk, p as usize, plane))
                };
                let apart = axis.kind != EntKind::Line
                    || !crate::model::edge_ends(sk, *axis).is_some_and(in_face);
                if apart && !poses.in_world() {
                    entity_reads(sk, *axis, &mut v, poses);
                }
            }
            SolidDef::Empty => v.push(17.0),
            SolidDef::Body { stock, on, through, bound } => {
                // a stratum's terms are the body's but those taken out (`taken`, #994): the same
                // key as the body's where it was drawn without them, as an earlier pass drew it
                let mut kept = |list: &[u32]| -> Vec<f64> {
                    list.iter().filter(|&&o| !(taken && skip(o as usize)))
                        .map(|&i| poses.id(EntKind::Solid, i as usize)).collect()
                };
                v.push(2.0);
                v.extend(kept(&[*stock]));
                for list in [on, through, bound] {
                    let kept = kept(list);
                    v.push(kept.len() as f64);
                    v.extend(kept);
                }
            }
        }
        stack.extend(sol.operands().into_iter().map(|o| (o, under)));
    }
    v
}

/// **What a result built for a solid was built from** — the memo key every per-solid cache keeps
/// (`Memo`): the numbers it reads (`reads`, or one of its narrower walks) and the strata it reads
/// (`faces::cached`'s), each told by identity, since a stratum is the same one exactly while its
/// own key holds.
#[derive(Clone, Debug, Default)]
pub struct MemoKey {
    /// Shared, so a key a reading held still remembers (`Held::open`) is handed out and compared
    /// by identity first: what every region of a body rounded all over asks of that body.
    pub(super) reads: std::sync::Arc<Vec<f64>>,
    pub(super) strata: Vec<std::sync::Arc<super::faces::BodyFaces>>,
    /// Whether it says nothing of where the drawing numbers what it reads (`boundary`,
    /// `lowered`).
    pub(super) anywhere: bool,
    /// Whether it is another only to the last bit (`Caches::to_the_bit`), not within `one_drawing`:
    /// a key an elaboration made.
    bits: bool,
}

impl PartialEq for MemoKey {
    fn eq(&self, o: &MemoKey) -> bool {
        let reads = |a: &[f64], b: &[f64]| match self.bits || o.bits {
            true => a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.to_bits() == b.to_bits()),
            false => one_drawing(a, b),
        };
        (std::sync::Arc::ptr_eq(&self.reads, &o.reads) || reads(&self.reads, &o.reads))
            && self.anywhere == o.anywhere && self.strata.len() == o.strata.len()
            && self.strata.iter().zip(&o.strata).all(|(a, b)| std::sync::Arc::ptr_eq(a, b))
    }
}

impl MemoKey {
    fn read(reads: Vec<f64>, strata: Vec<std::sync::Arc<super::faces::BodyFaces>>) -> MemoKey {
        MemoKey { reads: std::sync::Arc::new(reads), strata, anywhere: false, bits: false }
    }

    /// This key, told from another as `sk`'s memos tell them (`Caches::to_the_bit`).
    fn told(self, sk: &Sketch) -> MemoKey {
        MemoKey { bits: sk.caches.to_the_bit, ..self }
    }

    /// This key, another only where it reads the same to the last bit.
    pub(super) fn exactly(self) -> MemoKey {
        MemoKey { bits: true, ..self }
    }

    /// Everything solid `si` reads (`reads`): walked once a reading held still (`Held::open`).
    pub fn of(sk: &Sketch, si: usize) -> MemoKey {
        MemoKey::at(sk, si, 0.0)
    }

    /// What solid `si` reads, at the unit it is faceted at (`reads`): walked once a reading held
    /// still (`Held::open`), where every region of a body rounded all over asks it of a key
    /// that reads the whole body.
    pub fn at(sk: &Sketch, si: usize, unit: f64) -> MemoKey {
        sk.caches.held.key(si, unit, || MemoKey::read(reads(sk, si, unit), Vec::new()).told(sk))
    }

    /// What solid `si` reads, and the reflection `m` it is published by (`cad::image`).
    pub(crate) fn image(sk: &Sketch, si: usize, m: &crate::brep::geom::Rigid) -> MemoKey {
        let mut v = reads(sk, si, 0.0);
        v.extend(m.r.iter().flatten().chain(&m.t));
        MemoKey::read(v, Vec::new()).told(sk)
    }

    /// Everything solid `si` reads, for what is made of its boundary alone (`Caches::exact`,
    /// `Caches::faces`) and names no entity by its index: the drawing with other things drawn
    /// before these, or points nothing states anything of beside them, is the same boundary.
    pub fn boundary(sk: &Sketch, si: usize) -> MemoKey {
        sk.caches.held.boundary(si, || MemoKey::made(sk, si, &|_| false, false))
    }

    /// `boundary`, with the solids `skip` says left out as `reads_where` leaves them.
    fn made(sk: &Sketch, si: usize, skip: &dyn Fn(usize) -> bool, taken: bool) -> MemoKey {
        let mut poses = Poses::Boundary(Default::default());
        let reads = reads_from(sk, si, 0.0, skip, taken, &mut poses, Motion::identity());
        MemoKey { anywhere: true, ..MemoKey::read(reads, Vec::new()).told(sk) }
    }

    /// What solid `si` reads of its own (`reads_own`), and the strata it reads.
    pub fn own(sk: &Sketch, si: usize, strata: Vec<std::sync::Arc<super::faces::BodyFaces>>) -> MemoKey {
        MemoKey::read(reads_own(sk, si, 0.0), strata).told(sk)
    }

    /// **What region `si` reads to be lowered over the stratum `body`** (`Caches::lowering`), saying
    /// nothing of where the drawing numbers it, as `boundary`: its own numbers (`reads_own`), and
    /// its terms as they are written — the faces each names, by their paths — each entity in them
    /// told by how many the walk met before it.  A pass of the elaboration that draws a round more
    /// numbers every solid after it anew, and what was lowered over the same stratum before it is
    /// what this pass would lower.
    pub fn lowered(sk: &Sketch, si: usize, body: std::sync::Arc<super::faces::BodyFaces>) -> MemoKey {
        sk.caches.held.lowering(si, || MemoKey::terms(sk, si, body))
    }

    fn terms(sk: &Sketch, si: usize, body: std::sync::Arc<super::faces::BodyFaces>) -> MemoKey {
        let mut poses = Poses::Boundary(Default::default());
        let mut reads = reads_from(sk, si, 0.0, &|_| true, false, &mut poses, Motion::identity());
        if let Some(SolidDef::Region { terms, .. }) = sk.solids.get(si).map(|s| &s.def) {
            let poses = std::cell::RefCell::new(poses);
            let met = |e: EntRef| Some(EntRef::new(e.kind, poses.borrow_mut().id(e.kind, e.i()) as usize));
            let said: Vec<_> = terms.iter().map(|t| (t.shape.remapped(&met), &t.name)).collect();
            reads.extend(digest_read(&format!("{said:?}")));
        }
        MemoKey { anywhere: true, ..MemoKey::read(reads, vec![body]).told(sk) }
    }

    /// What solid `si` reads but the solids `skip` says and what only they reach (`reads_where`),
    /// asked of each it reaches, those taken out of every body's terms too: what a stratum reads
    /// (`faces::cached`), the drawing with them taken out (`faces::without`) — so a stratum is the
    /// body read where it was drawn without them, as an earlier pass of the elaboration drew it
    /// before the rounds over its faces were expanded (#994).
    pub fn except(sk: &Sketch, si: usize, skip: &dyn Fn(usize) -> bool) -> MemoKey {
        MemoKey::made(sk, si, skip, true)
    }

    /// The name of the solid it is of, as the walk writes it (`name_read`): past the unit and the
    /// solid's number, its length and its letters.
    fn of_solid(&self) -> Vec<u8> {
        let long = self.reads.get(2).map_or(0, |n| *n as usize);
        self.reads.iter().skip(3).take(long).map(|&b| b as u8).collect()
    }

    /// This key and `more`'s as one: what a construction made of several solids reads.
    pub fn and(mut self, more: MemoKey) -> MemoKey {
        std::sync::Arc::make_mut(&mut self.reads).extend(more.reads.iter());
        self.strata.extend(more.strata);
        self.bits |= more.bits;
        self
    }
}

/// How near two keys' numbers must be to be one shape (#412, #498): the solve's own step
/// tolerance (`solve::XTOL`), of the larger number or of the key's reach where that is larger —
/// the largest number in the world a pose in it was worked from (`ShapeKey::reach`).  A document
/// solve takes no step shorter than `XTOL` of the size of its unknowns, of which the reach is
/// one, so where it settles a part it does not move (a drag's polish solves the whole drawing)
/// it may leave its numbers anywhere that near, and no nearer is a pose it can tell apart: within
/// it the shape is the one solved, and outside it something changed.  So the bound is the
/// solve's and the drawing's, not a number fitted to a case: a change to row scaling or to a
/// kernel's degree moves where a solve settles, not how far a step it does not take is.  The
/// rounding of a pose worked through the world is far inside it, and a drawing stood at an
/// instant leaves what the parameter does not reach to the bit (`follow::Still`).
const NEAR: f64 = crate::solve::XTOL;

/// **What a solid reads, split into its shape and its pose** (#412): everything `reads` reads,
/// but with every plane's pose rewritten relative to a reference plane (its first face's,
/// `reference`) — the *shape* — and that reference plane's world pose.  Two keys of one shape
/// are one solid moved rigidly: what was evaluated for one is the other's too, moved by the motion
/// that carries one reference onto the other (`Rigid::between`).  A region's points, a sweep's
/// motion and an axis in space are read relative to it as a plane is (#1371).  A solid that reads
/// anything else standing in the world itself — a face family's stations, a motion read off a
/// march, a curve that may be traced through anything — has its pose in its shape as well, so
/// it is the same shape only where it stands where it stood; but a placement's source that does is
/// keyed as it is stated beside the placement's relative pose, so the placement moves it.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeKey {
    shape: Vec<f64>,
    pose: Basis,
    /// The largest number, in the world, a pose the shape reads was worked from: the reference's
    /// origin and each plane's, and one.
    reach: f64,
}

impl ShapeKey {
    /// Solid `si`'s key, as the drawing stands.
    pub fn of(sk: &Sketch, si: usize) -> ShapeKey {
        let pose = reference(sk, si);
        let reach = pose.o.iter().fold(1.0, |m: f64, x| m.max(x.abs()));
        let mut poses = Poses::Relative { to: pose, rigid: true, reach, by: Motion::identity(),
                                          copies: Vec::new() };
        let mut shape = reads_with(sk, si, 0.0, &|_| false, &mut poses);
        let Poses::Relative { rigid, reach, .. } = poses else { unreachable!() };
        if !rigid {
            shape.extend(pose.u.iter().chain(&pose.v).chain(&pose.o));
        }
        ShapeKey { shape, pose, reach }
    }

    /// Where its reference plane stands in the world.
    pub fn pose(&self) -> Basis {
        self.pose
    }

    /// Whether `other` is this solid's shape, wherever it stands: what was built against one, moved
    /// from this pose to the other's, is what the other would build — every number the same
    /// within `NEAR`.
    pub fn same_shape(&self, other: &ShapeKey) -> bool {
        self.shape.len() == other.shape.len()
            && near(&self.shape, &other.shape, self.reach.max(other.reach))
    }

    /// Whether `other` stands where this does, within `NEAR`: the same shape there is the same
    /// solid, unmoved.
    pub fn same_pose(&self, other: &ShapeKey) -> bool {
        let numbers = |b: &Basis| [b.u, b.v, b.o].concat();
        near(&numbers(&self.pose), &numbers(&other.pose), self.reach.max(other.reach))
    }
}

/// **Whether two readings of what a solid reads are one drawing** (#671): every number the same
/// within `NEAR` of the larger of each pair, or of the largest number either holds — so a solve
/// that settled a part again, leaving its numbers where its own step tolerance cannot tell them
/// apart, has changed nothing a build of it reads.
pub fn same_reads(a: &[f64], b: &[f64]) -> bool {
    let reach = a.iter().chain(b).fold(1.0f64, |m, x| m.max(x.abs()));
    a.len() == b.len() && near(a, b, reach)
}

/// Whether two keys are one drawing's: every number the same within `NEAR` of the larger of the
/// two, or of one — of the numbers alone, a key holding some that are no length (a digest, a
/// number not read) by which nothing else in it is to be measured.  A solve of the same statements
/// begun again leaves a coordinate a rounding away (the drawing solved to name a body's faces, and
/// solved again with its rounds made), which is no other body.  Not asked of a key an elaboration
/// made, which is read to the last bit (`MemoKey::bits`, #1980).
fn one_drawing(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && near(a, b, 1.0)
}

/// Whether two lists of numbers are one within `NEAR` of the larger of each pair, or of `reach`.
fn near(a: &[f64], b: &[f64], reach: f64) -> bool {
    a.iter().zip(b)
        .all(|(&a, &b)| a == b || (a - b).abs() <= NEAR * a.abs().max(b.abs()).max(reach))
}

/// **A result per solid, remembered against what it was built from** (`MemoKey`):
/// `curve_polyline`'s bargain, built again only where what it reads has moved.  Interior, so
/// `&Sketch` readers share it; a cache and not state, since a miss builds what a hit remembers.
/// A clone copies what is remembered (`Clone`), and remembers apart; a drawing changed only in
/// what some solids read shares it instead (`shared`, #994), each entry being read only where
/// its key holds.
///
/// **And what the passes of an elaboration before this one remembered, by key alone** (`carried`):
/// a pass that draws more solids before one moves its index, and another takes the index it was
/// remembered under, so what was built for it is looked up where no index takes it; until the
/// elaboration ends, and the latest of each solid after it (`settled`).
#[derive(Debug)]
#[allow(clippy::type_complexity)]
pub struct Memo<V>(std::rc::Rc<std::cell::RefCell<std::collections::BTreeMap<usize, (MemoKey, V)>>>,
                   std::rc::Rc<Vec<(MemoKey, V)>>);

impl<V> Default for Memo<V> {
    fn default() -> Memo<V> { Memo(Default::default(), Default::default()) }
}

impl<V: Clone> Clone for Memo<V> {
    fn clone(&self) -> Memo<V> {
        Memo(std::rc::Rc::new(self.0.as_ref().clone()), self.1.clone())
    }
}

impl<V> Memo<V> {
    /// Forget everything remembered.
    pub fn clear(&self) {
        self.0.borrow_mut().clear();
    }

    /// This memo itself, for a drawing changed only in what some solids read to remember into
    /// (`Caches::shared`, #994): what either works out is the other's wherever its key holds.
    pub(crate) fn shared(&self) -> Memo<V> {
        Memo(self.0.clone(), self.1.clone())
    }

}

impl<V: Clone> Memo<V> {
    /// What the next pass of an elaboration starts from: this, and each entry whose key says
    /// nothing of where the drawing numbers it kept by that key, whatever takes its index there.
    pub(crate) fn carried(self) -> Memo<V> {
        let held = self.0.borrow();
        let mut before: Vec<(MemoKey, V)> = held.values().filter(|(k, _)| k.anywhere).cloned().collect();
        before.extend(self.1.iter().filter(|(k, _)| !held.values().any(|(now, _)| now == k)).cloned());
        drop(held);
        Memo(self.0, std::rc::Rc::new(before))
    }

    /// What is left once an elaboration ends: of what its passes before the last remembered, the
    /// latest of each solid that does not stand under its own index in the drawing it ended with,
    /// by its name — a body only an earlier pass read the faces of is one an export builds on, and
    /// one still under the index it had there is lost to the solid that has it now, once that is
    /// built.
    pub(crate) fn settled(self, solids: &[crate::model::SolidE]) -> Memo<V> {
        let mut named: std::collections::BTreeSet<Vec<u8>> = self.0.borrow().iter()
            .map(|(&i, (k, _))| (i, k.of_solid()))
            .filter(|(i, name)| solids.get(*i).is_some_and(|s| s.name.as_bytes() == &name[..]))
            .map(|(_, name)| name).collect();
        let Memo(held, before) = self.carried();
        let before = before.iter().filter(|(k, _)| named.insert(k.of_solid())).cloned().collect();
        Memo(held, std::rc::Rc::new(before))
    }

    /// What is remembered for solid `i`, where it was built against `key`: under another index
    /// too, where the key says nothing of where the drawing numbers it (`MemoKey::anywhere`) — a
    /// pass that draws more solids before it moves its index.
    pub fn get(&self, i: usize, key: &MemoKey) -> Option<V> {
        let held = self.0.borrow();
        let others = held.values().chain(self.1.iter()).filter(|_| key.anywhere);
        held.get(&i).into_iter().chain(others).find(|(old, _)| old == key).map(|(_, v)| v.clone())
    }

    /// Remember `value` for solid `i`, built against `key`.
    pub fn put(&self, i: usize, key: MemoKey, value: V) {
        self.0.borrow_mut().insert(i, (key, value));
    }

    /// What is remembered for solid `i` against `key`, else what `build` makes, remembered.  The
    /// memo is not borrowed while `build` runs, so it may ask this memo of other solids.
    pub fn get_or(&self, i: usize, key: MemoKey, build: impl FnOnce() -> V) -> V {
        if let Some(v) = self.get(i, &key) {
            // (found under another index, it is this solid's from here on)
            if key.anywhere { self.put(i, key, v.clone()); }
            return v;
        }
        let v = build();
        self.put(i, key, v.clone());
        v
    }
}

/// **What was worked out of each solid wherever it stood** (#1371): the latest by solid, beside the
/// shape it was worked out of and where that stood (`ShapeKey`), asked where a memo keyed in the
/// world (`Memo`) holds nothing — so a solid only moved since is not worked out again.
#[derive(Clone, Debug)]
pub(crate) struct Rigidly<V>(std::cell::RefCell<std::collections::BTreeMap<usize, (ShapeKey, V)>>);

impl<V> Default for Rigidly<V> {
    fn default() -> Rigidly<V> { Rigidly(Default::default()) }
}

impl<V: Clone> Rigidly<V> {
    /// What is held of solid `i` where it is still the shape `key` is, and where it stood.
    pub(crate) fn get(&self, i: usize, key: &ShapeKey) -> Option<(Basis, V)> {
        self.0.borrow().get(&i).filter(|(was, _)| was.same_shape(key))
            .map(|(was, v)| (was.pose(), v.clone()))
    }

    /// Whether anything is held of solid `i`.
    pub(crate) fn holds(&self, i: usize) -> bool {
        self.0.borrow().contains_key(&i)
    }

    /// Hold `value`, worked out of solid `i` as `key` reads it.
    pub(crate) fn put(&self, i: usize, key: ShapeKey, value: V) {
        self.0.borrow_mut().insert(i, (key, value));
    }

    /// Forget everything held.
    pub(crate) fn clear(&self) {
        self.0.borrow_mut().clear();
    }
}

/// A digest as a key holds it: in two halves, each a whole number an f64 holds exactly (raw bits
/// could be a NaN, never equal).
pub(super) fn halves(digest: u64) -> [f64; 2] {
    [(digest >> 32) as f64, (digest & 0xffff_ffff) as f64]
}

/// What `said` says, as a key holds it.
pub(super) fn digest_read(said: &str) -> [f64; 2] {
    halves(crate::archive::digest_bytes(said.as_bytes()))
}

fn name_read(name: &str, v: &mut Vec<f64>) {
    v.push(name.len() as f64);
    v.extend(name.bytes().map(f64::from));
}

/// What a region's term reads of entity `e`, by its kind (#948): a point where it stands, a line
/// by its ends there, an axis by its numbers, a plane by its attitude, a face by its loops and its
/// plane (`p distance(<= 0mm, along: n) rim`, a countersink's rim), and anything else drawn by
/// its numbers, each of its points where it stands and the plane that point is drawn in — a
/// circle turned with its plane about a centre that stays moves no number of its own.  A body is
/// A panel's rails as paths read whole into `v`, each one that does not read as a number no
/// other key holds (#645, #953).
fn rails_reads(sk: &Sketch, rails: &[crate::model::Rail; 2], v: &mut Vec<f64>) {
    for r in rails {
        match r.path(sk) {
            Ok(p) => p.encode(v),
            Err(_) => v.push(UNREAD),
        }
    }
}

/// read as the body is: it is returned, for the walk to read.
fn entity_reads(sk: &Sketch, e: EntRef, v: &mut Vec<f64>, poses: &mut Poses) -> Option<u32> {
    v.push(e.kind as u32 as f64);
    match e.kind {
        EntKind::Point => poses.point(sk.world_point(e.i()), v),
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            poses.point(sk.world_point(l.p1 as usize), v);
            poses.point(sk.world_point(l.p2 as usize), v);
        }
        EntKind::Axis => poses.axis(sk, &sk.axes[e.i()], v),
        EntKind::Frame => poses.plane(&sk.basis(e.i()), v),
        EntKind::Face => face_reads(sk, e.i() as u32, v, poses),
        EntKind::Solid => return Some(e.i() as u32),
        _ => {
            // a curve may be traced through anything
            if e.kind == EntKind::Curve { poses.world(); }
            v.extend(sk.entity_params(e).iter().map(|&p| sk.params[p as usize].value));
            let mut planes = std::collections::BTreeSet::new();
            for c in sk.children(e).into_iter().filter(|c| c.kind == EntKind::Point) {
                poses.point(sk.world_point(c.i()), v);
                planes.extend(sk.plane_of(c.i()).filter(|&p| p < sk.frames.len()));
            }
            for b in planes.into_iter().map(|p| sk.basis(p)) {
                poses.plane(&b, v);
            }
        }
    }
    None
}

fn face_reads(sk: &Sketch, fi: u32, v: &mut Vec<f64>, poses: &mut Poses) {
    v.push(poses.id(EntKind::Face, fi as usize));
    let Some(f) = sk.faces.get(fi as usize) else { return };
    v.extend([f.plane.map_or(-1.0, |p| poses.id(EntKind::Frame, p as usize)), f.holes.len() as f64]);
    for (edges, edge_names) in f.boundaries() {
        v.push(edge_names.len() as f64);
        for name in edge_names { name_read(name, v); }
        v.push(edges.len() as f64);
        for e in edges {
            v.extend([e.kind as u32 as f64, poses.id(e.kind, e.i())]);
            // Closure depends on point identity, even when points share coordinates/parameters.
            let ends = crate::model::edge_ends(sk, *e);
            v.extend(ends.map_or([-1.0; 2], |(a, b)| [a, b].map(|p| poses.id(EntKind::Point, p as usize))));
            let params = sk.entity_params(*e);
            v.push(params.len() as f64);
            v.extend(params.iter().map(|&p| sk.params[p as usize].value));
            // a curve's stretch moves with more than its arguments: the contacts its interval is
            // read from, the unknown its trace is anchored at, the pose it starts from, and the
            // points it runs between (what `Sketch::curve_polyline` keys on, and the ends)
            // a point read in space or in another plane than the face's moves apart from it, and
            // a curve may be traced through anything (#412)
            if e.kind == EntKind::Curve || sk.children(*e).iter()
                .any(|c| c.kind == EntKind::Point && !drawn_in(sk, c.i(), f.plane)) {
                poses.world();
            }
            if e.kind == EntKind::Curve {
                let (a, b) = sk.curve_domain(e.i());
                v.extend(sk.curve_vars(e.i(), a));
                v.extend([b, sk.curve_home(e.i())]);
                v.extend(sk.curve_pose(e.i()).unwrap_or_default());
                v.extend(sk.tool_anchor(e.i()).into_iter().flat_map(|a| std::iter::once(a.home).chain(a.tail)));
                if let Some((p, q)) = ends {
                    for i in [p, q] { let (x, y) = sk.point_xy(i as usize); v.extend([x, y]); }
                }
            }
        }
    }
    // the page stands still, so a face of none reads no pose in the world: relative to the
    // reference, it is one more plane that moves
    if f.plane.is_some_and(|p| (p as usize) < sk.frames.len()) || !poses.in_world() {
        poses.plane(&face_basis(sk, f), v);
    }
}

fn motion_reads(sk: &Sketch,motion: u32,values: &mut Vec<f64>,poses: &mut Poses) {
    let mut pending = vec![motion];
    let mut seen = std::collections::BTreeSet::new();
    while let Some(i) = pending.pop() {
        if !seen.insert(i) { continue; }
        let Some(m) = sk.motions.get(i as usize) else { values.push(UNREAD); continue; };
        values.push(i as f64);
        // a joint's number the solve finds is read as it now stands, so the key moves exactly
        // when the solve moves it (`MotionE::rotation`)
        match m.def {
            crate::model::MotionDef::Rotation {axis,..} => {
                let (ratio,advance) = m.rotation(sk).unwrap_or((UNREAD,UNREAD));
                values.extend([0.,axis as f64,ratio,advance]);
                if let Some(axis) = sk.lines.get(axis as usize) {
                    for p in [axis.p1,axis.p2] { poses.point(sk.world_point(p as usize),values); }
                } else { values.push(UNREAD); }
            }
            crate::model::MotionDef::Translation {axis,..} => {
                values.extend([2.,axis as f64,m.advance(sk).unwrap_or(UNREAD)]);
                if let Some(axis) = sk.lines.get(axis as usize) {
                    for p in [axis.p1,axis.p2] { poses.point(sk.world_point(p as usize),values); }
                } else { values.push(UNREAD); }
            }
            crate::model::MotionDef::Turn {centre,..} => {
                let (ratio,_) = m.rotation(sk).unwrap_or((UNREAD,UNREAD));
                values.extend([3.,centre as f64,ratio]);
                if (centre as usize) < sk.points.len() {
                    poses.point(sk.world_point(centre as usize),values);
                    let b = sk.plane_of(centre as usize).map(|i| sk.basis(i));
                    poses.direction(b.map_or([0.,0.,1.],|b| b.normal()),values);
                } else { values.push(UNREAD); }
            }
            crate::model::MotionDef::Relative {source,observer} => {
                values.extend([1.,source as f64,observer as f64]);
                pending.extend([observer,source]);
            }
            crate::model::MotionDef::Inverse {of} => {
                values.extend([4.,of as f64]);
                pending.push(of);
            }
            // a drive's law, and every held number it may read where it now stands (#391 S5)
            crate::model::MotionDef::Driven {of,ref law,ref over} => {
                values.extend([6.,of as f64]);
                values.extend(law.bytes().chain([0]).chain(over.bytes()).map(f64::from));
                values.extend(sk.held.values().map(|h| sk.params[h.param as usize].value));
                pending.push(of);
            }
            // a frame along a path: the path's numbers and where the frame is drawn (#398 C)
            crate::model::MotionDef::Guided {ref guide,frame,frenet} => {
                poses.world();
                values.extend([7.,frame as f64,f64::from(u8::from(frenet)),guide.links.len() as f64,
                               f64::from(u8::from(guide.chain))]);
                for &link in &guide.links {
                    values.extend([link.kind as u8 as f64,link.i() as f64]);
                    for e in std::iter::once(link).chain(sk.children(link)) {
                        values.extend(sk.entity_params(e).iter().map(|&q| sk.params[q as usize].value));
                    }
                }
                match sk.frames.get(frame as usize).and_then(|f| f.chart.as_ref()) {
                    Some(c) => values.extend(c.o.iter().map(|&q| sk.params[q as usize].value)),
                    None => values.push(UNREAD),
                }
            }
            // a frame the drawing moves: the march it is read off, and where it now stands, from
            // which it carries (#398 F)
            crate::model::MotionDef::Followed {frame,ref over} => {
                poses.world();
                values.extend([8.,frame as f64]);
                values.extend(over.bytes().map(f64::from));
                values.extend(crate::follow::march_key(sk,over));
                if (frame as usize) < sk.frames.len() {
                    let b = sk.basis(frame as usize);
                    values.extend(b.o.into_iter().chain(b.u).chain(b.v));
                } else { values.push(UNREAD); }
            }
            crate::model::MotionDef::Joint {axis,ratio,advance} => {
                values.extend([5.,axis as f64,ratio,advance]);
                match sk.axes.get(axis as usize) {
                    Some(r) => poses.axis(sk,r,values),
                    None => values.push(UNREAD),
                }
            }
        }
    }
}

/// What the offsets a term was taken through read, and how many (`RegionTerm::through`).
fn through_reads(sk: &Sketch, t: &crate::model::RegionTerm, v: &mut Vec<f64>) {
    v.push(t.through.len() as f64);
    v.extend(t.through.iter().map(|n| n.read(sk).unwrap_or(UNREAD)));
}

/// What a join's operands read (`reads_with`'s `Join`): each a point where it stands, or a set's
/// terms with their numbers and where what each measures stands, a nested join's in turn; each
/// body a term reads the faces of added to `bodies`, to be keyed as the body is.
fn join_reads(sk: &Sketch, of: &[crate::model::Target], v: &mut Vec<f64>, bodies: &mut Vec<u32>,
              poses: &mut Poses) {
    use crate::model::{EntKind, RegionShape, Target};
    for t in of {
        let Target::Set { terms, .. } = t else {
            for e in t.entities() {
                if e.kind == EntKind::Point {
                    poses.point(sk.world_point(e.i()), v);
                }
            }
            continue;
        };
        for u in terms {
            v.extend([u.cmp as u8 as f64, u.lo.read(sk).unwrap_or(UNREAD), u.hi.unwrap_or(0.0)]);
            through_reads(sk, u, v);
            if let RegionShape::Join { of } = &u.shape {
                join_reads(sk, of, v, bodies, poses);
                continue;
            }
            for e in u.shape.entities() {
                bodies.extend(entity_reads(sk, e, v, poses));
            }
        }
    }
}
