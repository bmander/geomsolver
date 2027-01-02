//! A document's solids resolved: the material each is made of and what it reaches (the
//! dependency walks), and its term (`Csg`), each operand named by its route.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;
use crate::model::SolidE;

// -- resolving a document's solids into terms ---------------------------------------------------

/// Primitive material sources for a target: stock and additions, recursively, never cuts, a
/// placed copy one of them whole.  What a tool with no end is ended by is read past a copy where
/// it must be (`Materials`).
fn material_sources(sk: &Sketch, target: u32) -> Result<Vec<u32>, String> {
    let mut walk = Materials { sk, tool: None, clear: Default::default() };
    Ok(walk.of(&[target])?.into_iter().flat_map(|s| s.sources).collect())
}

/// Solids `sources` of a body's material as they stand in it: moved by `by`, the innermost step
/// first, from where a tool that reads them finds them; where they are found, for no step.
#[derive(Clone, Debug, Default)]
pub(crate) struct Stood {
    pub sources: Vec<u32>,
    pub by: Vec<Step>,
}

/// A step from where a solid is made to where a body made of a copy of it has it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Step {
    /// A placed copy's placement, or a mirror image's.
    Put(Put),
    /// The reflection the mirrored instance solid `.0` is of publishes it by (`Sketch::mirror_plane`).
    Image(u32),
}

impl Step {
    pub(crate) fn pose(self, sk: &Sketch) -> Result<crate::envelope::Motion, String> {
        match self {
            Step::Put(put) => put.pose(sk),
            Step::Image(o) => {
                let (at, n) = image_plane(sk, o)?;
                let len = crate::space::norm(n);
                let n = n.map(|x| x / len);
                let r = std::array::from_fn(|i| std::array::from_fn(|j|
                    f64::from(u8::from(i == j)) - 2.0 * n[i] * n[j]));
                let d = 2.0 * crate::plane::dot(at, n);
                Ok(crate::envelope::Motion::of_parts(r, [[0.; 3]; 3], n.map(|x| d * x), [0.; 3]))
            }
        }
    }
}

/// Where solid `by` reads solid `o`: reflected, where `o` is a mirrored instance's and `by` none of it
/// (`Sketch::reads_reflected`); nothing where `o` is read as it stands.
pub(super) fn read_by(sk: &Sketch, o: u32, by: u32) -> Option<crate::envelope::Motion> {
    if !sk.reads_reflected(o as usize, by as usize) { return None }
    Step::Image(o).pose(sk).ok()
}

/// The plane solid `o`'s mirrored instance is reflected in.
fn image_plane(sk: &Sketch, o: u32) -> Result<([f64; 3], [f64; 3]), String> {
    sk.mirror_plane(o as usize)
        .ok_or_else(|| format!("`{}`: its mirror's plane is not there", sk.solid_name(o as usize)))
}

impl Stood {
    /// Where its steps put it: none for no step.
    pub(crate) fn pose(&self, sk: &Sketch) -> Result<Option<crate::envelope::Motion>, String> {
        self.by.iter().try_fold(None, |pose: Option<crate::envelope::Motion>, step| {
            let next = step.pose(sk)?;
            Ok(Some(pose.map_or(next, |p| p.then(next))))
        })
    }

    /// Field `f` of one of its sources, read where the tool finds it, moved to where that stands: each
    /// pose enclosed, as a copy's own field is moved.
    pub(super) fn field(&self, sk: &Sketch, f: super::SpatialField) -> Result<super::SpatialField, String> {
        use crate::motion::MotionBounds;
        let fault = |e: crate::interval::Error| format!("material field: {e:?}");
        self.by.iter().try_fold(f, |f, step| match *step {
            Step::Put(Put::By(motion, at)) =>
                f.transformed(&crate::motion::Family::read(sk, motion as usize)?, at).map_err(fault),
            Step::Put(Put::Across(axis)) => f.posed(MotionBounds::reflection(axis)).map_err(fault),
            Step::Image(o) => {
                let (at, n) = image_plane(sk, o)?;
                MotionBounds::mirror(at, n).and_then(|pose| f.posed(pose)).map_err(fault)
            }
        })
    }
}

/// **The walk over a body's material** for `tool`, a tool with no end of its own: the stock and
/// additions of the body, each a primitive or a placed copy.
///
/// **A copy of what is made with the tool is read as its own stock and additions, where the copy
/// puts them** (#1913).  A tool that cuts a body, and a body made of a placed copy of it, is ended by
/// the copy's material, and the copy is of the body *cut*: read whole, the tool would be made from
/// itself.  A cut takes material away, so what is copied is within the box of its stock and
/// additions, which the tool goes through all the same.  Any other copy is one source, as it stands.
struct Materials<'a> {
    sk: &'a Sketch,
    /// The tool ended by it; none, and no copy is opened.
    tool: Option<u32>,
    /// The solids known not to be made with the tool.
    clear: std::collections::BTreeSet<u32>,
}

impl Materials<'_> {
    /// The material of `targets`, in the order they give it, each source once wherever it stands:
    /// first what no opened copy moves, then a `Stood` for each way one does.
    fn of(&mut self, targets: &[u32]) -> Result<Vec<Stood>, String> {
        let sk = self.sk;
        // each way a solid is reached, its steps with the outermost first, and whether through an
        // opened copy
        let mut ways: Vec<(Vec<Step>, bool)> = vec![(Vec::new(), false)];
        let mut out = vec![Stood::default()];
        let mut pending: Vec<(u32, usize, bool)> = targets.iter().rev().map(|&t| (t, 0, false)).collect();
        let mut active = std::collections::BTreeSet::new();
        let mut seen = std::collections::BTreeSet::new();
        while let Some((i, at, ready)) = pending.pop() {
            if seen.contains(&(i, at)) { continue; }
            let sol = sk.solids.get(i as usize).ok_or_else(|| format!("no solid at index {i}"))?;
            if ready { active.remove(&i); seen.insert((i, at)); continue; }
            if !active.insert(i) { return Err(format!("`{}`: cyclic material extents", sol.name)); }
            pending.push((i, at, true));
            let (steps, opened) = ways[at].clone();
            let mut reach = |o: u32, put: Option<Put>| {
                let mut steps = steps.clone();
                steps.extend(put.map(Step::Put));
                if sk.reads_reflected(o as usize, i as usize) { steps.push(Step::Image(o)); }
                let way = (steps, opened || put.is_some());
                let k = ways.iter().position(|w| *w == way).unwrap_or_else(|| { ways.push(way); ways.len() - 1 });
                (o, k, false)
            };
            if let SolidDef::Body { stock, on, .. } = &sol.def {
                let next: Vec<_> = std::iter::once(stock).chain(on).map(|&o| reach(o, None)).collect();
                pending.extend(next.into_iter().rev());
            } else if let Some((source, put)) = copied(&sol.def).filter(|_| self.made_with_tool(i)) {
                pending.push(reach(source, Some(put)));
            } else if !opened && (steps.is_empty() || self.tool.is_none()) {
                // (none is opened with no tool, and the first is what none moves: a source of a mirrored
                // instance read outside it stands reflected, and the tool may be that instance's too)
                if !out[0].sources.contains(&i) { out[0].sources.push(i); }
            } else {
                // from where the tool finds it: one a mirrored instance made, reflected already
                let mut by: Vec<Step> = steps.into_iter().rev().collect();
                if self.tool.is_some_and(|t| sk.reads_reflected(i as usize, t as usize)) {
                    match by.first() {
                        Some(Step::Image(o)) if sk.mirror_plane(*o as usize) == sk.mirror_plane(i as usize) => {
                            by.remove(0);
                        }
                        _ => by.insert(0, Step::Image(i)),
                    }
                }
                let k = if by.is_empty() { 0 } else { 1 };
                match out[k..].iter_mut().find(|s| s.by == by) {
                    Some(s) if s.sources.contains(&i) => {}
                    Some(s) => s.sources.push(i),
                    None => out.push(Stood { sources: vec![i], by }),
                }
            }
        }
        out.retain(|s| !s.sources.is_empty());
        Ok(out)
    }

    /// Whether copy `i` is of a body made with the tool: cut by it or kept with it, or by another
    /// tool with no end, ended by a body that is.
    fn made_with_tool(&mut self, i: u32) -> bool {
        let (sk, Some(tool)) = (self.sk, self.tool) else { return false };
        let mut of = i as usize;
        // (a chain of placements longer than the solids are many is a cycle, and of no body)
        for _ in 0..=sk.solids.len() {
            match sk.solids.get(of).and_then(|s| copied(&s.def)) {
                Some((source, _)) => of = source as usize,
                None => break,
            }
        }
        if !sk.solids.get(of).is_some_and(|s| matches!(s.def, SolidDef::Body { .. })) { return false; }
        let (mut met, mut pending) = (std::collections::BTreeSet::new(), vec![of as u32]);
        while let Some(j) = pending.pop() {
            if j == tool { return true; }
            if self.clear.contains(&j) || !met.insert(j) { continue; }
            let Some(s) = sk.solids.get(j as usize) else { continue };
            pending.extend(s.operands());
            if ends_nowhere(sk, j as usize) {
                pending.extend(applied_to(sk, j as usize).into_iter()
                    .flat_map(|b| material_sources(sk, b).unwrap_or_default()));
            }
        }
        self.clear.extend(met);
        false
    }
}

/// **A body an unbounded tool is applied to** (#737): a prism through everything, or a body over
/// its whole roll, is bounded by no body of its own but by the context it is applied in — every
/// body it, or a copy of it placed at a roll (a pattern's), is cut from or kept in common with.
/// `pose` is where the copies' placements put the tool for that body: none where the tool itself
/// is written there.
#[derive(Clone, Copy, Debug)]
pub struct Use {
    pub body: u32,
    pub pose: Option<crate::envelope::Motion>,
}

/// What puts a copy where it stands: a motion at a value of it, or the reflection of a mirror
/// image along an axis of the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Put { By(u32, f64), Across(u8) }

/// The solid `def` is a copy of and what puts the copy where it stands: a placed copy's, a mirror
/// image's, and none of any other solid.
pub(crate) fn copied(def: &SolidDef) -> Option<(u32, Put)> {
    match def {
        SolidDef::Placed { source, motion, at } => Some((*source, Put::By(*motion, at.value))),
        SolidDef::Mirrored { source, axis } => Some((*source, Put::Across(*axis))),
        _ => None,
    }
}

impl Put {
    /// The pose it puts a copy at, a reflection's improper.
    pub(crate) fn pose(self, sk: &Sketch) -> Result<crate::envelope::Motion, String> {
        match self {
            Put::By(motion, at) => placement(sk, motion, at),
            Put::Across(axis) => Ok(reflection(axis)),
        }
    }
}

/// The reflection of the world in the plane through its origin square to its axis `axis`.
pub(crate) fn reflection(axis: u8) -> crate::envelope::Motion {
    let sign = |i: usize| if i == axis as usize { -1. } else { 1. };
    let r = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { sign(i) } else { 0. }));
    crate::envelope::Motion::of_parts(r, [[0.; 3]; 3], [0.; 3], [0.; 3])
}

/// Each place tool `tool` is applied to a body, in the order the bodies stand (cuts before
/// commons): the body, and the placements from the copy written there down to the
/// tool, the outermost first — none where the tool itself is written there — with the reflection of a
/// mirrored instance wherever what it made is read from outside it (#1953).  A body cutting a
/// member's sweep that a union's sweep is distributed into (`distributed::lowered`) cuts the
/// union's.  **A body whose material the tool is, and which it leaves with no end, is such a tool
/// itself** (#1953, `Holders`): `both := { q | q in slot or q in block }` cut from a body, or kept with
/// one, is a use of `slot`.
pub(crate) fn each_use(sk: &Sketch, tool: usize, mut each: impl FnMut(u32, &[Step])) {
    each_use_as(sk, tool, |body, _, chain| each(body, chain));
}

/// `each_use`, and whether the tool cuts the body there or is kept in common with it.
fn each_use_as(sk: &Sketch, tool: usize, mut each: impl FnMut(u32, bool, &[Step])) {
    let held = Holders::of(sk, tool);
    let mut chain = Vec::new();
    for (b, s) in sk.solids.iter().enumerate() {
        let SolidDef::Body { through, bound, .. } = &s.def else { continue };
        for (k, &c) in through.iter().chain(bound).enumerate() {
            let cut = k < through.len();
            chain.clear();
            if sk.reads_reflected(c as usize, b) { chain.push(Step::Image(c)); }
            let mut at = c as usize;
            // a placement is of a solid built before it, but a model a program writes is held to
            // no such order: a walk longer than the solids are many is a cycle, and is no use
            for _ in 0..=sk.solids.len() {
                // a member's sweep a union's distributes into is a use of the union's (#684 C)
                if at == tool || super::distributed::union_of(sk, at) == tool {
                    each(b as u32, cut, &chain);
                    break;
                }
                if held.bodies.contains(&(at as u32)) {
                    held.down(sk, at as u32, &mut chain, 0, &mut |chain| each(b as u32, cut, chain));
                    break;
                }
                let Some((source, put)) = sk.solids.get(at).and_then(|s| copied(&s.def))
                    else { break };
                chain.push(Step::Put(put));
                if sk.reads_reflected(source as usize, at) { chain.push(Step::Image(source)); }
                at = source as usize;
            }
        }
    }
}

/// **What is made of `tool`, one with no end of its own, and has none for it** (#1953): the bodies
/// whose stock or what is in union with it is the tool, a copy of it or another such body, and
/// that nothing of theirs ends (`defined::ends_itself`).  What they are cut from or kept with ends the
/// tool, as what the tool itself is does.
pub(super) struct Holders {
    tool: u32,
    /// The bodies, each with no end.
    bodies: std::collections::BTreeSet<u32>,
    /// What each solid is a member of: the copies of it, and the bodies it is material of, one with an
    /// end among them.
    of: BTreeMap<u32, Vec<u32>>,
}

impl Holders {
    pub fn of(sk: &Sketch, tool: usize) -> Holders {
        let tool = tool as u32;
        let (mut bodies, mut of) = (std::collections::BTreeSet::new(), BTreeMap::<u32, Vec<u32>>::new());
        let mut made = std::collections::BTreeSet::from([tool]);
        let mut read = std::collections::BTreeSet::from([tool]);
        // a copy stands after its source and most bodies after their members, so once round finds
        // nearly all, and once more that it has
        loop {
            let before = made.len();
            for (i, s) in sk.solids.iter().enumerate() {
                let i = i as u32;
                if read.contains(&i) {
                    continue;
                }
                let body = match &s.def {
                    SolidDef::Body { stock, on, .. } if made.contains(stock) || on.iter().any(|o| made.contains(o)) => true,
                    def if copied(def).is_some_and(|(source, _)| made.contains(&source)) => false,
                    _ => continue,
                };
                read.insert(i);
                if !body {
                    made.insert(i);
                } else if !super::defined::ends_itself(sk, i) {
                    made.insert(i);
                    bodies.insert(i);
                }
            }
            if made.len() == before {
                break;
            }
        }
        for &i in &read {
            for m in material(&sk.solids[i as usize].def) {
                if made.contains(&m) && i != tool {
                    let of = of.entry(m).or_default();
                    if !of.contains(&i) { of.push(i); }
                }
            }
        }
        Holders { tool, bodies, of }
    }

    /// Each way the tool is material of body `at`, one of these, by the placements down to it after
    /// `chain`.
    fn down(&self, sk: &Sketch, at: u32, chain: &mut Vec<Step>, deep: usize, each: &mut dyn FnMut(&[Step])) {
        if deep > sk.solids.len() {
            return;
        }
        let def = &sk.solids[at as usize].def;
        let long = chain.len();
        chain.extend(copied(def).map(|(_, put)| Step::Put(put)));
        for m in material(def).collect::<std::collections::BTreeSet<_>>() {
            let here = chain.len();
            if sk.reads_reflected(m as usize, at as usize) { chain.push(Step::Image(m)); }
            if m == self.tool {
                each(chain);
            } else if self.of.contains_key(&m) {
                self.down(sk, m, chain, deep + 1, each);
            }
            chain.truncate(here);
        }
        chain.truncate(long);
    }

    /// The half-spaces that close `tool` where it is material of a body: those about the tool, and
    /// those each body it is in is kept within (`defined::planes_of`), the nearest body first, until
    /// they leave it no way out as `unsolved` reads them — each such set once, where the tool itself stands,
    /// and the body they close it in.
    fn closed(&self, sk: &Sketch, unsolved: super::defined::Unsolved)
        -> Vec<(u32, Vec<super::defined::Side>)> {
        use super::defined::Side;
        let mut out = Vec::new();
        let own = super::defined::planes_about_tool(sk, self.tool as usize);
        let Some(own) = own.filter(|_| !self.of.is_empty()) else { return out };
        let about = own.len();
        let mut pending = vec![(self.tool, None::<crate::envelope::Motion>, own, 0usize)];
        while let Some((at, pose, planes, deep)) = pending.pop() {
            if deep > sk.solids.len() { continue }
            for &p in self.of.get(&at).into_iter().flatten() {
                let pose = match (pose, read_by(sk, at, p)) {
                    (Some(q), Some(image)) => Some(q.then(image)),
                    (q, image) => q.or(image),
                };
                if let Some((_, put)) = copied(&sk.solids[p as usize].def) {
                    let Ok(next) = put.pose(sk) else { continue };
                    pending.push((p, Some(pose.map_or(next, |q| q.then(next))), planes.clone(), deep + 1));
                    continue;
                }
                let mut planes = planes.clone();
                for side in super::defined::planes_of(sk, p) {
                    let side = pose.map_or(side, |q| side.moved(q.inverse()));
                    if !planes.contains(&side) { planes.push(side); }
                }
                let ways: Vec<_> = planes.iter().map(Side::way).collect();
                if unsolved.closes(&ways[about..], &ways[..about]) {
                    if !out.contains(&(p, planes.clone())) { out.push((p, planes)); }
                } else if self.bodies.contains(&p) {
                    pending.push((p, pose, planes, deep + 1));
                }
            }
        }
        out
    }
}

/// What solid `def` is the material of, or a copy of: a body's stock and what is in union with it.
pub(super) fn material(def: &SolidDef) -> impl Iterator<Item = u32> + '_ {
    let (one, on) = match def {
        SolidDef::Body { stock, on, .. } => (Some(*stock), &on[..]),
        def => (copied(def).map(|(source, _)| source), &[][..]),
    };
    one.into_iter().chain(on.iter().copied())
}

/// Whether the plain sets about the bodies `tool` is material of leave it no way out (#1953).
pub(crate) fn closed_about(sk: &Sketch, tool: usize) -> bool {
    closes_about(sk, tool, super::defined::Unsolved::No)
}

/// `closed_about`, what the solve may still turn read as `unsolved` says.
pub(super) fn closes_about(sk: &Sketch, tool: usize, unsolved: super::defined::Unsolved) -> bool {
    !Holders::of(sk, tool).closed(sk, unsolved).is_empty()
}

/// **What the plain sets about the bodies `tool` is material of leave of it** (#1953), each a box where
/// the tool stands: a prism through everything kept within two half-spaces is ended by them, which no
/// solid has an end for, as far out as the section reaches between them.  Where they leave nothing
/// of it, the box is its own section's: there is nothing to end.
pub(crate) fn closings(sk: &Sketch, tool: usize) -> Vec<Box3> {
    closings_in(sk, tool, None)
}

/// `closings`, of body `body` alone, and of what is material of it, where one is given.
fn closings_in(sk: &Sketch, tool: usize, body: Option<u32>) -> Vec<Box3> {
    let of = body.map(|b| {
        let (mut of, mut at) = (vec![b], 0);
        while let Some(&i) = of.get(at) {
            at += 1;
            for m in material(&sk.solids[i as usize].def) { if !of.contains(&m) { of.push(m); } }
        }
        of
    });
    let mut out: Vec<Box3> = Vec::new();
    for (p, planes) in Holders::of(sk, tool).closed(sk, super::defined::Unsolved::No) {
        if of.as_ref().is_some_and(|of| !of.contains(&p)) { continue }
        let b = super::defined::box_of(&planes).or_else(|| super::defined::section_box(sk, tool));
        let Some(b) = b else { continue };
        let b = Box3 { lo: b.map(|r| r[0]), hi: b.map(|r| r[1]) };
        if !out.iter().any(|o| (o.lo, o.hi) == (b.lo, b.hi)) { out.push(b); }
    }
    out
}

/// The bodies tool `tool` is applied to (`Use`), each once, in index order: what an unbounded
/// tool is evaluated over, with no pose read.
pub fn applied_to(sk: &Sketch, tool: usize) -> Vec<u32> {
    let mut bodies = Vec::new();
    each_use(sk, tool, |b, _| bodies.push(b));
    bodies.sort_unstable();
    bodies.dedup();
    bodies
}

/// Whether tool `tool` cuts body `body`, itself, by a copy or as material of another tool.
fn cuts(sk: &Sketch, tool: usize, body: u32) -> bool {
    let mut any = false;
    each_use_as(sk, tool, |b, cut, _| any |= cut && b == body);
    any
}

/// **Every use of tool `tool`** (`Use`), each with the pose its copies' placements put the tool
/// at; a copy whose placement does not read is no use, as it builds nothing.  Each motion is read
/// once however many copies it places.
pub fn uses(sk: &Sketch, tool: usize) -> Vec<Use> {
    let mut families: BTreeMap<u32, Option<crate::motion::Family>> = BTreeMap::new();
    let mut out = Vec::new();
    each_use(sk, tool, |body, chain| {
        let mut pose: Option<crate::envelope::Motion> = None;
        // the outermost placement is applied last: each one below it goes first
        for &put in chain.iter().rev() {
            let local = match put {
                Step::Put(Put::By(motion, at)) => families.entry(motion)
                    .or_insert_with(|| crate::motion::Family::read(sk, motion as usize).ok())
                    .as_ref().and_then(|f| f.at(at).ok()),
                step => step.pose(sk).ok(),
            };
            let Some(local) = local else { return };
            pose = Some(pose.map_or(local, |p| p.then(local)));
        }
        out.push(Use { body, pose });
    });
    out
}

/// **The material of `body` tool `tool`, one with no end of its own, is ended by** (`Materials`): the
/// stock and additions of the body.  A set kept with it (#953, #1870, `defined::kept_endless`) is
/// ended by none of what the body's own late unions add (`faces::stratum`: the fill of a round of
/// its faces), which goes on after the set has bounded it and is made of the body so
/// bounded — read here, a rolled fill would be built before the body it is rolled on (#1869).  One that
/// cuts the body goes through what they add, as a prism does (#1968).
pub(crate) fn material_ending(sk: &Sketch, tool: usize, body: u32) -> Result<Vec<Stood>, String> {
    material_about(sk, tool, body).map(|(out, _)| out)
}

/// `material_ending`, and **each way the tool itself stands in the body's material**, as written or by a
/// copy, where planes close it there (#1953, #1968): what it makes there needs no end but theirs
/// (`closings_in`), and it is no source it is ended by.
pub(crate) fn material_about(sk: &Sketch, tool: usize, body: u32)
    -> Result<(Vec<Stood>, Vec<Stood>), String> {
    let mut walk = Materials { sk, tool: Some(tool as u32), clear: Default::default() };
    let mut out = if matches!(sk.solids[tool].def, SolidDef::Region { .. }) && !cuts(sk, tool, body) {
        let SolidDef::Body { stock, on, .. } = &sk.solids[body as usize].def else {
            return Ok(Default::default());
        };
        let [on, ..] = super::faces::stratum(sk, body as usize, on.iter().copied(), []);
        walk.of(&std::iter::once(*stock).chain(on).collect::<Vec<_>>())?
    } else {
        walk.of(&[body])?
    };
    let mut own: Vec<Stood> = Vec::new();
    for s in &out {
        for by in s.sources.iter().filter_map(|&o| copies_down_to(sk, o, tool as u32)) {
            let by = by.into_iter().chain(s.by.iter().copied()).collect();
            own.push(Stood { sources: vec![tool as u32], by });
        }
    }
    if own.is_empty() || closings_in(sk, tool, Some(body)).is_empty() {
        return Ok((out, Vec::new()));
    }
    for s in &mut out { s.sources.retain(|&o| copies_down_to(sk, o, tool as u32).is_none()); }
    out.retain(|s| !s.sources.is_empty());
    Ok((out, own))
}

/// The steps that put `tool` where solid `o` stands, the innermost first, where `o` is the tool or a copy
/// of it.
fn copies_down_to(sk: &Sketch, mut o: u32, tool: u32) -> Option<Vec<Step>> {
    let mut by = Vec::new();
    // (a chain of placements longer than the solids are many is a cycle, and of no tool)
    for _ in 0..=sk.solids.len() {
        if o == tool {
            by.reverse();
            return Some(by);
        }
        let (source, put) = copied(&sk.solids.get(o as usize)?.def)?;
        by.push(Step::Put(put));
        if sk.reads_reflected(source as usize, o as usize) { by.push(Step::Image(source)); }
        o = source;
    }
    None
}

/// The material of every one of `bodies` tool `tool` is ended by, each source once, in the order the
/// bodies give them: what the tool is evaluated over.
fn material_of(sk: &Sketch, tool: usize, bodies: &[u32]) -> Result<Vec<u32>, String> {
    let mut out: Vec<u32> = Vec::new();
    for &b in bodies {
        for m in material_ending(sk, tool, b)?.into_iter().flat_map(|s| s.sources) {
            if !out.contains(&m) { out.push(m); }
        }
    }
    Ok(out)
}

/// **Where tool `tool`, one with no end of its own, is ended** (#737, #1913): over each use of it and
/// each way the material of that use's body stands, the sources, and the pose that puts the tool
/// among them where they are found — the use's, then the way they stand undone, which says how far
/// off they are as moving them would.
///
/// Or `reach`, no solid's: the box plain sets, and the sides of prisms that cross it, close about it where
/// it stands (`closings`); `pose` then puts the tool as it is used among what it makes itself of the same
/// body, for a prism kept with its own copy turned goes past all the other leaves (#1968).
#[derive(Clone, Debug)]
pub(crate) struct End {
    pub sources: Vec<u32>,
    pub pose: Option<crate::envelope::Motion>,
    pub reach: Option<Box3>,
}

/// Every `End` of `tool`, or those of `by` alone where not every body it is applied to ends it (`Apart`).
pub(crate) fn ends(sk: &Sketch, tool: usize, by: Option<&[u32]>) -> Result<Vec<End>, String> {
    type Standing = Vec<(Vec<u32>, Option<Box3>, Option<crate::envelope::Motion>)>;
    let mut bodies: BTreeMap<u32, Standing> = BTreeMap::new();
    let mut out = Vec::new();
    for u in uses(sk, tool).into_iter().filter(|u| by.is_none_or(|by| by.contains(&u.body))) {
        if !bodies.contains_key(&u.body) {
            let (stood, own) = material_about(sk, tool, u.body)?;
            let mut standing: Standing = Vec::new();
            for s in stood { standing.push((s.sources.clone(), None, s.pose(sk)?)); }
            if !own.is_empty() {
                let boxes = closings_in(sk, tool, Some(u.body));
                for s in own {
                    let pose = s.pose(sk)?;
                    standing.extend(boxes.iter().map(|&b| (Vec::new(), Some(b), pose)));
                }
            }
            bodies.insert(u.body, standing);
        }
        for (sources, reach, stands) in &bodies[&u.body] {
            let pose = match (u.pose, stands.map(|q| q.inverse())) {
                (Some(p), Some(q)) => Some(p.then(q)),
                (p, q) => p.or(q),
            };
            out.push(End { sources: sources.clone(), pose, reach: *reach });
        }
    }
    out.extend(closings(sk, tool).into_iter().map(|b| End { sources: Vec::new(), pose: None, reach: Some(b) }));
    Ok(out)
}

/// **The span of a prism through everything** (#737) along the normal `n` of its section through
/// `o`: over each of its `ends`, the box `bounds_of` gives about the sources, read from where that
/// puts the section (`brep::geom::through_span`).  `None` for no end bounded.
pub(crate) fn through_span(sk: &Sketch, tool: usize, o: [f64; 3], n: [f64; 3],
                           mut bounds_of: impl FnMut(&[u32]) -> Result<Box3, String>)
    -> Result<Option<(f64, f64)>, String> {
    let mut spans = Vec::new();
    for e in ends(sk, tool, None)? {
        let b = match e.reach { Some(b) => b, None => bounds_of(&e.sources)? };
        let (o, n) = e.pose.map_or((o, n), |p| (p.point(o), p.vector(n)));
        spans.push((o, n, (b.lo, b.hi)));
    }
    Ok(crate::brep::geom::through_span(spans))
}

/// **The unknowns solid `si` is made over** (#953): each name a region's number reads — a term's
/// or its growth's — of every solid it is built on (`built_on`, through its operands and the
/// solids its terms read), each once in the order first met.  What a row over the solid binds,
/// so a half-space's height a volume sizes is a column of it.
pub fn region_unknowns(sk: &Sketch, si: usize) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    let mut pending = vec![si];
    while let Some(i) = pending.pop() {
        if !seen.insert(i) || i >= sk.solids.len() {
            continue;
        }
        if let SolidDef::Region { terms, .. } = &sk.solids[i].def {
            for t in terms {
                let numbers = [&t.lo].into_iter().chain(&t.grow).chain(&t.through);
                for n in numbers.filter_map(|n| n.free.as_ref()) {
                    if !out.contains(&n.0) {
                        out.push(n.0.clone());
                    }
                }
            }
        }
        pending.extend(built_on(sk, i).into_iter().rev());
    }
    out
}

/// Dependencies required to evaluate a solid, as distinct from its Boolean operands: an unbounded
/// tool's the material of the bodies it is applied to (`material_of`).
pub fn evaluation_operands(sk: &Sketch, i: usize) -> Result<Vec<u32>, String> {
    let s = sk.solids.get(i).ok_or_else(|| format!("no solid at index {i}"))?;
    if ends_nowhere(sk, i) { ended_by(sk, i, &applied_to(sk, i)) } else { Ok(s.operands()) }
}

/// Whether solid `i` has no end of its own, and is ended by the bodies it is applied to: a prism
/// through everything (#737), a set kept with a body (#953, #1870), a roll through everything (#271).
pub(crate) fn ends_nowhere(sk: &Sketch, i: usize) -> bool {
    match sk.solids[i].def {
        SolidDef::Through { .. } | SolidDef::Swept { roll: Roll::Through, .. } => true,
        SolidDef::Region { .. } => super::defined::kept_endless(sk, i),
        _ => false,
    }
}

/// What tool `i`, which `ends_nowhere`, is evaluated over where the material of `bodies` ends it: a
/// roll's own tool among it.
pub(super) fn ended_by(sk: &Sketch, i: usize, bodies: &[u32]) -> Result<Vec<u32>, String> {
    match sk.solids[i].def {
        SolidDef::Swept { source, .. } => Ok(std::iter::once(source).chain(material_of(sk, i, bodies)?).collect()),
        _ => material_of(sk, i, bodies),
    }
}

/// **What a solid is made of, and its tools of no end ended by that alone** (#1912): `root`, its
/// operands and the bodies its terms read the faces of, all the way down, and nothing that only ends a
/// tool.
///
/// **No end shows of a tool that only cuts bodies, or is kept in common with them**: past the material
/// of each, it leaves the same of it wherever it ends.  So a body beside, which `root` is not made of,
/// need not be built, nor be sound, to say where.  What is read so is `root` where it is not had with
/// each tool ended by every body it is applied to (`cad::recipe_walk`, `solid::validate_at`), and never
/// where it is.
pub(super) struct Apart { root: usize, pub among: std::collections::BTreeSet<usize> }

impl Apart {
    pub fn of(sk: &Sketch, root: usize) -> Apart {
        let mut among = std::collections::BTreeSet::new();
        let mut pending = vec![root];
        while let Some(i) = pending.pop() {
            let Some(s) = sk.solids.get(i).filter(|_| among.insert(i)) else { continue };
            pending.extend(s.operands().into_iter().map(|o| o as usize));
            pending.extend(super::faces::bodies_read(sk, i));
        }
        Apart { root, among }
    }

    /// The bodies that end solid `i` here, of those it is applied to: `None` where that is all of them,
    /// where it has an end of its own, and where one it is given shows (`shown`).
    pub fn ended(&self, sk: &Sketch, i: usize) -> Option<Vec<u32>> {
        if !ends_nowhere(sk, i) { return None }
        let all = applied_to(sk, i);
        let own: Vec<u32> = all.iter().copied().filter(|&b| self.among.contains(&(b as usize))).collect();
        // (a sweep's roll is its own reading, `roll::interval`, by every body: the material says nothing
        // of it here)
        let ends = !matches!(sk.solids[i].def, SolidDef::Swept { .. });
        ((!own.is_empty() || closed_about(sk, i)) && own.len() < all.len() && !(ends && self.shown(sk, i))).then_some(own)
    }

    /// Whether solid `i`, or a copy of it a placement or a mirror stands, is the root, or is read by
    /// what the root is made of as anything but what cuts a body or is kept in common with one.
    fn shown(&self, sk: &Sketch, i: usize) -> bool {
        let mut copies = vec![i];
        let mut k = 0;
        while let Some(&at) = copies.get(k) {
            k += 1;
            if at == self.root { return true }
            for &r in &self.among {
                let s = &sk.solids[r];
                let reads = |o: &u32| *o as usize == at;
                if super::faces::bodies_read(sk, r).contains(&at) { return true }
                match &s.def {
                    // one it leaves with no end is a tool as it is, and one with an end ends it
                    SolidDef::Body { stock, on, .. } => if reads(stock) || on.iter().any(reads) {
                        if !copies.contains(&r) && !super::defined::ends_itself(sk, r as u32) { copies.push(r); }
                    },
                    SolidDef::Placed { source, .. } | SolidDef::Mirrored { source, .. } =>
                        if reads(source) && !copies.contains(&r) { copies.push(r); },
                    _ => if s.operands().iter().any(reads) { return true },
                }
            }
        }
        false
    }
}

/// The solids solid `i` is built on (#572): what it is evaluated over (`evaluation_operands`, its
/// operands where that walk refuses), and a region's the solids its terms read — the body whose
/// faces a round reads.  Each once, in index order; nothing for no solid.
pub fn built_on(sk: &Sketch, i: usize) -> Vec<usize> {
    let Some(s) = sk.solids.get(i) else { return Vec::new() };
    let mut on: Vec<usize> = evaluation_operands(sk, i).unwrap_or_else(|_| s.operands())
        .into_iter().map(|o| o as usize).collect();
    if let SolidDef::Region { terms, .. } = &s.def {
        on.extend(terms.iter().flat_map(|t| t.shape.entities())
            .filter(|e| e.kind == crate::model::EntKind::Solid).map(|e| e.i()));
    }
    on.sort_unstable();
    on.dedup();
    on
}

/// **Every solid solid `si` is evaluated over, itself among them, validating none**: the solids
/// `evaluation_operands` reaches from it, as `validate_at` walks them with nothing checked — what
/// an object a host builds is drawn with (`Sketch::awaits_supply`, #671), which the host
/// validated.  A cycle is walked once.
pub fn operands_reached(sk: &Sketch, si: usize)
    -> Result<std::collections::BTreeSet<usize>, String> {
    let mut seen = std::collections::BTreeSet::new();
    let mut pending = vec![si];
    while let Some(i) = pending.pop() {
        if seen.insert(i) {
            pending.extend(evaluation_operands(sk, i)?.into_iter().map(|o| o as usize));
        }
    }
    Ok(seen)
}

/// **Why no order of the drawing's solids makes body `i`**, or nothing (E041): it is made of itself,
/// through the operands of what it is made of.  What ends a tool with no end of its own is nothing a
/// body is made of (#1913); but where that is itself made with the tool otherwise than by a copy
/// (`Materials`) — a sweep of a body the tool cuts — nothing says where the tool ends, which is said
/// of the tool.  `would` is the statement not yet made: the solid it joins to the body.
pub fn unmakeable(sk: &Sketch, i: u32, would: Option<u32>) -> Option<String> {
    let name = |i: u32| sk.solids[i as usize].name.clone();
    if !reaches(sk, i, i) {
        return None;
    }
    if leads(sk, i, i, |j| Ok(sk.solids[j].operands())) {
        return Some(match would {
            Some(tool) => format!("`{}` would be made of itself: `{}` is made of it", name(i), name(tool)),
            None => format!("`{}` is made of itself", name(i)),
        });
    }
    let tool = (0..sk.solids.len() as u32)
        .find(|&t| ends_nowhere(sk, t as usize) && reaches(sk, i, t) && reaches(sk, t, t));
    Some(match tool {
        Some(t) => format!("`{}` has no end of its own, and is ended by material made with it, so it \
            is made of itself: give it ends of its own, or leave it out of `{}`", name(t), name(i)),
        None => format!("`{}` is made of itself", name(i)),
    })
}

/// Does `from` reach `goal` through what each is evaluated over (`evaluation_operands`)?  The guard
/// on every walk that makes them.
pub fn reaches(sk: &Sketch, from: u32, goal: u32) -> bool {
    leads(sk, from, goal, |i| evaluation_operands(sk, i))
}

fn leads(sk: &Sketch, from: u32, goal: u32, on: impl Fn(usize) -> Result<Vec<u32>, String>) -> bool {
    let mut pending = vec![from];
    let mut seen = std::collections::BTreeSet::new();
    while let Some(i) = pending.pop() {
        if !seen.insert(i) { continue; }
        if sk.solids.get(i as usize).is_some() {
            let Ok(operands) = on(i as usize) else { return true };
            for o in operands {
                if o == goal { return true; }
                pending.push(o);
            }
        }
    }
    false
}

/// **Whether solid `from` is made from solid `goal`**: `goal` is `from`, or one of what it is built on
/// (`built_on`), however far down — the material a tool through everything is ended by among it.
pub(super) fn made_from(sk: &Sketch, from: u32, goal: u32) -> bool {
    let mut seen = vec![false; sk.solids.len()];
    let mut pending = vec![from as usize];
    while let Some(i) = pending.pop() {
        if i == goal as usize { return true }
        if i >= seen.len() || std::mem::replace(&mut seen[i], true) { continue }
        pending.extend(built_on(sk, i));
    }
    false
}

/// **Resolve a solid into primitives and a term.**  The term walk: a body is its stock, plus
/// everything in `union` with it, minus everything that `cut`s it, each operand resolved the
/// same way.
///
/// The document's order is irrelevant and the *statement* order inside a body is too: both
/// groups are sets. An explicit work stack accepts deep acyclic bodies and detects cycles in
/// sketches built directly through the model API as well as elaborated documents.
pub fn resolve(sk: &Sketch, si: usize, unit: f64) -> Csg {
    resolve_at(sk, si, unit, [0.0; 3])
}

// Choose a reachable source point before sweeping; never add a large world placement to
// local triangles only to subtract it again. Page input precision is still bounded by f64.
pub(super) fn frame_origin(sk: &Sketch, si: usize, unit: f64) -> [f64; 3] {
    first_placed(sk,si,|s,by| s.face().and_then(|f| face_poly(sk,f as usize,unit)).map(|p| by.point(p.lift(0))))
        // of no face: where a body a file gives stands (#993 stage 5)
        .or_else(|| first_placed(sk,si,|s,by| match &s.def {
            SolidDef::Given(_,at) => sk.stand_pose(at).map(|b| by.point(b.o)),
            _ => None,
        }))
        .unwrap_or([0.0; 3])
}

/// Where the motion `motion` puts what a placement at `at` (radians) carries.
pub(super) fn placement(sk: &Sketch, motion: u32, at: f64) -> Result<crate::envelope::Motion,String> {
    crate::motion::Family::read(sk,motion as usize).and_then(|m| m.at(at))
}

/// What `pick` makes of the first solid `si` is made of that it takes, under where the placements
/// above that solid put it (#697): its operands walked in order, a placement's source under the
/// placement's pose and a placement whose pose does not read passed over — the one walk of what
/// a solid's frame is (`frame_origin`) and what its shape key is read relative to (`reads`).
pub(super) fn first_placed<T>(sk: &Sketch, si: usize,
                              mut pick: impl FnMut(&crate::model::SolidE,crate::envelope::Motion) -> Option<T>)
    -> Option<T> {
    let mut pending = vec![(si,crate::envelope::Motion::identity())];
    let mut seen = std::collections::BTreeSet::new();
    while let Some((i,pose)) = pending.pop() {
        if !seen.insert(i) { continue; }
        let Some(s) = sk.solids.get(i) else { continue };
        if let Some((source,put)) = copied(&s.def) {
            if let Ok(local) = put.pose(sk) {
                pending.push((source as usize,local.then(pose)));
            }
            continue;
        }
        if let Some(found) = pick(s,pose) { return Some(found); }
        pending.extend(s.operands().into_iter().rev().map(|o| (o as usize,pose)));
    }
    None
}

pub(super) fn resolve_at(sk: &Sketch, si: usize, unit: f64, origin: [f64; 3]) -> Csg {
    resolve_with(sk, si, unit, origin, false)
}

/// **A box about solid `si`'s additive material** at `unit`, less `origin`: `resolve_at`'s, with a
/// body a file gives (#993 stage 2) stood in for by the box of its edges (`Given::extent`, read
/// once) and not meshed — what `mesh_unit` picks a faceting by, on the page's thread on every
/// edit, where meshing a read file of thousands of faces held the page for half a minute.
pub(super) fn extent_at(sk: &Sketch, si: usize, unit: f64, origin: [f64; 3]) -> Box3 {
    resolve_with(sk, si, unit, origin, true).bbox()
}

/// `resolve_at`; `boxed`, a given body is its edges' box (`extent_at`).
fn resolve_with(sk: &Sketch, si: usize, unit: f64, origin: [f64; 3], boxed: bool) -> Csg {
    let mut prims = Vec::new();
    let mut names = BTreeMap::new();
    let mut pending = vec![(si as u32, false)];
    let mut active = std::collections::BTreeSet::new();
    while let Some((i, ready)) = pending.pop() {
        if names.contains_key(&i) { continue; }
        if sk.solids.get(i as usize).is_none() { continue; }
        if ready {
            let term = build(sk, i, unit, origin, &mut prims, &names, boxed);
            names.insert(i, term);
            active.remove(&i);
        } else if active.insert(i) {
            pending.push((i, true));
            pending.extend(evaluation_operands(sk, i as usize).unwrap_or_default().into_iter().rev().map(|o| (o, false)));
        } else {
            names.insert(i, Term::Empty);
        }
    }
    let term = names.remove(&(si as u32)).unwrap_or(Term::Empty);
    // Extent sources are evaluation inputs, not part of a standalone cutter's geometry.
    // Preserve primitive order and avoid recursion for deeply nested terms.
    let mut ids = vec![None; prims.len()];
    let mut pending = vec![&term];
    while let Some(t) = pending.pop() {
        match t {
            Term::Prim(i) => { ids[*i] = Some(0); }
            Term::Union(a, b) | Term::Diff(a, b) | Term::Inter(a, b) => { pending.extend([a.as_ref(), b.as_ref()]); }
            Term::Empty => {}
        }
    }
    let mut kept = Vec::new();
    for (i, p) in prims.into_iter().enumerate() {
        if ids[i].is_some() { ids[i] = Some(kept.len()); kept.push(p); }
    }
    let mut term = term;
    let mut pending = vec![&mut term];
    while let Some(t) = pending.pop() {
        match t {
            Term::Prim(i) => { *i = ids[*i].expect("referenced primitive was retained"); }
            Term::Union(a, b) | Term::Diff(a, b) | Term::Inter(a, b) => { pending.extend([a.as_mut(), b.as_mut()]); }
            Term::Empty => {}
        }
    }
    Csg { prims: kept, term }
}

/// The named route from a body to each primitive, relative to the requested solid.
pub fn operand_paths(sk: &Sketch, si: usize) -> BTreeMap<String, String> {
    operand_primitives(sk, si).into_iter().map(|(k, (route, _))| (k, route)).collect()
}

/// Each primitive a solid is made of, keyed as its faces are named while the exact boundary is
/// built (`solid::exact`: the primitive's own name, a placed copy's under the placement): its
/// route from the solid (`plate`, `turned.boss`, empty for the solid itself) and its index.
/// The one walk a face's name is read by (#188).
pub(crate) fn operand_primitives(sk: &Sketch, si: usize) -> BTreeMap<String, (String, u32)> {
    let mut done: BTreeMap<u32, BTreeMap<String, (String, u32)>> = BTreeMap::new();
    let mut pending = vec![(si as u32,false)];
    let mut seen = std::collections::BTreeSet::new();
    while let Some((i,ready)) = pending.pop() {
        if done.contains_key(&i) { continue; }
        let Some(s) = sk.solids.get(i as usize) else { continue };
        if !ready {
            if !seen.insert(i) { continue; }
            pending.push((i,true));
            pending.extend(s.operands().into_iter().rev().map(|o| (o,false)));
            continue;
        }
        let mut paths = BTreeMap::new();
        match &s.def {
            SolidDef::Placed {source,..} | SolidDef::Mirrored {source,..} => {
                if let Some(source) = done.get(source) {
                    for (path, prim) in source.values() {
                        paths.insert(placed_name(&s.name,path),(path.clone(),*prim));
                    }
                }
            }
            SolidDef::Body { .. } => {
                for o in s.operands().into_iter().rev() {
                    let Some(operand) = sk.solids.get(o as usize) else { continue };
                    let name = step_through(s, operand);
                    let name = name.as_str();
                    if let Some(source) = done.get(&o) {
                        for (primitive,(path,prim)) in source {
                            // a swept solid's own sweep, split off as its stock, is the solid
                            // itself and adds no step to the route
                            let route = if operand.name == s.name { path.clone() }
                                else { placed_name(name,path) };
                            paths.insert(primitive.clone(),(route,*prim));
                        }
                    }
                }
            }
            _ => { paths.insert(s.name.clone(),(String::new(),i)); }
        }
        done.insert(i,paths);
    }
    done.remove(&(si as u32)).unwrap_or_default()
}

/// **A use's step** (#188, [0.149]): what `step_through` reads from the first segment a
/// statement's use put in an operand's name: the last segment, under the label of each named use
/// of a word it was made in (`rim#17`, `flatten::keys::labelled`) — `rim.taken` for the `taken` a
/// round named `rim` made, so two named rounds' faces stay apart.
fn route_step(name: &str) -> String {
    let segs: Vec<&str> = name.split('.').collect();
    let Some((leaf, before)) = segs.split_last() else { return name.to_string() };
    fn label<'s>(s: &&'s str) -> Option<&'s str> {
        let (l, id) = s.split_once('#')?;
        (!l.is_empty() && !id.is_empty() && id.bytes().all(|b| b.is_ascii_digit())).then_some(l)
    }
    before.iter().filter_map(label).chain(std::iter::once(*leaf)).collect::<Vec<_>>().join(".")
}

/// **The step operand `operand` adds to the route of a face through body `body`** (#188,
/// [0.149], #760): the operand's path as the body's scope writes it — `hub.body` for the `body`
/// of an instance `hub` beside it, `joint[1].pad` for the `pad` of an instance a `repeat`'s copy
/// holds (`SolidE::written`), `drill[1]` for the copy itself — so no two operands a document
/// names apart are named alike.  From the first segment a statement's use put there (`#17`, a
/// named use's `rim#17`) the rest is read by `route_step`, a named round's `rim.taken`; an
/// operand outside the body's scope (a solid an instance was given) is read by it whole.  The
/// one reading of a route's steps: the faces are named by it (`operand_primitives`, the recipe's
/// `steps`) and reached by it (`past_step`).
pub fn step_through(body: &SolidE, operand: &SolidE) -> String {
    step_between(body.written_name(), operand.written_name())
}

/// `step_through` by the two solids' written names (`SolidE::written_name`, `public_path`): what
/// a reader with no `SolidE` to hand walks a body by (the flattener's carrier of a face).
pub fn step_between(body: &str, written: &str) -> String {
    let scope = body.rsplit_once('.').map_or("", |(s, _)| s);
    let within = if scope.is_empty() { Some(written) }
        else { written.strip_prefix(scope).and_then(|r| r.strip_prefix('.')) };
    let Some(within) = within.filter(|w| !w.is_empty()) else { return route_step(written) };
    let segs: Vec<&str> = within.split('.').collect();
    match segs.iter().position(|s| s.contains('#')) {
        None => within.to_string(),
        Some(0) => route_step(within),
        Some(k) => format!("{}.{}", segs[..k].join("."), route_step(&segs[k..].join("."))),
    }
}

/// `step_through` without its leaf: the labels of the named uses (and the written steps) an
/// operand's faces are named under through `body`, empty for an operand of one step — what the
/// recipe lumps a body's lowered regions by and the stratum's layers read ([0.149]).
pub fn step_labels(body: &SolidE, operand: &SolidE) -> String {
    let mut step = step_through(body, operand);
    step.truncate(step.rfind('.').unwrap_or(0));
    step
}

/// Whether `route` begins with `operand`'s step through `body` (`step_through`), and the rest
/// of it past: a step written without a copy's index is any copy's (`faces::same_step`).
pub fn past_step<'r, S: AsRef<str>>(body: &SolidE, operand: &SolidE, route: &'r [S])
    -> Option<&'r [S]> {
    route_past(&step_through(body, operand), route)
}

/// The one body among solid `si`'s operands `path` past it is (`plate` of `part.plate`), written by
/// the document: not a face of one, nor every copy of one, nor what a round's use made.
pub fn body_reached<S: AsRef<str>>(sk: &Sketch, si: usize, path: &[S]) -> Option<usize> {
    let mut reached = std::collections::BTreeSet::new();
    let mut seen = std::collections::BTreeSet::new();
    let mut pending = vec![(si as u32, path)];
    while let Some((i, path)) = pending.pop() {
        let Some(s) = sk.solids.get(i as usize).filter(|_| seen.insert((i, path.len()))) else {
            continue;
        };
        if let SolidDef::Placed { source, .. } | SolidDef::Mirrored { source, .. } = &s.def {
            pending.push((*source, path));
            continue;
        }
        for o in s.operands() {
            let Some(operand) = sk.solids.get(o as usize) else { continue };
            // (a swept solid's own sweep adds no step: `operand_primitives`)
            if operand.name == s.name {
                pending.push((o, path));
                continue;
            }
            match past_step(s, operand, path) {
                Some([]) if !operand.written_name().contains('#') => { reached.insert(o); }
                Some(rest) if !rest.is_empty() => pending.push((o, rest)),
                _ => {}
            }
        }
    }
    reached.pop_first().filter(|_| reached.is_empty()).map(|o| o as usize)
}

/// Whether `route` begins with `step` (`step_through`'s), and the rest of it past.
pub fn route_past<'r, S: AsRef<str>>(step: &str, route: &'r [S]) -> Option<&'r [S]> {
    let n = step.split('.').count();
    let same = |(a, b): (&str, &S)| super::faces::same_step(b.as_ref(), a);
    (route.len() >= n && step.split('.').zip(route).all(same)).then(|| &route[n..])
}

pub(super) fn placed_name(name: &str,path: &str) -> String {
    if path.is_empty() { name.to_string() } else { format!("{name}.{path}") }
}

/// `bounds` widened to hold the additive material of term `t`: placed composite sources can contain
/// unions, and holes and other subtractions never enlarge an extent.
fn additive_bounds(t: &Term, prims: &[Prim], bounds: &mut Box3) {
    let mut pending = vec![t];
    while let Some(t) = pending.pop() {
        match t {
            Term::Prim(pi) => { bounds.add(prims[*pi].bbox.lo); bounds.add(prims[*pi].bbox.hi); }
            Term::Union(a, b) => pending.extend([a.as_ref(), b.as_ref()]),
            Term::Diff(a, _) | Term::Inter(a, _) => pending.push(a),
            Term::Empty => {}
        }
    }
}

fn build(
    sk: &Sketch,
    si: u32,
    unit: f64,
    origin: [f64; 3],
    prims: &mut Vec<Prim>,
    names: &BTreeMap<u32, Term>,
    boxed: bool,
) -> Term {
    let Some(sol) = sk.solids.get(si as usize) else { return Term::Empty };
    let name = sol.name.clone();
    if let Some((source,put)) = copied(&sol.def) {
        let Ok(pose) = put.pose(sk) else { return Term::Empty };
        // a facet reflected is walked the other way round, so its normal stays its loop's
        let turned = matches!(put,Put::Across(_));
        let paths = operand_paths(sk,source as usize);
        let Some(source) = names.get(&source) else { return Term::Empty };
        let mut term = source.clone();
        let mut mapped = BTreeMap::new();
        let mut pending = vec![&mut term];
        while let Some(t) = pending.pop() {
            match t {
                Term::Prim(i) => {
                    *i = *mapped.entry(*i).or_insert_with(|| {
                        let p = &prims[*i];
                        let facets = p.facets.iter().map(|f| {
                            let mut pts: Vec<[f64;3]> = f.pts.iter().map(|&p| {
                                let world = pose.point(std::array::from_fn(|k| p[k]+origin[k]));
                                std::array::from_fn(|k| world[k]-origin[k])
                            }).collect();
                            if turned { pts.reverse(); }
                            Facet {pts:pts.into(),n:pose.vector(f.n),face:f.face,smooth:f.smooth}
                        }).collect();
                        let path = paths.get(&p.of).map(String::as_str).unwrap_or(&p.of);
                        let mut copy = finish(facets,p.faces.clone(),&placed_name(&name,path));
                        // an exact B-rep's faces are whole paths, its solid's name first: the
                        // copy's are the placement's route in its stead (a given body's, #993)
                        if p.exact {
                            let of = format!("{}.",p.of);
                            copy.faces = p.faces.iter().map(|f| match f.strip_prefix(&of) {
                                Some(rest) => format!("{}.{rest}",copy.of),
                                None => f.clone(),
                            }).collect();
                            copy.exact = true;
                        }
                        let next = prims.len(); prims.push(copy); next
                    });
                }
                Term::Union(a,b) | Term::Diff(a,b) | Term::Inter(a,b) => pending.extend([a.as_mut(),b.as_mut()]),
                Term::Empty => {}
            }
        }
        return term;
    }
    let local = |mut p: FacePoly| {
        p.basis.o = std::array::from_fn(|k| p.basis.o[k] - origin[k]); p
    };
    if let SolidDef::Body { stock, on, through, bound } = &sol.def {
        let operand = |i: &u32| names.get(i).cloned().unwrap_or(Term::Empty);
        let mut t = operand(stock);
        for a in on { t = Term::Union(Box::new(t), Box::new(operand(a))); }
        for b in through { t = Term::Diff(Box::new(t), Box::new(operand(b))); }
        for c in bound { t = Term::Inter(Box::new(t), Box::new(operand(c))); }
        return t;
    }
    if let SolidDef::Family { .. } = sol.def {
        let Ok(family) = super::family::built(sk, si as usize, unit) else { return Term::Empty };
        prims.push(family.primitive(origin, &name));
        return Term::Prim(prims.len()-1);
    }
    // a body a file gives (#993 stage 2): its B-rep's own mesh, as its exact evaluation meshes it
    // (`evaluated::brep_facets`), each face its whole path — the solid's name and the face's
    if let SolidDef::Given(g, at) = &sol.def {
        let Some(at) = sk.stood(at) else { return Term::Empty };
        let b = g.brep();
        let face = |k: usize| {
            crate::brep::topo::FaceOrigin::under(&name, b.faces()[k].name.joined()).joined()
        };
        let mm = super::cad::millimetres(sk);
        if boxed {
            // its box, read once (`Given::extent`), all of it a stand-in's face 0
            let (lo, hi) = g.extent_stood(&at);
            if !lo[0].is_finite() { return Term::Empty }
            let at = |p: [f64; 3]| -> [f64; 3] { std::array::from_fn(|k| p[k] / mm - origin[k]) };
            let faces = (0..b.faces().len().min(1)).map(face).collect();
            prims.push(super::primitive::cuboid(at(lo), at(hi), faces, &name));
            return Term::Prim(prims.len() - 1);
        }
        let faces: Vec<String> = (0..b.faces().len()).map(face).collect();
        let index: Vec<usize> = (0..faces.len()).collect();
        let Ok(m) = super::evaluated::brep_facets(&g.stood(&at), mm, unit, &index, origin) else { return Term::Empty };
        if m.facets.is_empty() { return Term::Empty }
        prims.push(Prim { facets: m.facets, bbox: m.bbox, faces, of: name, exact: true });
        return Term::Prim(prims.len() - 1);
    }
    // a developable panel's band (#645): faceted from its rulings
    if let Some(band) = super::sheet::band(sk, si as usize, unit) {
        let Ok(band) = band else { return Term::Empty };
        prims.push(band.primitive(origin, &name));
        return Term::Prim(prims.len() - 1);
    }
    // a region: its meridian's loops turned once about its axis, the holes taken out
    if let SolidDef::Region { .. } = sol.def {
        let Ok(super::region::Form::Meridian(m)) = super::region::form(sk, si as usize) else {
            return Term::Empty;
        };
        let mut term = Term::Empty;
        let (axis, full) = (((0.0, 0.0), (0.0, 1.0)), std::f64::consts::TAU);
        for (i, p) in super::region::face_polys(&m, unit).into_iter().map(local).enumerate() {
            let Some(prim) = revolve(&p, axis, full, crate::model::Sense::Ccw, unit, &name) else {
                return Term::Empty;
            };
            prims.push(prim);
            let next = Term::Prim(prims.len() - 1);
            term = if i == 0 { next } else { Term::Diff(Box::new(term), Box::new(next)) };
        }
        return term;
    }
    let Some(face) = sol.face() else { return Term::Empty };
    let Ok(polys) = face_polys(sk, face as usize, unit) else { return Term::Empty };
    // through everything (#737): across the material of every body it is applied to, read where
    // each use puts the section — the terms stand `origin` off the world, and a pose moves the
    // world, so the section and each box are read in the world
    let through_extent = if let SolidDef::Through { .. } = sol.def {
        let basis = polys[0].basis;
        let bounds = |sources: &[u32]| -> Result<Box3, String> {
            let mut bounds = Box3::empty();
            for i in sources {
                let t = names.get(i).ok_or("a material source not built before its cutter")?;
                additive_bounds(t, &prims, &mut bounds);
            }
            if bounds.is_empty() { return Ok(bounds); }
            Ok(Box3::of([bounds.lo, bounds.hi].map(|p| std::array::from_fn(|k| p[k] + origin[k]))))
        };
        match through_span(sk, si as usize, basis.o, basis.normal(), bounds) {
            Ok(Some(span)) => Some(span),
            _ => return Term::Empty,
        }
    } else { None };
    let taper = match &sol.def { SolidDef::Prism { draft: Some(d), .. } => d.value.dtan(), _ => 0.0 };
    let mut term = Term::Empty;
    for (i, p) in polys.into_iter().map(local).enumerate() {
        let built = match &sol.def {
            // a draft shrinks the outer loop and grows each hole: their prisms are subtracted
            SolidDef::Prism { from, to, .. } => prism(&p, from.value, to.value, primitive::loop_taper(i, taper), &name),
            SolidDef::Through { .. } => {
                let (lo, hi) = through_extent.expect("through extent was resolved before sweeping");
                prism(&p, lo, hi, 0.0, &name)
            }
            SolidDef::Revolve { face, axis, sweep, sense } => {
                let Some(ab) = sk.revolve_axis(*face, *axis) else { return Term::Empty };
                revolve(&p, ab, sweep.value, *sense, unit, &name)
            }
            SolidDef::Body { .. } | SolidDef::Placed { .. } | SolidDef::Mirrored { .. }
                | SolidDef::Swept { .. } | SolidDef::Region { .. }
                | SolidDef::Family { .. } | SolidDef::Given(..) | SolidDef::Empty => unreachable!(),
        };
        let Some(p) = built else { return Term::Empty };
        prims.push(p);
        let next = Term::Prim(prims.len() - 1);
        term = if i == 0 { next } else { Term::Diff(Box::new(term), Box::new(next)) };
    }
    term
}
