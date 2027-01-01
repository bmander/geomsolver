//! Solids of one binding (#566): a closed instance's solids are a function of its definition and
//! its arguments, so instances given the same are one evaluation placed by each one's frame.
//!
//! The language says which solids those are: it stamps each solid a closed instance makes with an
//! opaque key and the frame the instance stands in (`Binding`), and this module knows nothing
//! else of it — no definition, no argument, no Solvent.  Of the solids sharing a key, the first
//! by index is evaluated as its own (the *representative*); every other is the representative's
//! evaluation moved by the motion carrying the representative's frame onto its own, and its faces
//! renamed from the one instance's names to the other's (`Sketch::bound`).  A solid that only says
//! another — `x in f`, a body of its stock alone — is a copy of it as well, so a copy is followed
//! through all of them to the one solid they are a build of (`Sketch::copied`).

use super::*;
use crate::plane::Basis;
use crate::solid::Rigid;

/// **What a solid is a function of**, where a closed instance made it: the key the language gave
/// it, which every solid of the same definition, arguments and path in the body shares, and where
/// the instance stands.
#[derive(Clone, Debug, PartialEq)]
pub struct Binding {
    /// Opaque: equal exactly where the solids are one function of one binding.
    pub key: String,
    /// Which part it is, its numbers left out: the same for every instance of one definition
    /// drawn alike whatever it is given, and unchanged by a numeric edit — what a part's palette
    /// colour is drawn from (#676).  Opaque too.
    pub part: String,
    /// The instance's prefix, as the solid's name and every name it reads start with: what a
    /// shared evaluation's names are rewritten from and to.
    pub at: String,
    /// The frame the instance stands in (`Sketch::frames`), `None` for the world.
    pub frame: Option<u32>,
    /// Where the instance is a copy of a `ring`'s body past the first: that frame turned `k`
    /// steps of `τ/n` about the ring's centre, as the copy's entities are (`Turn`).
    pub turn: Option<(EntRef, u32, u32)>,
    /// Where the instance is mirrored (#578): the axis of the frame it stands in that its image
    /// reverses — 0 its `u` (the mirror in its side plane), 1 its `v` (its front), 2 its normal
    /// (its top).  Its body is solved where it stands unmirrored, and the solid is that
    /// evaluation reflected in the frame's plane square to the axis (`Rigid::reflection`).  Not
    /// part of the key: a left and a right of one binding are one evaluation, and the hand is
    /// recorded here, beside it, for whoever asks which is which.
    pub mirror: Option<u8>,
}

/// A solid read as another's evaluation placed (`Sketch::bound`): the representative, the motion
/// carrying its own evaluation onto where this one's preimage stands, the reflection a mirrored
/// one is published by after it (#578), and how its names are rewritten.
#[derive(Clone, Debug)]
pub struct Bound {
    pub rep: usize,
    pub raw: Rigid,
    pub mirror: Option<Rigid>,
    pub names: Naming,
}

/// **An evaluation's names read as another solid's** (#566): each prefix the first of a pair
/// rewritten to the second, in turn — an instance's to its copy's — and any other name left as it is
/// (a face's own `near`, a route).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Naming {
    pub steps: Vec<(String, String)>,
    /// The solid's own name, and the steps its faces' routes take before the representative's,
    /// where it says the representative through others (`Sketch::copied`): `None` for a solid
    /// that is the representative's own under another instance.
    pub own: Option<(String, String)>,
}

impl Naming {
    fn between(from: &str, to: &str) -> Naming {
        Naming { steps: vec![(from.to_string(), to.to_string())], own: None }
    }

    /// Whether every name is left as it is.
    pub fn still(&self) -> bool {
        self.own.is_none() && self.steps.iter().all(|(a, b)| a == b)
    }

    pub fn name(&self, s: &str) -> String {
        self.steps.iter().fold(s.to_string(), |s, (from, to)| match s.strip_prefix(from.as_str()) {
            Some(rest) => format!("{to}{rest}"),
            None => s,
        })
    }
}

impl Bound {
    /// The motion carrying the representative's own evaluation onto this solid as it is
    /// published: `raw`, then reflected where it is mirrored.
    pub fn motion(&self) -> Rigid {
        self.mirror.map_or(self.raw, |m| m.after(&self.raw))
    }

    /// The bindings solid `i` is read through, in the order they are asked: this one, and where
    /// its representative is another and it is mirrored, its own evaluation reflected — which a
    /// representative's refusal falls back to, so the solid is never published unreflected.
    pub fn tried(self, i: usize) -> impl Iterator<Item = Bound> {
        let alone = (self.rep != i && self.mirror.is_some()).then(|| Bound {
            rep: i, raw: Rigid::identity(), mirror: self.mirror, names: Naming::default(),
        });
        std::iter::once(self).chain(alone)
    }
}

impl Sketch {
    /// **Solid `i` as its binding's representative placed** (#566): `None` for a solid with no
    /// binding and for the representative itself, unmirrored.  A solid whose binding does not
    /// hold for its peers — a swept solid (meshed elsewhere, by solid), or one reaching a solid
    /// no instance of its binding made (a tool joined from outside the instance) — is its own
    /// representative.  A mirrored solid (#578) is always placed: its representative's own
    /// evaluation, which may be its own, carried where its preimage stands and reflected there.
    pub fn bound(&self, i: usize) -> Option<Bound> {
        self.bound_where(i, false)
    }

    /// `bound`, a closed instance's swept solid placed too where `swept` (`shares_where`): what
    /// the exact export asks (`brep::export::exact`), since a sweep's own build, which no field
    /// meshes, is as much a function of the instance's definition and arguments as any solid's.
    pub fn bound_where(&self, i: usize, swept: bool) -> Option<Bound> {
        let b = self.solids.get(i)?.binding.as_ref()?;
        let rep = self.peers_where(i, swept).and_then(|mut p| p.next()).filter(|&j| j < i).unwrap_or(i);
        let mirror = match b.mirror {
            Some(_) => Some(self.mirror_of(i)?),
            None if rep == i => return None,
            None => None,
        };
        let from = &self.solids[rep].binding.as_ref()?.at;
        let raw = if rep == i { Rigid::identity() } else {
            Rigid::between(&self.binding_pose(rep)?, &self.binding_pose(i)?)
        };
        Some(Bound { rep, raw, mirror, names: Naming::between(from, &b.at) })
    }

    /// **The solid swept solid `i` is a copy of, followed to its end** (#668): its binding's
    /// representative placed (`bound_where`), and past it, or where it has none, the solid it only
    /// says — what a placement moves (`x in f`, `x at τ`), a body's stock where the body states
    /// nothing more — and that one's in turn, so nine planets, each a gear of one binding turned to
    /// its own mesh in an instance of its own and carried to its own place, are one build.  A swept
    /// solid's faces are named by the body they were made in through every one of these
    /// (`brep::export::exact`), so only an instance's names are rewritten.  `None` for a solid that
    /// is its own.  A solid with no sweep is its binding's alone (`bound`): a placement of one names
    /// its faces its own.  A mirrored solid is where a chain stops: it is its own evaluation
    /// reflected, and what says it says that.
    pub fn copied(&self, i: usize) -> Option<Bound> {
        let mut found = self.bound_where(i, true);
        if found.as_ref().is_some_and(|b| b.mirror.is_some()) || !crate::solid::cad::contains_sweep(self, i) {
            return found;
        }
        let mirrored = |j: usize| self.solids[j].binding.as_ref().is_some_and(|b| b.mirror.is_some());
        let mut route: Vec<String> = Vec::new();
        let mut said = false;
        loop {
            let at = found.as_ref().map_or(i, |b| b.rep);
            // a representative that is mirrored is read unreflected, and what it says is another's
            if mirrored(at) { break }
            let Some((source, pose, step)) = self.said(at).filter(|&(s, ..)| !mirrored(s)) else { break };
            let next = self.bound_where(source, true);
            let (mut raw, mut steps) = found.map_or((Rigid::identity(), Vec::new()), |b| (b.raw, b.names.steps));
            raw = raw.after(&pose);
            let mut rep = source;
            if let Some(b) = next {
                raw = raw.after(&b.raw);
                // the names nearest the build are read first
                steps.splice(0..0, b.names.steps);
                rep = b.rep;
            }
            route.extend(step);
            said = true;
            found = Some(Bound { rep, raw, mirror: None, names: Naming { steps, own: None } });
        }
        if said {
            if let Some(b) = &mut found {
                b.names.own = Some((self.solids[i].name.clone(), route.join(".")));
            }
        }
        found
    }

    /// The body of swept material solid `i` only says, the motion it stands it by, and the step a
    /// face's route takes through it: what a placement moves, or the stock of a body that states
    /// nothing more.
    fn said(&self, i: usize) -> Option<(usize, Rigid, Option<String>)> {
        let (source, pose, step) = match &self.solids[i].def {
            SolidDef::Placed { source, motion, at } => {
                let pose = crate::motion::Family::read(self, *motion as usize).ok()?.at(at.value).ok()?;
                let m = crate::solid::cad::placement_matrix(pose, 1.0);
                (*source, Rigid {
                    r: std::array::from_fn(|i| std::array::from_fn(|j| m[4 * i + j])),
                    t: std::array::from_fn(|i| m[4 * i + 3]),
                }, None)
            }
            SolidDef::Body { stock, on, through, bound }
                if on.is_empty() && through.is_empty() && bound.is_empty() => {
                let (body, stock_) = (&self.solids[i], self.solids.get(*stock as usize)?);
                let step = (body.name != stock_.name).then(|| crate::solid::step_through(body, stock_));
                (*stock, Rigid::identity(), step)
            }
            _ => return None,
        };
        let source = source as usize;
        crate::solid::cad::swept_body(self, source).then_some((source, pose, step))
    }

    /// **The reflection a mirrored solid is published by** (#578): in the plane of the frame its
    /// instance stands in square to the axis its image reverses — `None` for any other solid.
    pub fn mirror_of(&self, i: usize) -> Option<Rigid> {
        let axis = self.solids.get(i)?.binding.as_ref()?.mirror?;
        Some(Rigid::reflection(&self.binding_pose(i)?, axis))
    }

    /// **Whether solid `by` reads its operand `o` reflected** (#1835): `o` is a mirrored instance's
    /// and `by` none of that instance's.  What the instance made reads what it made where its body
    /// was solved, and is reflected whole (`bound`); anything else reads `o` as it is published
    /// (`mirror_of`), whoever builds it: a recipe, a sweep's tool, a field, a meter.
    pub fn reads_reflected(&self, o: usize, by: usize) -> bool {
        let binding = |i: usize| self.solids.get(i).and_then(|s| s.binding.as_ref());
        binding(o).is_some_and(|b| b.mirror.is_some() && binding(by).is_none_or(|c| c.at != b.at))
    }

    /// The plane a mirrored solid is reflected in (`mirror_of`): a point of it and its normal.
    pub(crate) fn mirror_plane(&self, i: usize) -> Option<([f64; 3], [f64; 3])> {
        let axis = self.solids.get(i)?.binding.as_ref()?.mirror?;
        let at = self.binding_pose(i)?;
        Some((at.o, match axis { 0 => at.u, 1 => at.v, _ => at.normal() }))
    }

    /// Whether solid `i` is one of several solids of one binding: what another solid's recipe
    /// then asks `exact_solid` for, the representative's B-rep built once and placed.
    pub fn shared(&self, i: usize) -> bool {
        self.shared_where(i, false)
    }

    /// `shared`, its swept solids too where `swept` (`bound_where`).
    pub fn shared_where(&self, i: usize, swept: bool) -> bool {
        self.peers_where(i, swept).is_some_and(|mut p| p.next().is_some())
    }

    /// The other solids of solid `i`'s binding, by index, where it holds for `i`
    /// (`shares_where`) and they are made as `i` is (`alike`).
    fn peers_where(&self, i: usize, swept: bool) -> Option<impl Iterator<Item = usize> + '_> {
        let key = &self.solids.get(i)?.binding.as_ref()?.key;
        self.shares_where(i, swept).then(|| (0..self.solids.len()).filter(move |&j| {
            j != i && self.solids[j].binding.as_ref().is_some_and(|c| c.key == *key) && self.shares_where(j, swept)
                && self.alike(i, j)
        }))
    }

    /// Whether solid `i`'s evaluation is its binding's: every solid it reaches was made by its
    /// own instance, and nothing it reaches is meshed elsewhere — but where `swept`, a sweep of
    /// the instance's own (its motion the instance's), whose exact build no field meshes.
    fn shares_where(&self, i: usize, swept: bool) -> bool {
        let Some(at) = self.solids[i].binding.as_ref().map(|b| &b.at) else { return false };
        let mut pending = vec![i as u32];
        let mut seen = std::collections::BTreeSet::new();
        while let Some(j) = pending.pop() {
            if !seen.insert(j) {
                continue;
            }
            let Some(s) = self.solids.get(j as usize) else { return false };
            let own = s.binding.as_ref().is_some_and(|b| b.at == *at);
            let alone = match s.def {
                SolidDef::Swept { motion, .. } => !swept || !self.motions.get(motion as usize)
                    .is_some_and(|m| m.name.starts_with(at.as_str())),
                _ => false,
            };
            if !own || alone {
                return false;
            }
            match crate::solid::evaluation_operands(self, j as usize) {
                Ok(o) => pending.extend(o),
                Err(_) => return false,
            }
        }
        true
    }

    /// **Whether solids `i` and `j`, of one binding, are made alike as the whole drawing leaves them**
    /// (#1948): of the same operands by the same words, each the other's under its own instance, all
    /// the way down, and so are the bodies whose faces they read.  The key says what the definition
    /// makes; a statement outside it may join one instance's solid to another of its own
    /// (`one.boss union one.body`), and then the two are two figures.  So are the bodies the solve
    /// reads to draw either instance (`sizing`): one changed draws every solid of its instance anew.
    pub fn alike(&self, i: usize, j: usize) -> bool {
        let binding = |k: usize| self.solids.get(k).and_then(|s| s.binding.as_ref());
        let (Some(a), Some(b)) = (binding(i), binding(j)) else { return false };
        let mut pending = vec![(i, j)];
        for m in self.sizing() {
            let Some(c) = binding(m) else { continue };
            for (one, other) in [(a, b), (b, a)] {
                let Some(within) = c.at.strip_prefix(one.at.as_str()) else { continue };
                let same = |d: &Binding| d.key == c.key && d.at.strip_prefix(other.at.as_str()) == Some(within);
                let Some(n) = (0..self.solids.len()).find(|&n| binding(n).is_some_and(same)) else { return false };
                pending.push(if std::ptr::eq(one, a) { (m, n) } else { (n, m) });
            }
        }
        let mut seen = std::collections::BTreeSet::new();
        while let Some((x, y)) = pending.pop() {
            if !seen.insert((x, y)) {
                continue;
            }
            let (Some(p), Some(q)) = (binding(x), binding(y)) else { return false };
            let within = p.at.strip_prefix(a.at.as_str()).zip(q.at.strip_prefix(b.at.as_str()));
            if p.key != q.key || within.is_none_or(|(p, q)| p != q) {
                return false;
            }
            let (Some(x), Some(y)) = (self.made_of(x), self.made_of(y)) else { return false };
            if x.len() != y.len() || x.iter().zip(&y).any(|(x, y)| x.len() != y.len()) {
                return false;
            }
            pending.extend(x.into_iter().flatten().zip(y.into_iter().flatten()));
        }
        true
    }

    /// The solids whose material the solve reads: what an equation the drawing is driven by measures,
    /// and what a scenario that drives it bears on.
    fn sizing(&self) -> impl Iterator<Item = usize> + '_ {
        self.measured.iter().filter(|m| !m.claim).flat_map(|m| m.solids())
            .chain(self.scenarios.iter().flat_map(|s| s.applied()).filter_map(|a| a.solid()))
    }

    /// The solids solid `i` is made of, in lists that say what each is to it: a body's stock and what
    /// is joined to it by each word, its own set's members apart (`SolidE::own`); any other's
    /// operands (`evaluation_operands`) and the bodies its terms read the faces of.  `None` where
    /// what ends a tool is not to be read.
    fn made_of(&self, i: usize) -> Option<Vec<Vec<usize>>> {
        let s = self.solids.get(i)?;
        let all = |of: &[u32]| of.iter().map(|&o| o as usize).collect::<Vec<_>>();
        Some(match &s.def {
            SolidDef::Body { stock, on, through, bound } => {
                let mut lists = vec![vec![*stock as usize]];
                for (set, own) in [on, through, bound].into_iter().zip(s.own) {
                    let (own, said) = set.split_at(own as usize);
                    lists.extend([all(own), all(said)]);
                }
                lists
            }
            _ => vec![all(&crate::solid::evaluation_operands(self, i).ok()?),
                      crate::solid::faces::bodies_read(self, i)],
        })
    }

    /// Where solid `i`'s instance stands, as a plane in the world: its frame's (the world's own
    /// axes for none), turned where it is a ring's copy.  `None` for a solid with no binding or a
    /// turn about something that is not there.
    pub fn binding_pose(&self, i: usize) -> Option<Basis> {
        let b = self.solids.get(i)?.binding.as_ref()?;
        let at = match b.frame {
            Some(f) if (f as usize) < self.frames.len() => self.basis(f as usize),
            Some(_) => return None,
            None => Basis::world(),
        };
        match b.turn {
            Some(turn) => self.turned(at, turn),
            None => Some(at),
        }
    }

    /// **The motion standing a given body where it is read** (#993 stage 5), millimetres: the
    /// world's axes, which the file's are, onto its frame's, then each ring's turn, outermost first
    /// (`Stand`).  `None` where its frame or a ring's centre is not there.
    pub fn stood(&self, at: &Stand) -> Option<crate::brep::geom::Rigid> {
        if at.world() {
            return Some(crate::brep::geom::Rigid::identity());
        }
        let m = Rigid::between(&Basis::world(), &self.stand_pose(at)?);
        let mm = self.units.mm_per();
        Some(crate::brep::geom::Rigid { r: m.r, t: m.t.map(|x| x * mm) })
    }

    /// Where `at` stands, as a plane in the world: what the file's axes are read as.
    pub fn stand_pose(&self, at: &Stand) -> Option<Basis> {
        let home = match at.frame {
            Some(f) if (f as usize) < self.frames.len() => self.basis(f as usize),
            Some(_) => return None,
            None => Basis::world(),
        };
        at.turns.iter().try_fold(home, |b, &turn| self.turned(b, turn))
    }

    /// Plane `at` turned as a ring's copy `(about, k, n)` is.
    fn turned(&self, at: Basis, (about, k, n): (EntRef, u32, u32)) -> Option<Basis> {
        // the copy's own turn (`Turn`): about a point, counter-clockwise in its view, which is
        // right-handed about the view's normal; about an axis, right-handed about it
        let (o, d) = match about.kind {
            EntKind::Point if about.i() < self.points.len() => {
                let normal = match self.plane_of(about.i()) {
                    Some(p) => self.basis(p).normal(),
                    None => Basis::page().normal(),
                };
                (self.world_point(about.i()), normal)
            }
            EntKind::Axis if about.i() < self.axes.len() => {
                let x = &self.axes[about.i()];
                (x.a.map(|p| self.params[p as usize].value), x.d.map(|p| self.params[p as usize].value))
            }
            _ => return None,
        };
        let d = crate::space::normalised(d)?;
        let m = crate::brep::geom::Rigid::turn(o, d, std::f64::consts::TAU * k as f64 / n as f64);
        Some(Basis { u: m.vector(at.u), v: m.vector(at.v), o: m.point(at.o) })
    }
}

// Object file schema.
crate::record!(Binding { key, part, at, frame, turn, mirror });
