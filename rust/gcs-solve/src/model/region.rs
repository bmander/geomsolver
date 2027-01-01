//! A region solid's terms (§6.21): what each bound on its probe measures (`RegionShape`),
//! a face or a set it measures from (`FaceRef`, `Target`), and its numbers (`TermNumber`).

use super::*;

/// What a region solid's term bounds (§6.21): the measure a bound on its probe reads, recognised
/// by the constraint's kind and never by the set it came from.
#[derive(Clone, Debug, PartialEq)]
pub enum RegionShape {
    /// A distance from a point: a ball about it.
    Ball { center: u32 },
    /// A distance from a line or an axis: a cylinder about it.
    Cylinder { about: EntRef },
    /// An angle from a line's direction, seen from its start: a cone, apex the line's `p1`.
    Cone { axis: u32 },
    /// An ordinate from a point along a plane's normal or a line's direction (`along`, a plane,
    /// a line or an axis: `RegionShape::normal`): a half-space.  `sign` is -1 where the probe is
    /// the ordinate's first operand, read back from it.
    Plane { along: EntRef, from: u32, sign: f64 },
    /// A sum of measurements of the probe, each times its number (§6.21, #183 F3): `distance(p,
    /// f1) + distance(p, f2) <= 10mm` is `[(f1, 1), (f2, 1)]` against 10.  Each is the distance
    /// from what it names (`Target`).
    Measured { of: Vec<(Target, f64)> },
    /// The signed distance from a face's surface (#183 F1), positive on the side away from the
    /// body's material: `p inside F` at most nothing, `p outside F` at least, `p distance(<= d,
    /// side: outside) F` at most `d`.
    FaceSide { face: FaceRef },
    /// The material's angle at the edge where faces `a` and `b` meet, at the point of it nearest
    /// the probe (#183 F9), in radians: under a half turn where the edge is convex.
    Angle { a: FaceRef, b: FaceRef },
    /// Where an edge ends (#183 F7): on the side the edge runs on of each face it ends on.  The
    /// edge is a set, the points on two faces (`Target::Set`), resolved when the solid is built.
    Ends { edge: Box<Target> },
    /// How far an edge's faces reach beside it (#1931): short of each convex edge at which one of the
    /// two, or a face going on from it tangent, ends with nothing beyond, across the edge's run — a
    /// bound on the points of a face's surface (`q in boundary(a.smooth); q in crease.reach`), which
    /// elsewhere runs on past every edge.  The edge is a set, as `Ends`'.
    Reach { edge: Box<Target> },
    /// **A developable panel's band** (#645): the signed distance along the panel's normal from a
    /// foot on it, `side` the way it is read (1 its outside, −1 its inside) — `p distance(<= d,
    /// side: outside) panel` the band from the panel to `d` out, square at its edges, for there is
    /// no foot past them.  The panel is the one a plane touches along each ruling between `rails`
    /// (`developable`), recognised by what its set says.
    Sheet { rails: Box<[super::Rail; 2]>, side: f64 },
    /// **The inside of a closed shell** (#953): the points a shell of panels and drawn faces
    /// encloses — `p in shell.side`, `shell := { q | q in bottom or q in port or … }` — each
    /// member a panel by its rails or a face of the drawing, named by the set it is.  Built by
    /// sewing them into the solid they bound (`solid::enclosed`), never read point by point.
    Enclosed { members: Vec<Member> },
    /// **A drawn face read as a set** (#737 P1): the signed distance in the face's plane from its
    /// boundary, at the probe's foot on that plane — negative within its loops, positive outside
    /// them and inside a hole.  `p inside sec` is at most nothing: in the face's plane, the
    /// region; off it, the points whose foot is in the region (the prism over it, unbounded
    /// along its normal, which two ordinates bound).
    Section { face: u32 },
    /// **A face's patch swept by a motion over an interval of its roll** (#737 P2, P4): the
    /// points the face's region occupies at some roll in `roll` (radians, the roll's own) —
    /// `p coincident(under: m, t in (a, b)) sec`, the existential over the roll.  Held when its
    /// point is in it, a bound at nothing on its signed distance.
    Swept { motion: u32, roll: [f64; 2], face: u32 },
    /// **Outside a set** (#737 P3): where the set's conditions do not all hold — `p outside S` of
    /// a set whose body is several statements, an interval or several numbers, the set's point
    /// its own (`Target::Set`).  The complement of a conjunction is the union of its terms'
    /// complements, so `{ p | p outside { q | q outside a; q outside b } }` is `a` and `b`
    /// together: a union is the outside of what is outside both.  Held at nothing.
    Outside { set: Box<Target> },
    /// **The join of sets** ([0.212]): the points on a segment from some point of one operand to
    /// some point of the other — `{ p | some q in A, r in B: p in Segment(q, r) }`, recognised by
    /// what the body says at its points, each operand a point of the drawing (`Target::Ent`) or a
    /// set a `some` binds a point of (`Target::Set`).  Of convex operands the hull of both; read
    /// where each is the hull of finitely many points, the hull of them all (`solid::joined`),
    /// its value the most any of the hull's planes stands below the point.  Held at nothing.
    Join { of: Vec<Target> },
}

/// **One member of a closed shell** (#953): a panel between its two rails, or a face of the
/// drawing — each named by the set the shell says it is in, the name its faces take.
#[derive(Clone, Debug, PartialEq)]
pub enum Member {
    Sheet { rails: Box<[super::Rail; 2]>, name: String },
    Face { face: u32, name: String },
}

impl Member {
    /// The name its faces take.
    pub fn name(&self) -> &str {
        match self {
            Member::Sheet { name, .. } | Member::Face { name, .. } => name,
        }
    }
}

impl RegionShape {
    /// A half-space's unit normal as the drawing stands: its plane's `n`, its line's or its
    /// axis's direction — `None` for another shape, or a line of no length.
    pub fn normal(&self, sk: &Sketch) -> Option<[f64; 3]> {
        let RegionShape::Plane { along, .. } = *self else { return None };
        match along.kind {
            EntKind::Frame => Some(sk.basis(along.i()).normal()),
            EntKind::Line => {
                let l = sk.lines.get(along.i())?;
                let (a, b) = (sk.world_point(l.p1 as usize), sk.world_point(l.p2 as usize));
                crate::space::normalised(crate::space::sub(b, a))
            }
            EntKind::Axis => {
                let d = sk.axes.get(along.i())?.d.map(|q| sk.params[q as usize].value);
                crate::space::normalised(d)
            }
            _ => None,
        }
    }

    /// The entities its measure reads.
    pub fn entities(&self) -> Vec<EntRef> {
        match *self {
            RegionShape::Ball { center } => vec![EntRef::point(center as usize)],
            RegionShape::Cylinder { about } => vec![about],
            RegionShape::Cone { axis } => vec![EntRef::line(axis as usize)],
            RegionShape::Plane { along, from, .. } => vec![along, EntRef::point(from as usize)],
            RegionShape::Measured { ref of } => of.iter().flat_map(|(t, _)| t.entities()).collect(),
            RegionShape::FaceSide { ref face } => vec![EntRef::solid(face.solid as usize)],
            RegionShape::Angle { ref a, ref b } => {
                vec![EntRef::solid(a.solid as usize), EntRef::solid(b.solid as usize)]
            }
            RegionShape::Ends { ref edge } | RegionShape::Reach { ref edge } => edge.entities(),
            RegionShape::Sheet { ref rails, .. } => {
                rails.iter().flat_map(|r| r.links.iter().copied()).collect()
            }
            RegionShape::Enclosed { ref members } => members.iter().flat_map(|m| match m {
                Member::Sheet { rails, .. } => {
                    rails.iter().flat_map(|r| r.links.iter().copied()).collect::<Vec<_>>()
                }
                Member::Face { face, .. } => vec![EntRef::face(*face as usize)],
            }).collect(),
            RegionShape::Section { face } => vec![EntRef::face(face as usize)],
            RegionShape::Swept { face, .. } => vec![EntRef::face(face as usize)],
            RegionShape::Outside { ref set } => set.entities(),
            RegionShape::Join { ref of } => of.iter().flat_map(Target::entities).collect(),
        }
    }

    /// The faces of bodies its measure reads, a set's among them: which of a body's they are,
    /// where `entities` says only the body.
    pub fn faces(&self) -> Vec<&FaceRef> {
        match self {
            RegionShape::FaceSide { face } => vec![face],
            RegionShape::Angle { a, b } => vec![a, b],
            RegionShape::Measured { of } => of.iter().flat_map(|(t, _)| t.faces()).collect(),
            RegionShape::Ends { edge: set } | RegionShape::Reach { edge: set } | RegionShape::Outside { set } => set.faces(),
            RegionShape::Join { of } => of.iter().flat_map(Target::faces).collect(),
            RegionShape::Ball { .. } | RegionShape::Cylinder { .. } | RegionShape::Cone { .. }
            | RegionShape::Plane { .. } | RegionShape::Sheet { .. } | RegionShape::Enclosed { .. }
            | RegionShape::Section { .. } | RegionShape::Swept { .. } => Vec::new(),
        }
    }

    /// The same measure over the entities `map` renumbers them to, or `None` where one went.
    pub fn remapped(&self, map: &Remap) -> Option<RegionShape> {
        let i = |kind: EntKind, at: u32| renumbered(map, kind, at);
        Some(match *self {
            RegionShape::Ball { center } => {
                RegionShape::Ball { center: i(EntKind::Point, center)? }
            }
            RegionShape::Cylinder { about } => RegionShape::Cylinder { about: map(about)? },
            RegionShape::Cone { axis } => RegionShape::Cone { axis: i(EntKind::Line, axis)? },
            RegionShape::Plane { along, from, sign } => RegionShape::Plane {
                along: map(along)?,
                from: i(EntKind::Point, from)?,
                sign,
            },
            RegionShape::Measured { ref of } => RegionShape::Measured {
                of: of.iter().map(|(t, c)| t.remapped(map).map(|t| (t, *c))).collect::<Option<_>>()?,
            },
            RegionShape::FaceSide { ref face } => RegionShape::FaceSide { face: face.remapped(map)? },
            RegionShape::Angle { ref a, ref b } => {
                RegionShape::Angle { a: a.remapped(map)?, b: b.remapped(map)? }
            }
            RegionShape::Ends { ref edge } => {
                RegionShape::Ends { edge: Box::new(edge.remapped(map)?) }
            }
            RegionShape::Reach { ref edge } => {
                RegionShape::Reach { edge: Box::new(edge.remapped(map)?) }
            }
            RegionShape::Sheet { ref rails, side } => RegionShape::Sheet {
                rails: Box::new([rails[0].remapped(map)?, rails[1].remapped(map)?]),
                side,
            },
            RegionShape::Section { face } => {
                RegionShape::Section { face: i(EntKind::Face, face)? }
            }
            RegionShape::Enclosed { ref members } => RegionShape::Enclosed {
                members: members.iter().map(|m| Some(match m {
                    Member::Sheet { rails, name } => Member::Sheet {
                        rails: Box::new([rails[0].remapped(map)?, rails[1].remapped(map)?]),
                        name: name.clone(),
                    },
                    Member::Face { face, name } => {
                        Member::Face { face: i(EntKind::Face, *face)?, name: name.clone() }
                    }
                })).collect::<Option<_>>()?,
            },
            RegionShape::Swept { motion, roll, face } => {
                RegionShape::Swept { motion, roll, face: i(EntKind::Face, face)? }
            }
            RegionShape::Outside { ref set } => {
                RegionShape::Outside { set: Box::new(set.remapped(map)?) }
            }
            RegionShape::Join { ref of } => RegionShape::Join {
                of: of.iter().map(|t| t.remapped(map)).collect::<Option<_>>()?,
            },
        })
    }
}

/// **Which faces of a solid a reference names**: those a path written past it does, or the
/// members of a set of faces (#993), each a path of its own — read as the one path is, its faces
/// theirs together.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Named {
    /// The segments written past the solid: none for the solid's every face.
    Path(Vec<String>),
    /// `{ a | a in part.faces; … }`: the set's name, and the path of each face in it.
    Set { name: String, faces: Vec<Vec<String>> },
}

impl Named {
    /// Whether it is the solid itself, no path written past it.
    pub fn is_whole(&self) -> bool { matches!(self, Named::Path(p) if p.is_empty()) }

    /// Each path it names faces by.
    pub fn paths(&self) -> &[Vec<String>] {
        match self {
            Named::Path(p) => std::slice::from_ref(p),
            Named::Set { faces, .. } => faces,
        }
    }

    /// What it is called, the solid it is of called `solid`: the path from it, or the set's name.
    pub fn said(&self, solid: &str) -> String {
        match self {
            Named::Path(p) => std::iter::once(solid).chain(p.iter().map(String::as_str))
                .collect::<Vec<_>>().join("."),
            Named::Set { name, .. } => name.clone(),
        }
    }
}

/// A face of a solid, or the faces, as a set's body names it (#183 F1): `pad.plate.near` is
/// solid `pad`'s faces that its operand `plate` gave it as its near cap; `pad.boss` every face
/// `boss` gave it; `block` every face of `block`.  Read off the solid's exact boundary, as the
/// faces stand in it (a boolean never renames).  `surface` reads the face's whole surface
/// (`F.surface`), not its patch; `smooth` that surface carried on across its tangent seams
/// (`F.smooth`).  `path` is which of the solid's faces it names (`Named`), matched
/// against each face's `solid::faces::FacePath` (#188).
#[derive(Clone, Debug, PartialEq)]
pub struct FaceRef {
    pub solid: u32,
    pub path: Named,
    pub surface: bool,
    /// `F.smooth` ([0.149]): the faces named and every face of the body going on from them
    /// tangent across a seam, read as one smooth surface — a distance from it, or a side of it,
    /// the one of the piece whose patch is nearest (`solid::faces::Reading`).  Read with
    /// `surface`, the pieces' surfaces.
    pub smooth: bool,
}

/// What a measurement of a region's probe measures the distance from (#183 F1–F3).
#[derive(Clone, Debug)]
pub enum Target {
    /// A point, a line produced, an axis or a plane.
    Ent(EntRef),
    /// A face's patch, or its surface.
    Face(FaceRef),
    /// A set (#183 F2): the points its body holds, applied to a hidden point of its own whose
    /// bounds are `terms` (filled when the solid is built).
    Set { probe: u32, terms: Vec<RegionTerm> },
}

/// Two sets of the same bounds are one, whichever hidden points they were applied to: a set a body
/// states measures from twice (`std.rounds`' `centres`, the bounds of its `rolled` too) is read once, and
/// known for the other's own (`region::general`).  Before they are filled, the points alone say which.
impl PartialEq for Target {
    fn eq(&self, other: &Target) -> bool {
        match (self, other) {
            (Target::Ent(a), Target::Ent(b)) => a == b,
            (Target::Face(a), Target::Face(b)) => a == b,
            (Target::Set { probe: p, terms: a }, Target::Set { probe: q, terms: b }) => {
                a == b && (p == q || !a.is_empty())
            }
            _ => false,
        }
    }
}

impl Target {
    pub fn entities(&self) -> Vec<EntRef> {
        match self {
            Target::Ent(e) => vec![*e],
            Target::Face(f) => vec![EntRef::solid(f.solid as usize)],
            Target::Set { terms, .. } => terms.iter().flat_map(|t| t.shape.entities()).collect(),
        }
    }

    /// The faces of bodies it is or its set reads (`RegionShape::faces`).
    fn faces(&self) -> Vec<&FaceRef> {
        match self {
            Target::Ent(_) => Vec::new(),
            Target::Face(f) => vec![f],
            Target::Set { terms, .. } => terms.iter().flat_map(|t| t.shape.faces()).collect(),
        }
    }

    pub fn remapped(&self, map: &Remap) -> Option<Target> {
        Some(match self {
            Target::Ent(e) => Target::Ent(map(*e)?),
            Target::Face(f) => Target::Face(f.remapped(map)?),
            Target::Set { probe, terms } => Target::Set {
                probe: renumbered(map, EntKind::Point, *probe)?,
                terms: terms.iter().map(|t| t.remapped(map)).collect::<Option<_>>()?,
            },
        })
    }
}

impl FaceRef {
    pub fn remapped(&self, map: &Remap) -> Option<FaceRef> {
        let solid = renumbered(map, EntKind::Solid, self.solid)?;
        Some(FaceRef { solid, ..self.clone() })
    }
}

impl RegionTerm {
    /// **Its complement**, as terms taken together: its bound turned round — or, outside a set at
    /// nothing (one of several statements, as a join's set is), that set's own terms ([0.212]).
    /// `None` where it turns round to no bound.
    pub fn turned(&self) -> Option<std::borrow::Cow<'_, [RegionTerm]>> {
        if let (RegionShape::Outside { set }, crate::vocab::Cmp::Le) = (&self.shape, self.cmp) {
            let Target::Set { terms, .. } = set.as_ref() else { return None };
            return Some(std::borrow::Cow::Borrowed(terms));
        }
        let cmp = self.cmp.turned()?;
        Some(std::borrow::Cow::Owned(vec![RegionTerm { cmp, ..self.clone() }]))
    }

    /// The one-sided bound `cmp` on `shape` at `lo`, of no set and no offset.
    pub fn new(shape: RegionShape, cmp: crate::vocab::Cmp, lo: TermNumber) -> RegionTerm {
        RegionTerm { shape, cmp, lo, hi: None, grow: None, through: Vec::new(), name: String::new() }
    }

    /// The same term over the entities `map` renumbers them to, or `None` where one went.
    pub fn remapped(&self, map: &Remap) -> Option<RegionTerm> {
        Some(RegionTerm { shape: self.shape.remapped(map)?, ..self.clone() })
    }

    /// Its low end and its offset (nothing where it has none) as the drawing stands
    /// (`stood`): refused where either reads an unknown nothing determines, and where the offsets it
    /// was taken through are not one.
    pub fn value(&self, sk: &Sketch) -> Result<(f64, f64), String> {
        let s = self.stood(sk)?;
        if s.first != 0.0 {
            return Err(self.not_one());
        }
        Ok((s.lo, s.grow))
    }

    /// `value`, `None` where nothing determines either.
    pub fn read(&self, sk: &Sketch) -> Option<(f64, f64)> {
        self.value(sk).ok()
    }

    /// Whether it is its set's own bound, no offset of any kind taken of it.
    pub fn unmoved(&self) -> bool {
        self.grow.is_none() && self.through.is_empty()
    }

    /// Its numbers as the drawing stands, the offsets it was taken through read in the order they
    /// were taken (`solid::region::offsets`): the one place they are.
    pub fn stood(&self, sk: &Sketch) -> Result<OffsetBy, String> {
        let (lo, grow) = (self.lo.value(sk)?, self.grow_value(sk)?);
        if self.through.is_empty() {
            return Ok(OffsetBy { lo, first: 0.0, grow });
        }
        crate::solid::region::offsets::stood(sk, self, lo, grow)
    }

    /// Why offsets of it are not one, by the set's name.
    pub fn not_one(&self) -> String {
        crate::solid::region::offsets::not_one(&self.name)
    }

    /// Its offset as the drawing stands, nothing where it has none (`TermNumber::value`).
    pub fn grow_value(&self, sk: &Sketch) -> Result<f64, String> {
        self.grow.as_ref().map_or(Ok(0.0), |g| g.value(sk))
    }

    /// `grow_value`, `None` where nothing determines it.
    pub fn grow_read(&self, sk: &Sketch) -> Option<f64> {
        self.grow.as_ref().map_or(Some(0.0), |g| g.read(sk))
    }
}

/// One bound of a region solid: its measure, which way, and its numbers (a length or an angle in
/// radians) — the low end and an interval's high.  `name` is the set the bound came from, where
/// it came from one: what the faces it makes are called.  `grow` is an offset (§6.21, F4): the
/// bound is on the signed distance from the surface the measure's number makes, positive where
/// the measure exceeds it, compared with `grow` — the set grown by it, or shrunk where it is
/// negative.  Only a cone's is kept as one; a distance's is its number moved by it.
///
/// `through` is what that number came to after each offset but the last (#1920), a cone's `grow` and
/// any other's `lo` (a distance's own number the first offset, of what it is measured from): a set
/// shrunk and then grown is no set grown by the difference, so the sum alone does not say which set
/// it is (`stood`).  Empty for one offset or none, and where the sum is known
/// to be the same set.
#[derive(Clone, Debug, PartialEq)]
pub struct RegionTerm {
    pub shape: RegionShape,
    pub cmp: crate::vocab::Cmp,
    pub lo: TermNumber,
    pub hi: Option<f64>,
    pub grow: Option<TermNumber>,
    pub through: Vec<TermNumber>,
    pub name: String,
}

/// A term's numbers as the drawing stands (`RegionTerm::stood`): its low end, and the set at it
/// offset by `first` and then by `grow`, each positive toward where the measure exceeds the number.
/// `first` is nothing but where the two are not one offset, which only a cone's are kept as.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OffsetBy {
    pub lo: f64,
    pub first: f64,
    pub grow: f64,
}

/// A region term's number (§6.21): stated, or affine in one of the drawing's unknowns — `c + m ·
/// x` in the kernels' units, `x` the unknown by its name — read once the drawing is solved, as a
/// sphere's radius is where a point stated on it sets it.
#[derive(Clone, Debug, PartialEq)]
pub struct TermNumber {
    pub c: f64,
    pub free: Option<(String, f64)>,
}

impl TermNumber {
    /// A stated number.
    pub fn stated(c: f64) -> TermNumber {
        TermNumber { c, free: None }
    }

    /// What it reads as the drawing stands: refused where it reads an unknown no row of the
    /// drawing holds, which nothing then determines.
    pub fn value(&self, sk: &Sketch) -> Result<f64, String> {
        self.read(sk).ok_or_else(|| {
            let name = self.free.as_ref().map_or("", |(n, _)| n.as_str());
            format!("`{name}` is an unknown nothing determines: state a point on the set it sizes")
        })
    }

    /// `value`, `None` where nothing determines it.
    pub fn read(&self, sk: &Sketch) -> Option<f64> {
        let Some((name, m)) = &self.free else { return Some(self.c) };
        let x = sk.free_vars.get(name).map(|&p| &sk.params[p as usize]).filter(|p| !p.fixed)?;
        Some(self.c + m * x.value)
    }
}

// Object file schema.
crate::choice!(Named { Path(a0), Set { name, faces } });
crate::record!(FaceRef { solid, path, surface, smooth });
crate::choice!(Member { Sheet { rails, name }, Face { face, name } });
crate::choice!(RegionShape { Ball { center }, Cylinder { about }, Cone { axis }, Plane { along, from, sign },
    Measured { of }, FaceSide { face }, Angle { a, b }, Ends { edge }, Sheet { rails, side }, Enclosed {
    members }, Section { face }, Swept { motion, roll, face }, Outside { set }, Join { of }, Reach { edge } });
crate::record!(RegionTerm { shape, cmp, lo, hi, grow, through, name });
crate::choice!(Target { Ent(a0), Face(a0), Set { probe, terms } });
crate::record!(TermNumber { c, free });
