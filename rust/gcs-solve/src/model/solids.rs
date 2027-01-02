//! The spatial entities a drawing names: faces and their loops, solids and what they are
//! swept or made of, claims and bearings about them, the pictures asked of them, and the
//! analytic surfaces, envelopes and motions over them.

use super::*;

/// An inner boundary and the source names of its swept sides.
#[derive(Clone, Debug)]
pub struct FaceLoop {
    pub edges: Vec<EntRef>,
    pub edge_names: Vec<String>,
}

/// A region bounded by existing edges, on the plane it inherits from its points' membership.
#[derive(Clone, Debug)]
pub struct FaceE {
    /// The loop, in traversal order: lines, arcs and circles.
    pub edges: Vec<EntRef>,
    /// What the document calls each edge, in the same order — the name the face swept from it
    /// is reached by (`block.side_l`).  Kept beside the references because a solid's face path
    /// is spelled out of the *source's* words, and an anonymous edge has none to spell.
    pub edge_names: Vec<String>,
    /// Strictly contained, disjoint inner boundaries.
    pub holes: Vec<FaceLoop>,
    /// The inherited profile plane: `None` is the page.
    pub plane: Option<u32>,
    /// What the document calls it.  A solid's faces are reached by *path* — `body.bore.wall` —
    /// so unlike every other kind a face and a solid carry their own name: the path is the
    /// naming mechanism, and a report that could not spell one would have nothing to say.
    pub name: String,
    pub class: Classes,
}

impl FaceE {
    pub fn boundaries(&self) -> impl Iterator<Item = (&[EntRef], &[String])> {
        std::iter::once((self.edges.as_slice(), self.edge_names.as_slice()))
            .chain(self.holes.iter().map(|h| (h.edges.as_slice(), h.edge_names.as_slice())))
    }
}

/// A finite length in the drawing's user units.
#[derive(Clone, Debug)]
pub struct Length {
    value: f64,
    text: String,
}
impl Length {
    pub fn new(value: f64) -> Result<Self, String> {
        if !value.is_finite() {
            return Err("claim gap must be a finite length".into());
        }
        Ok(Self {
            value,
            text: String::new(),
        })
    }
    pub fn written(value: f64, text: String) -> Result<Self, String> {
        Ok(Self {
            text,
            ..Self::new(value)?
        })
    }
    pub fn value(&self) -> f64 {
        self.value
    }
    pub fn text(&self) -> &str {
        &self.text
    }
}

/// Complete argument forms. An inside claim cannot carry a gap.
#[derive(Clone, Debug)]
pub enum SolidRequirement {
    Inside,
    Fits { gap: Length },
    Clear { gap: Length },
}
impl SolidRequirement {
    pub fn word(&self) -> crate::constraints::SolidWord {
        use crate::constraints::SolidWord as W;
        match self {
            Self::Inside => W::Inside,
            Self::Fits { .. } => W::Fits,
            Self::Clear { .. } => W::Clear,
        }
    }
    pub fn gap(&self) -> Option<&Length> {
        match self {
            Self::Inside => None,
            Self::Fits { gap } | Self::Clear { gap } => Some(gap),
        }
    }
    /// The gap of a clearance below none (`clear(-0.03mm)`, #539): how near the first solid may
    /// stand to the second, its distance negative inside it.
    pub fn pressed(&self) -> Option<f64> {
        match self {
            Self::Clear { gap } if gap.value() < 0.0 => Some(gap.value()),
            _ => None,
        }
    }
    /// Checked adapter for callers of the former word/gap API.
    pub(crate) fn from_word(word: crate::constraints::SolidWord, gap: f64) -> Result<Self, String> {
        use crate::constraints::SolidWord as W;
        match word {
            W::Inside if gap == 0.0 => Ok(Self::Inside),
            W::Inside => Err("inside takes no gap".into()),
            W::Fits => Ok(Self::Fits {
                gap: Length::new(gap)?,
            }),
            W::Clear => Ok(Self::Clear {
                gap: Length::new(gap)?,
            }),
        }
    }
}

/// A parsed, validated claim. Solid references and sweep dimensions are checked before creation.
///
/// ```compile_fail
/// fn change_sweep(sw: &mut gcs_solve::model::Sweep) {
///     sw.motion = None;
/// }
/// ```
#[derive(Clone, Debug)]
pub struct SolidClaim {
    pub(crate) requirement: SolidRequirement,
    pub(crate) a: u32,
    pub(crate) b: u32,
    pub(crate) over: Option<Sweep>,
    pub(crate) stmt: u32,
}
impl SolidClaim {
    /// A claim from parts the caller has checked: elaboration, which reads the solids and the
    /// sweep from the document and refuses what does not stand.  Read-only once made.
    pub fn new(requirement: SolidRequirement, a: u32, b: u32, over: Option<Sweep>, stmt: u32)
        -> Self {
        Self { requirement, a, b, over, stmt }
    }
    pub fn requirement(&self) -> &SolidRequirement {
        &self.requirement
    }
    pub fn solids(&self) -> (u32, u32) {
        (self.a, self.b)
    }
    pub fn over(&self) -> Option<&Sweep> {
        self.over.as_ref()
    }
    pub fn stmt(&self) -> u32 {
        self.stmt
    }
}

/// A cap used for placement, checked for surviving material after the drawing solves.
#[derive(Clone, Debug)]
pub struct SolidBearing {
    pub solid: u32,
    pub path: String,
    pub stmt: u32,
    pub span: crate::vocab::Span,
}

/// The interval a claim is swept over: a free variable of the drawing, or a named motion's roll
/// (in degrees), and where it runs — one parameter axis (`Running`, #391 S1).
#[derive(Clone, Debug)]
pub struct Sweep {
    pub(crate) over: super::Running,
    /// The motion whose roll is swept, where it is one: every solid placed under it is read at
    /// its `at:` advanced by the roll, and nothing is solved again.
    pub(crate) motion: Option<u32>,
    /// Whether what runs is a declared parameter (#633): the drawing followed along it.
    pub(crate) declared: bool,
}
impl Sweep {
    /// What runs, and the motion whose roll it is, if it is one; checked by the caller, read-only
    /// once made.
    pub fn new(over: super::Running, motion: Option<u32>) -> Self {
        Self { over, motion, declared: false }
    }
    /// Along a declared parameter of the drawing (`Sketch::parameters`), checked by the caller.
    pub fn declared(over: super::Running) -> Self {
        Self { over, motion: None, declared: true }
    }
    /// The motion whose roll the claim runs along, if it runs along one.
    pub fn motion(&self) -> Option<u32> {
        self.motion
    }
    /// Whether the claim runs along a declared parameter.
    pub fn is_declared(&self) -> bool {
        self.declared
    }
    /// What runs, and over what.
    pub fn over(&self) -> &super::Running {
        &self.over
    }
    pub fn name(&self) -> &str {
        &self.over.name
    }
    pub fn from(&self) -> f64 {
        self.over.from
    }
    pub fn to(&self) -> f64 {
        self.over.to
    }
    pub fn dimension(&self) -> crate::units::Dim {
        self.over.dim
    }
    /// Convex interpolation avoids overflowing the difference of opposite extreme endpoints.
    pub fn sample(&self, index: usize, intervals: usize) -> Option<f64> {
        if intervals == 0 || index > intervals {
            return None;
        }
        if index == 0 {
            return Some(self.from());
        }
        if index == intervals {
            return Some(self.to());
        }
        let t = index as f64 / intervals as f64;
        let (from, to) = self.over.pair();
        let value = if from.signum() == to.signum() {
            from + (to - from) * t
        } else {
            from * (1.0 - t) + to * t
        };
        Some(value)
    }
}

/// A picture asked of a solid (§6.11): what of, cut where, drawn in which view.
#[derive(Clone, Debug)]
pub struct DerivedE {
    pub solid: u32,
    /// The plane it is drawn in; `None` is the page.
    pub plane: Option<u32>,
    /// A section's cutting plane.  `None` is a plain view.
    pub at: Option<u32>,
    /// A picture that is only its **dimensions** (§6.12): the sheet as a report.
    pub dims: bool,
    pub name: String,
    pub class: Classes,
}

/// A number a solid is swept or stood off by: the text a person wrote and what it came to.
///
/// It is settled by the flattener over the parameters in scope and is **never an unknown**, so
/// a solve moves it no more than it moves a spline's knots.  The text is kept because a drawing
/// reads better for saying `fw + D / 2` than `18`, which is the same reason a dimension carries
/// its expression.
#[derive(Clone, Debug, PartialEq)]
pub struct Extent {
    pub text: String,
    pub value: f64,
}

impl Extent {
    /// An extent nobody wrote: a caller building a solid in Rust, and what a gesture would
    /// splice.  The text is the number, printed as the source printer prints one.
    pub fn at(value: f64) -> Extent {
        Extent { text: crate::vocab::num(value), value }
    }

    /// A revolution's whole turn, `TAU`: written as no end at all, so its text is none.
    pub fn whole() -> Extent {
        Extent { text: String::new(), value: std::f64::consts::TAU }
    }
}

/// **How far a sweep rolls** (§6.9, #271): an interval of the shared roll stated (`over t in (a,
/// b)`, a `Running`, #391 S1, named as written, S2: degrees as written, `radians` what is read),
/// or the whole roll (#737, `solid({ p | p inside(under: m) tool })`) — which names no body: the
/// roll about 0 during which the tool meets the material of every body it, or a copy of it, is
/// cut from or kept in common with (`solid::uses`), their stock and additions (never their cuts,
/// so a sweep cutting the body it rolls through is no cycle), found after the solve
/// (`solid::roll`).  Every reader asks `solid::roll::interval`, never the extents, so the exact
/// construction, admission and the field read one interval.
#[derive(Clone, Debug)]
pub enum Roll {
    Stated(super::Running),
    Through,
}

/// Which way a partial revolution turns — a word, never a sign (§9.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sense {
    Ccw,
    Cw,
}

/// The scope a face family's station is drawn under — `#f12.` for the running number `#f12.s`
/// (#243 L1): every name of the station's instance starts with it.
pub fn station_prefix(held: &str) -> String {
    format!("{}.", held.rsplit_once('.').map_or("", |(p, _)| p))
}

/// **What a solid is** (Solvent §6.9).  Three forms and no fourth: a face swept two ways, and a
/// body over other solids.
#[derive(Clone, Debug)]
pub enum SolidDef {
    /// A rigid instance of another solid at one angle of a named motion family.
    Placed { source: u32, motion: u32, at: Extent },
    /// **The mirror image of another solid** (#1056, [0.310]), `b := a mirrored(side)`: the set `a`
    /// is, reflected in the world's plane through its origin square to its axis `axis` (0 `x`, 1
    /// `y`, 2 `z`).  A solid beside its source, as a placed copy is, and a shape of its own hand:
    /// no motion carries one to the other, so nothing reads the two as one part.
    Mirrored { source: u32, axis: u8 },
    /// Continuous material swept under a named motion over its roll (`Roll`): an interval
    /// stated, or the one its tool takes through a body.
    Swept { source: u32, motion: u32, roll: Roll },
    /// A face swept along its plane's normal, between two signed coordinates along it.  `from`
    /// and `to` are ordinates and their signs are arithmetic; `depth: d` is the draughtsman's
    /// spelling of `from: -d, to: 0`, the material behind the face the view shows.
    ///
    /// `draft` (#245, radians) tapers its sides from the face's own plane, the parting plane: the
    /// section at ordinate `h` is the face's offset `|h| tan draft` into its material (an outer
    /// loop shrinks, a hole grows), so the sides lean away from the plane either side of it, as a
    /// forging's come out of its die; a negative draft leans them the other way.  A straight side
    /// stays a plane and a circle's a cone; the faces keep the prism's names, a side crossing the
    /// plane in two pieces of one name.
    Prism { face: u32, from: Extent, to: Extent, draft: Option<Extent> },
    /// A face's prism through everything (#737, `std.solids.Through`), unbounded along its normal
    /// and so naming no body: evaluated after solving as the prism spanning the additive material
    /// of every body it, or a copy of it, is cut from or kept in common with (`solid::uses`),
    /// each where the copy's placement puts the face — exact against each of them.
    Through { face: u32 },
    /// A face swept about a line or an axis **in its own plane**, through `sweep` (a full turn
    /// where the document writes none), right-handed about the line's own `p1 → p2` (an axis's
    /// own direction) unless `sense: cw`.  Read through `Sketch::revolve_axis`.
    Revolve { face: u32, axis: EntRef, sweep: Extent, sense: Sense },
    /// **The body rule, and the whole of it**: its stock, plus everything in `union` with it,
    /// minus everything that `cut`s it, within everything it is in `common` with.  All three are
    /// sets, so the statements that fill them may be written anywhere in any order (P2) — which is
    /// what a feature tree, folding a *sequence*, is not.  Difference and intersection commute, so
    /// the last two need no order between them; union comes first.  A design needing the
    /// other order names the intermediate, and then there are two solids because there are
    /// two things.
    Body { stock: u32, on: Vec<u32>, through: Vec<u32>, bound: Vec<u32> },
    /// **A region as a solid** (§6.9, §6.21): `solid(R)`, the points `inside` the set `R` — its
    /// body applied to a hidden `probe` point, each bound it put there one of `terms`.  Its terms
    /// share one axis, so it is a revolution of one meridian region (`solid::region`).
    Region { probe: u32, terms: Vec<RegionTerm> },
    /// **A face family** (#243 L1, `sweep(I(…).f over s)`, #398 B): the solid the face `face` of
    /// a station sweeps as its running number runs over `over` (#391 S1: its name the key in
    /// `Sketch::held`, its dimension the formal's, its ends a declared parameter's).  The station
    /// is drawn once, hidden — `station`, every entity its instance made — at the middle of the
    /// interval, and `solid::family` solves it again at every other.  A face of the drawing itself
    /// swept over a declared parameter (`sweep(sec over s)`) is one too: its station the drawing,
    /// drawn where the parameter stands, its running number the parameter.  Its caps are `start`
    /// and `end`, its walls the section's edges by their paths in the instance.
    ///
    /// Over a chain (#243 L4) the station is drawn once per link the interval reaches, each a
    /// leg (`legs`, in order; `face` and `over.name` the first's, `station` every leg's
    /// entities):
    /// link `k`'s while the running number is in `(k, k + 1)`, its own running number the place
    /// on that link's run.  Empty for a family over one path.
    ///
    /// `under` a motion, a face of the drawing carried by it from where it is drawn, the running
    /// number the motion's own (`p in F at(under: m) s`, #243): a frame along a path's.
    ///
    /// `own`, what of the station is made for it alone — an instance written in place, never drawn
    /// (`Sketch::stations`) — and not what it reads of the drawing: empty where the station is the
    /// drawing itself.
    Family { face: u32, station: Vec<EntRef>, own: Vec<EntRef>, over: super::Running,
             legs: Vec<FamilyLeg>, under: Option<u32> },
    /// **A body a file gives** (#993 stage 2): a B-rep the kernel read (`brep::step_read`),
    /// exact and untouched, its faces in the file's order.  It is made of nothing in the drawing,
    /// and stands where it is read (`Stand`): the file's axes the world's, or a frame's.
    Given(std::sync::Arc<Given>, Stand),
    /// **Nothing**: `solid()` until a body joins it, and a solid the elaborator refused where it is
    /// declared, whose name still stands for it (#1911).  It names no solid, itself least of all,
    /// so what reads it comes to an end there, and is refused by its name (`EMPTY`).
    Empty,
}

/// What a reader says of a solid that is nothing (`SolidDef::Empty`), after its name: why was said
/// where the solid is declared.
pub const EMPTY: &str = "it is refused where it is declared, and there is nothing of it to build";

/// **Where a given body stands** (#993 stage 5): the frame whose origin and axes the file's are
/// (`None` for the world's), then, where it is read in a `ring`'s copies past the first, each
/// turn of one, outermost first — `k` steps of `τ/n` about the ring's centre, as a copy's entities
/// are turned (`Turn`).  Read of the drawing as it stands (`Sketch::stood`), so a frame the solve
/// moves moves it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stand {
    pub frame: Option<u32>,
    pub turns: Vec<(EntRef, u32, u32)>,
}

impl Stand {
    /// Whether it stands as the file has it, its axes the world's.
    pub fn world(&self) -> bool {
        self.frame.is_none() && self.turns.is_empty()
    }
}

/// **A body a file gives** (#993 stage 2): the B-rep `brep::step_read` read, in millimetres and
/// radians about the world origin, and a digest of the file's text — the same on every target,
/// so a memo keys on it rather than on the B-rep.  Its faces' names are its own: face `k` is
/// named `GIVEN_FACE` and `k` (`Given::face_name`), a name no written path can reach, and the
/// file's (`ADVANCED_FACE`'s, the file's vocabulary, usually empty or shared) are dropped —
/// equal names would merge faces in a mesh and drop the edges between them.  Face `k` of the
/// solid is face `k` of the read B-rep.  It holds the recipe's node as the file gives it,
/// unmoved (`brep::recipe::Given`), so a recipe shares its B-rep, and the box about it a scale is
/// picked by, read once (`extent`).
pub struct Given {
    read: crate::brep::recipe::Given,
    extent: crate::brep::geom::Box3,
}

/// What a given body's face names start with, the face's index following: `#` opens no name a
/// document can write, and the name is one segment of a path (no `.`), whose `#` and letters are
/// no statement's use (`#17`, `rim#17`) a route reads.
pub const GIVEN_FACE: &str = "#given";

impl Given {
    /// `brep` as `brep::step_read` gives it: millimetres and radians, about the world origin.
    /// `digest` is a digest of the file's text, the same on every target.
    pub fn new(mut brep: crate::brep::topo::Brep, digest: u64) -> Given {
        brep.rename_faces(|k, name| { *name = Given::face_name(k.index()).into(); });
        let (lo, hi) = brep.edge_bounds();
        let extent = if lo[0].is_finite() { (lo, hi) } else { brep.bounds() };
        let brep = std::sync::Arc::new(brep);
        let read = crate::brep::recipe::Given { brep, digest, by: crate::brep::geom::Rigid::identity() };
        Given { read, extent }
    }

    /// The name `Given::new` gives face `k`.
    pub fn face_name(k: usize) -> String {
        format!("{GIVEN_FACE}{k}")
    }

    pub fn brep(&self) -> &std::sync::Arc<crate::brep::topo::Brep> {
        &self.read.brep
    }

    pub fn digest(&self) -> u64 {
        self.read.digest
    }

    /// A box about it (millimetres): its vertices' and edges' (`Brep::edge_bounds`, what a scale
    /// is picked by, never a surface inverted), or its whole bounds where it has none of them;
    /// empty where neither has a point.
    pub fn extent(&self) -> crate::brep::geom::Box3 {
        self.extent
    }

    /// The recipe's node of it standing where `at` puts it (millimetres, `Sketch::stood`), written
    /// about `about` (millimetres, the world's where `None`): the B-rep shared, the build moving it
    /// there.
    pub fn node(&self, at: crate::brep::geom::Rigid, about: Option<[f64; 3]>)
        -> crate::brep::recipe::Given {
        let mut by = at;
        if let Some(a) = about {
            by.t = std::array::from_fn(|k| by.t[k] - a[k]);
        }
        crate::brep::recipe::Given { by, ..self.read.clone() }
    }

    /// Its B-rep standing where `at` puts it (millimetres): the file's own, shared, where that is
    /// where the file has it.
    pub fn stood(&self, at: &crate::brep::geom::Rigid) -> std::sync::Arc<crate::brep::topo::Brep> {
        if *at == crate::brep::geom::Rigid::identity() {
            return self.read.brep.clone();
        }
        std::sync::Arc::new(self.read.brep.moved(at))
    }

    /// `extent`, about the body where `at` puts it: a box about that box moved.
    pub fn extent_stood(&self, at: &crate::brep::geom::Rigid) -> crate::brep::geom::Box3 {
        let (lo, hi) = self.extent;
        if !lo[0].is_finite() || *at == crate::brep::geom::Rigid::identity() {
            return self.extent;
        }
        let mut out = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for corner in 0..8 {
            let p = at.point(std::array::from_fn(|k| if corner >> k & 1 == 0 { lo[k] } else { hi[k] }));
            for k in 0..3 {
                out.0[k] = out.0[k].min(p[k]);
                out.1[k] = out.1[k].max(p[k]);
            }
        }
        out
    }
}

/// The node's: the digest and the B-rep's size, never its every face (a read B-rep may be
/// megabytes).
impl std::fmt::Debug for Given {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        self.read.fmt(f)
    }
}

/// One leg of a face family over a chain (#243 L4): the face its station sweeps, its running
/// number, the index of its link — where the leg's number starts on the family's — and its
/// station's entities in the order of their names under the leg, so each leg's `i`th is every
/// other's (the stations are one instance drawn once a link): where one link meets the next,
/// the next leg's station starts where this one's ends.
#[derive(Clone, Debug)]
pub struct FamilyLeg {
    pub face: u32,
    pub held: String,
    pub at: f64,
    pub ents: Vec<EntRef>,
}

/// A leg as a family steps it: its face, its running number, where that number starts on the
/// family's (`at`), and the leg's own interval in it.
#[derive(Clone, Debug)]
pub struct Leg<'a> {
    pub face: u32,
    pub held: &'a str,
    pub at: f64,
    pub from: f64,
    pub to: f64,
}

impl SolidDef {
    /// A face family's legs, in order of its running number: over one path the one leg, its
    /// interval the family's; over a chain each link's part of it, in the leg's own number.
    pub fn legs(&self) -> Vec<Leg<'_>> {
        let SolidDef::Family { face, over, legs, .. } = self else { return Vec::new() };
        let (a, b) = over.pair();
        if legs.is_empty() {
            return vec![Leg { face: *face, held: &over.name, at: 0.0, from: a, to: b }];
        }
        legs.iter().map(|l| Leg {
            face: l.face,
            held: &l.held,
            at: l.at,
            from: a.max(l.at) - l.at,
            to: b.min(l.at + 1.0) - l.at,
        }).collect()
    }
}

impl SolidDef {
    /// The set of a body's that `word` fills — `union`'s, `cut`'s or `common`'s — or `None` for a
    /// solid that is not a body.
    pub fn body_set(&mut self, word: crate::vocab::BodyWord) -> Option<&mut Vec<u32>> {
        use crate::vocab::BodyWord;
        match (self, word) {
            (SolidDef::Body { on, .. }, BodyWord::Union) => Some(on),
            (SolidDef::Body { through, .. }, BodyWord::Cut) => Some(through),
            (SolidDef::Body { bound, .. }, BodyWord::Common) => Some(bound),
            _ => None,
        }
    }

    /// **A bare `solid(S)`**: the stock of a body with nothing on, through or bound by it
    /// (`part := solid(bracket)`), `None` for any other solid.
    pub fn bare_stock(&self) -> Option<usize> {
        match self {
            SolidDef::Body { stock, on, through, bound }
                if on.is_empty() && through.is_empty() && bound.is_empty() => Some(*stock as usize),
            _ => None,
        }
    }
}

impl Sketch {
    /// **The body a file gives that solid `i` is, untouched** (#993 stage 2): `i` itself where it
    /// is one, or the stock of a bare `solid(bracket)` over one; `None` for any other solid.
    pub fn given_untouched(&self, i: usize) -> Option<usize> {
        let given = |k: usize| matches!(self.solids.get(k)?.def, SolidDef::Given(..)).then_some(k);
        given(i).or_else(|| self.solids.get(i)?.def.bare_stock().and_then(given))
    }
}

/// A solid, as the document names it.
#[derive(Clone, Debug)]
pub struct SolidE {
    pub def: SolidDef,
    /// What the document calls it — see `FaceE::name`.
    pub name: String,
    pub class: Classes,
    /// Its name as the document writes it, where a `repeat` or a `ring` stands on the way
    /// (#760): each copy an index on the declaration the copy holds — `drill` of `repeat 6 { … }`,
    /// named `#7.1.drill`, is `drill[1]`, and `pad` of an instance `joint` there,
    /// `#7.1.joint.pad`, is `joint[1].pad` — so the route a face is named by through a body
    /// carries the index (`solid::step_through`).  `None` where the name is what the document
    /// writes, and for a word's solid (a round's `taken`), whose copies' faces are named as one.
    pub written: Option<String>,
    /// What it is made of, `solid(…) of steel` (#510 P3): a key of `Sketch::materials`.  `None`
    /// for a solid that says nothing of it.
    pub material: Option<String>,
    /// What it is a function of, where a closed instance made it (#566): its binding's key and
    /// the frame the instance stands in.  Solids of one key are one evaluation, placed by each
    /// one's frame (`Sketch::bound`).  `None` for any other solid, evaluated as its own.
    pub binding: Option<super::Binding>,
    /// Where it is a body, how many of its `on`, `through` and `bound`, the first of each, are its
    /// own set's members (`{ q | q in a; q in b }`) and no statement's (#1929), in the order of
    /// `BodyWord`: what is in `union` with it is joined to the body those make (`Sketch::join_body`).
    pub own: [u32; 3],
}

/// A named implicit envelope, over an interval of the shared roll (a `Running`, #391 S1; its
/// ends in degrees, `radians` what the kernels read). Evaluated after solving
/// (`envelope::GeneratedEnvelope`) where its source is a revolution's named side, and held to in
/// the solve (`envelope::held`, #283) where the drawing says what its source is before the
/// relations are stated (`held`).
#[derive(Clone, Debug)]
pub struct EnvelopeE {
    /// The named side of a revolution it is generated by, once the solids are built: `None`
    /// before then, and for a set's envelope, which has no such side.
    pub surface: Option<u32>,
    pub motion: u32,
    pub roll: super::Running,
    pub name: String,
    pub class: Classes,
    /// What a relation holding something to it reads its source as.
    pub held: Held,
}

/// **The meshing of two flanks** (#283, step 3): `contact := meshing(pinion_flank, gear_flank over
/// t in (a, b), under: mesh)` — tooth contact analysis, the first flank turning with `mesh`'s
/// observer (the pinion's turn), the second with its source (the gear's).  Held to in the solve by
/// a point on its path of contact (`CKind::PointOnMeshing`), which owns the phase, the lag and a
/// place on each flank, and traced over the phase after it (`envelope::meshing::Meshing`).  Its
/// phase runs over an interval of the shared roll (a `Running`, #391 S1), in degrees.
#[derive(Clone, Debug)]
pub struct MeshingE {
    pub flanks: [Flank; 2],
    pub motion: u32,
    pub roll: super::Running,
    pub name: String,
    pub class: Classes,
    /// The first flank's ease-off, where it is eased (#345).
    pub ease: Option<Ease>,
}

/// **Ease-off** (#345 S2): `meshing(…, ease: M, along: l, profile: κₚ, lengthwise: κₗ)` relieves
/// the first flank along its normal by `½ κₗ s² + ½ κₚ r²`, `s` how far its point is from `M`
/// along `l` and `r` how far across it (`envelope::meshing::Ease`).
#[derive(Clone, Debug, PartialEq)]
pub struct Ease {
    /// The point it is eased about.
    pub about: u32,
    /// The line whose direction is lengthwise.
    pub along: u32,
    /// The curvatures across the line and along it, per length: stated, or affine in an unknown
    /// of the drawing, which the contacts read as a column.
    pub numbers: [TermNumber; 2],
}

impl Ease {
    /// The unknowns its numbers read, and where each starts: where it was seeded, else zero.
    pub fn unknowns(&self, declared: &BTreeMap<String, Declared>) -> Vec<(String, f64)> {
        self.numbers.iter().filter_map(|n| {
            let (name, _) = n.free.clone().filter(|(_, m)| *m != 0.0)?;
            let seed = declared.get(&name).and_then(|d| d.seed).unwrap_or(0.0);
            Some((name, seed))
        }).collect()
    }
}

/// **A traced body in space** (#326): a point of a component as one or two of its numeric
/// formals run, its body solved in space (`traced::Body`).  Held to by a contact owning a place
/// on it (`CKind::PointOnTraced` and the four at a point already on it), never drawn.
#[derive(Clone, Debug)]
pub struct TracedE {
    pub body: crate::traced::Body,
    /// What the component was given, in its formals' order: points (their lifts), lines (their
    /// ends' lifts) and motions (their axes' ends), the columns of every contact after its place.
    pub args: Vec<EntRef>,
    /// The constant numbers it was given, in the body's order.
    pub values: Vec<f64>,
    /// The formals that run, in order — one for a curve, two for a surface — each a parameter
    /// axis (#391 S1): its name in the component, its dimension, and the interval it runs over
    /// as written (degrees for an angle).
    pub over: Vec<super::Running>,
    /// Where a march to a place starts, the formals' anchor.
    pub home: [f64; 2],
    /// The unknowns of the drawing the body places, in its order, where it is the drawing's own
    /// moving part (#398 F, `followed::lower`): a point followed along a parameter in space, its
    /// one argument the followed curve, its home and its pose read off the sheet
    /// (`traced::consts_of`).  Empty for a component's body.
    pub pose: Vec<u32>,
    pub name: String,
    pub class: Classes,
}

impl TracedE {
    /// How many formals run: one for a curve, two for a surface.
    pub fn formals(&self) -> usize {
        self.body.n_formals()
    }

    /// The followed curve the body stands for (#398 F), where it is one's.
    pub fn followed(&self) -> Option<usize> {
        (!self.pose.is_empty()).then(|| self.args[0].i())
    }

    /// The point a frame the drawing moves holds and the body traces (`Sketch::draw_held`), where
    /// it traces one: its three numbers along the frame's axes are columns after the curve's.
    pub fn held(&self) -> Option<usize> {
        self.followed().and(self.args.get(1)).map(|p| p.i())
    }

    /// Each formal's interval as written, in order; a curve's second none (`[0, 0]`): what a
    /// contact's constants pack.
    pub fn domain(&self) -> [[f64; 2]; 2] {
        std::array::from_fn(|k| self.over.get(k).map_or([0.0; 2], |r| r.span()))
    }
}

/// A flank a meshing turns: an envelope in space (generated), or a source surface standing in its
/// member (formed) — a cone or a cylinder set, or a revolution's named side — read as an
/// envelope's source is (`Held`).
#[derive(Clone, Debug, PartialEq)]
pub enum Flank {
    Envelope(u32),
    Formed(Held),
    /// A surface traced in space, as its member sees it (#326): the flank stated by its contact
    /// alone.
    Traced(u32),
}

/// What the solve reads an envelope's source as (#283): a surface of revolution whose numbers are
/// the drawing's, read before any relation is stated.
#[derive(Clone, Debug, PartialEq)]
pub enum Held {
    /// Nothing the solve can read, and why: a relation naming the envelope is refused saying so.
    Not(String),
    /// A revolution's named side: the line or axis it turns about and the profile edge (a line,
    /// an arc or a circle) it turns, drawn in the profile's view.
    Revolution { axis: EntRef, edge: EntRef },
    /// A set's surface, its body applied to the hidden point `probe` (`{envelope}#probe`, held):
    /// the shape what it states there says, once it is stated.
    Set { probe: u32, shape: Option<SetShape> },
}

/// A set's surface as an envelope reads it, off the one relation its body states at its point.
#[derive(Clone, Debug, PartialEq)]
pub struct SetShape {
    pub kind: SetKind,
    /// The line it is about.
    pub axis: u32,
    /// A plane's point, from which its number runs along the axis (#326); `None` for a
    /// revolution.
    pub origin: Option<u32>,
    /// A cone's half angle, a cylinder's radius or a plane's distance along its axis, in the kernels' units: stated, or affine in an
    /// unknown of the drawing — which the envelope's contacts read as a column, so it is bound
    /// even where no other row reads it (`expr::evaluate`).
    pub number: TermNumber,
    /// What the number stood at as the set's text was read: where that unknown starts.
    pub stood: f64,
    /// A direction the axis did not run along when the shape was read, which says where the
    /// place's turn round it starts: read once, so a place a contact owns means the same turn
    /// from one solve to the next.
    pub reference: [f64; 3],
}

impl SetShape {
    /// The unknown its number reads, where it reads one, and where that unknown starts: where it
    /// was seeded (`half: hint(20deg)`), else where the set's text stood.
    pub fn unknown(&self, declared: &BTreeMap<String, Declared>) -> Option<(String, f64)> {
        let (name, m) = self.number.free.clone().filter(|(_, m)| *m != 0.0)?;
        let seed = declared.get(&name).and_then(|d| d.seed);
        Some((name, seed.unwrap_or((self.stood - self.number.c) / m)))
    }
}

/// Which surface a set is, as an envelope reads it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetKind {
    /// The angle `number` from the line `axis`, seen from its start (`std.sets.Cone`,
    /// `std.sets.ConeThrough` about its spine).
    Cone,
    /// The distance `number` from the line `axis` (`std.sets.Cylinder`).
    Cylinder,
    /// The distance `number` along the line `axis` from the point `origin` (`std.sets.HalfSpace`'s
    /// face, #326): a plane square to the line.
    Plane,
}

#[derive(Clone, Debug)]
pub struct SurfaceE {
    pub solid: u32,
    pub edge: EntRef,
    /// Angular limits in radians, measured along the source revolution's declared sense.
    /// None retains the entire source sweep. Parameters keep the original source chart.
    pub span: Option<[f64;2]>,
    pub name: String,
    pub class: Classes,
}

/// One shared angular parameter drives every kind. `advance` is a length (model
/// units) travelled along the axis per full turn of that parameter: zero makes a
/// rotation, nonzero a screw, and a translation moves without turning.
#[derive(Clone, Debug, PartialEq)]
pub enum MotionDef {
    Rotation { axis: u32, ratio: f64, advance: f64 },
    /// A turn in a view about a point of it (`std.Spin`): a rotation about the line through
    /// `centre` square to its view, which is what it reads as in space; in the plane its centre is
    /// a column of whatever is generated under it (`generate.rs`).
    Turn { centre: u32, ratio: f64 },
    Translation { axis: u32, advance: f64 },
    Relative { source: u32, observer: u32 },
    /// The inverse of motion `of`, minted where a chain is lowered (`Sketch::chain`): a joint's
    /// inverse turns and slides back (its ratio and advance negated) and a relative's
    /// swaps its two sides, so every reader reads it as the steps it already knows.
    Inverse { of: u32 },
    /// A frame's joint whose holding relations name no line or centre the kinds above are written
    /// over (#383): turned `ratio` a radian about the axis `axis` (an `AxisE`) as the solve leaves
    /// it, advancing `advance` along it a turn.  Read after the solve (`Family::read`); a reader
    /// that needs a motion's kind before it (a profile in the plane, an envelope the solve holds)
    /// refuses it, naming what would settle it.
    Joint { axis: u32, ratio: f64, advance: f64 },
    /// **A joint driven by its frame's value** (#391 S5): the joint node `of` standing at `law`,
    /// the value's text written over the declared parameter `over`, at every roll — the roll is
    /// that parameter while a reading runs over it.  Minted beside the joint's own node, which
    /// `x in f` reads at the value worked out; every other reading of the frame's motion reads
    /// this one (`motion::Law`).  A row the solve holds reads its law as a point carried to a roll
    /// and its rate (#398 G, `envelope::held::Moving::driven`) and as an envelope in space
    /// generated under it (`envelope::held::Parts::of`); a meshing's relation reading it is
    /// refused (`envelope::held`).
    Driven { of: u32, law: String, over: String },
    /// **A frame along a path** (#398 C): the jointed frame `frame` whose joint is held along the
    /// path `guide` (`g coincident f.axis`, `std.stations.Along`), standing where the path's
    /// parameter puts it — its pose at `u` read off the guide after the solve, the frame square to
    /// the path's tangent there and turned as the path makes it from where the frame is drawn, its
    /// home. `frenet` says how much of the path's torsion it turns with: none, the
    /// rotation-minimising frame (`std.stations.On`'s, `std.stations.Minimal`'s: the joint's ratio
    /// 0), or all, the path's own (`std.stations.Frenet`'s: ratio 1).  Read after the solve
    /// (`motion::Family`) by what rides on the frame and is swept as a parameter runs; a row reads
    /// no guide (`envelope::held`).
    Guided { guide: super::Rail, frame: u32, frenet: bool },
    /// **A frame the drawing moves** (#398 F): the frame `frame`, with no joint of its own, placed
    /// by relations on geometry the drawing moves as the declared parameter `over` runs — a
    /// coupler's frame, `std.Turned(b, c)` — standing where the drawing followed along `over`
    /// puts it (`follow::followed`), carried from where it now stands.  Read after the solve
    /// (`motion::Family`, the stations fitted between) by a sweep, a placement and an envelope
    /// over the roll, the roll that parameter; a row reads no march (`envelope::held`).
    Followed { frame: u32, over: String },
}

#[derive(Clone, Debug)]
pub struct MotionE {
    pub def: MotionDef,
    pub name: String,
    pub class: Classes,
    /// **A joint's numbers the solve finds** (#383 stage 5): its frame's ratio and advance
    /// parameters, where either is an unknown — read wherever the motion is read and standing in
    /// for `def`'s own (`MotionE::rotation`), and a column of every row reading the motion
    /// (`envelope::held`).  `None` for a motion whose numbers are stated.
    pub numbers: Option<[u32; 2]>,
    /// **The turn about a line** (#748): a radian a radian of the roll about the line (a
    /// `Rotation`) or axis (a `Joint`) its `def` names, minted where `under:` names that line
    /// rather than a frame — so it holds nothing and adds no unknown.  What it is found again by
    /// (`program::motions::turn_about`), never its name; `false` for a frame's joint and every
    /// node read off one.  **The slide along one** (#1056, `program::motions::slide`), `x at(along:
    /// l) d`, is marked so too: a `Translation`, or a `Joint` that turns nothing.
    pub about: bool,
}

impl MotionE {
    /// A rotation's `(ratio, advance)` on the drawing as it now stands: `def`'s numbers, or the
    /// joint's parameters where the solve finds them.  The one reader of a rotation's numbers, so
    /// a snapshot and a cache key cannot disagree.  Roll 0 is as drawn: a rotation has no phase.
    pub fn rotation(&self, sk: &crate::model::Sketch) -> Result<(f64, f64), String> {
        let (ratio, advance) = match self.def {
            MotionDef::Rotation { ratio, advance, .. } => (ratio, advance),
            MotionDef::Turn { ratio, .. } => (ratio, 0.0),
            _ => return Err(format!("`{}` is not a rotation", self.name)),
        };
        Ok(match self.solved(sk) {
            Some([r, a]) => (r, if matches!(self.def, MotionDef::Turn { .. }) { 0.0 } else { a }),
            None => (ratio, advance),
        })
    }

    /// A translation's advance, likewise.
    pub fn advance(&self, sk: &crate::model::Sketch) -> Result<f64, String> {
        let MotionDef::Translation { advance, .. } = self.def else {
            return Err(format!("`{}` is not a translation", self.name));
        };
        Ok(self.solved(sk).map_or(advance, |[_, a]| a))
    }

    /// The joint's ratio and advance as the solve leaves them, where it finds them.
    fn solved(&self, sk: &crate::model::Sketch) -> Option<[f64; 2]> {
        self.numbers.map(|q| q.map(|p| sk.params.get(p as usize).map_or(f64::NAN, |x| x.value)))
    }
}

impl crate::model::Sketch {
    /// **A chain** of two motions (`docs/frames-plan.md`, stage 1): `inner` carried by `outer`,
    /// the pose `outer(τ)·inner(τ)` — a planet's turn on its arm's.  Lowered as it is pushed, so
    /// no reader learns a new step: two joints about one axis (one line, or one centre) whose
    /// numbers are stated fold to one joint, their ratios and advances adding — a gear
    /// train on one shaft reads as the single turn `Family::screw` and the generating classes
    /// admit — and any other pair is the relative of `inner` seen from `outer`'s minted inverse,
    /// `inv(outer)⁻¹·inner`.  Returns the chain's index in `motions`.
    pub fn chain(&mut self, outer: usize, inner: usize, name: &str) -> Result<usize, String> {
        let n = self.motions.len();
        if outer >= n || inner >= n {
            return Err("no such motion".into());
        }
        let (a, b) = (&self.motions[outer], &self.motions[inner]);
        let plain = a.numbers.is_none() && b.numbers.is_none();
        let folded = match (&a.def, &b.def) {
            (MotionDef::Rotation { axis: l, ratio: r1, advance: a1 },
             MotionDef::Rotation { axis: k, ratio: r2, advance: a2 }) if plain && l == k =>
                Some(MotionDef::Rotation { axis: *l, ratio: r1 + r2, advance: a1 + a2 }),
            (MotionDef::Turn { centre: c, ratio: r1 },
             MotionDef::Turn { centre: d, ratio: r2 }) if plain && c == d =>
                Some(MotionDef::Turn { centre: *c, ratio: r1 + r2 }),
            (MotionDef::Translation { axis: l, advance: a1 },
             MotionDef::Translation { axis: k, advance: a2 }) if plain && l == k =>
                Some(MotionDef::Translation { axis: *l, advance: a1 + a2 }),
            _ => None,
        };
        let class = Classes::default();
        let def = match folded {
            Some(def) => def,
            None => {
                let inverse = self.motions.len();
                self.motions.push(MotionE { def: MotionDef::Inverse { of: outer as u32 },
                    name: format!("{name}⁻"), class: class.clone(), numbers: None, about: false });
                MotionDef::Relative { source: inner as u32, observer: inverse as u32 }
            }
        };
        self.motions.push(MotionE { def, name: name.to_string(), class, numbers: None,
                                    about: false });
        Ok(self.motions.len() - 1)
    }
}

impl SolidE {
    /// Its name as the document writes it (`written`, else `name`).
    pub fn written_name(&self) -> &str {
        self.written.as_deref().unwrap_or(&self.name)
    }

    /// Whether it stands beside what it is read of — a placed copy, a mirror image — which is still
    /// where it was drawn, a part or not by what else uses it.
    pub fn stands_beside(&self) -> bool {
        matches!(self.def, SolidDef::Placed { .. } | SolidDef::Mirrored { .. })
    }

    /// Boolean operands only; a through-extent target is a separate evaluation dependency.
    pub fn operands(&self) -> Vec<u32> {
        match &self.def {
            SolidDef::Placed { source, .. } | SolidDef::Mirrored { source, .. }
                | SolidDef::Swept { source, .. } => vec![*source],
            SolidDef::Prism { .. } | SolidDef::Revolve { .. } | SolidDef::Through { .. }
                | SolidDef::Region { .. } | SolidDef::Family { .. } | SolidDef::Given(..)
                | SolidDef::Empty => {
                Vec::new()
            }
            SolidDef::Body { stock, on, through, bound } => {
                let mut v = vec![*stock];
                v.extend(on.iter().copied());
                v.extend(through.iter().copied());
                v.extend(bound.iter().copied());
                v
            }
        }
    }

    /// The faces a sweep makes besides its section's sides, by their own names (#188, the one
    /// table): a prism's caps, a face family's ends and a partial turn's.
    pub fn caps(&self) -> &'static [&'static str] {
        match &self.def {
            SolidDef::Prism { .. } | SolidDef::Through { .. } => &["near", "far"],
            SolidDef::Family { .. } => &["start", "end"],
            SolidDef::Revolve { sweep, .. } if sweep.value.abs() < std::f64::consts::TAU - 1e-9 => {
                &["start", "end"]
            }
            _ => &[],
        }
    }

    /// The face it is swept from, if it is swept from one.
    pub fn face(&self) -> Option<u32> {
        match &self.def {
            SolidDef::Prism { face, .. } | SolidDef::Revolve { face, .. } | SolidDef::Through { face, .. } => Some(*face),
            // a family's face is its station's, at one station of many: no profile to sweep
            SolidDef::Body { .. } | SolidDef::Placed { .. } | SolidDef::Mirrored { .. }
                | SolidDef::Swept { .. } | SolidDef::Region { .. } | SolidDef::Family { .. }
                | SolidDef::Given(..) | SolidDef::Empty => None,
        }
    }
}

/// **The solids that are objects**: the ones nothing else is made of.
///
/// A part is written as a stock, the features cut out of it, and the body that is the term over
/// them — four names for one thing plus three holes.  Only the body is an object, and the rule
/// says so without the document having to: a solid named as another's operand is a *feature* of
/// it.  A `construction` solid is scaffolding and never an object, used or not — a gear pair's
/// crown cutters stand in the model for the analytic surfaces read off them, and drawn they
/// would bury the gears.  Otherwise a document that names none — every solid an operand of some
/// other — has a cycle, which the elaborator has already refused.  The model's own (#409): solid
/// evaluation asks it of the sketch, and `overview` re-exports it.
///
/// **A copy is not made of its source** (#904 A10): `b := a at(under: m) τ` stands a second solid
/// of `a`'s shape, and `a` is still where it was drawn, so being read at a value does not make
/// `a` a feature — only being made into something else does; and no more is its mirror image,
/// `b := a mirrored(side)`.  A sweep is made of its stock: the swept body is what the stock passes
/// through.
///
/// **A body a file gives is never an object** (#993 stage 2): it is what the document reads, an
/// operand of what it makes, however it is read — a body's stock, a set's membership, a claim's,
/// a tool — and never a part of its own in the report, the cut list, the picture or an assembly.
/// Nor is a refused solid, which is nothing, nor one with no end of its own (#1966): a prism through
/// everything whose copies cut is a tool where it is drawn too.
pub fn objects(sk: &Sketch) -> Vec<usize> {
    let mut used = vec![false; sk.solids.len()];
    for s in sk.solids.iter().filter(|s| !s.stands_beside()) {
        for o in s.operands() {
            if let Some(u) = used.get_mut(o as usize) {
                *u = true;
            }
        }
    }
    (0..sk.solids.len())
        .filter(|&i| !used[i] && !sk.roles_of(EntRef::solid(i)).construction)
        .filter(|&i| !matches!(sk.solids[i].def, SolidDef::Given(..) | SolidDef::Empty))
        .filter(|&i| !crate::solid::endless::is(sk, i))
        .collect()
}

// **What a rebuild renumbers** (`graft`): each value's references through a renumbering, every
// field named, so a field added to one of these is decided here — and `None` where something the
// value cannot be without did not come along, as a constraint goes with its entities.

impl FaceLoop {
    pub fn remapped(&self, map: &Remap) -> Option<FaceLoop> {
        let FaceLoop { edges, edge_names } = self;
        Some(FaceLoop { edges: renumbered_all(map, edges)?, edge_names: edge_names.clone() })
    }
}

impl FaceE {
    /// A face goes whole or not at all: lose an edge, a hole's or its plane and it is no loop.
    pub fn remapped(&self, map: &Remap) -> Option<FaceE> {
        let FaceE { edges, edge_names, holes, plane, name, class } = self;
        Some(FaceE {
            edges: renumbered_all(map, edges)?,
            edge_names: edge_names.clone(),
            holes: holes.iter().map(|h| h.remapped(map)).collect::<Option<_>>()?,
            plane: renumbered_opt(map, EntKind::Frame, *plane)?,
            name: name.clone(),
            class: class.clone(),
        })
    }
}

impl MotionDef {
    /// A motion goes with what it is written over: a frame along a path with its path and its
    /// frame (#684 D: the walk renumbers a curve traced in space after the motions, so a frame
    /// along one is left behind).  One the drawing moves goes with its frame, as a
    /// followed curve goes as drawn: the parameter it runs over is the source's, so nothing is
    /// read of it until the document it lands in is elaborated.
    pub fn remapped(&self, map: &Remap) -> Option<MotionDef> {
        let motion = |m: u32| renumbered(map, EntKind::Motion, m);
        let line = |l: u32| renumbered(map, EntKind::Line, l);
        Some(match self {
            &MotionDef::Rotation { axis, ratio, advance } => {
                MotionDef::Rotation { axis: line(axis)?, ratio, advance }
            }
            &MotionDef::Turn { centre, ratio } => {
                MotionDef::Turn { centre: renumbered(map, EntKind::Point, centre)?, ratio }
            }
            &MotionDef::Translation { axis, advance } => {
                MotionDef::Translation { axis: line(axis)?, advance }
            }
            &MotionDef::Relative { source, observer } => {
                MotionDef::Relative { source: motion(source)?, observer: motion(observer)? }
            }
            &MotionDef::Inverse { of } => MotionDef::Inverse { of: motion(of)? },
            &MotionDef::Joint { axis, ratio, advance } => {
                MotionDef::Joint { axis: renumbered(map, EntKind::Axis, axis)?, ratio, advance }
            }
            // its law reads the numbers it was written over by name, as a dimension's text does
            MotionDef::Driven { of, law, over } => {
                MotionDef::Driven { of: motion(*of)?, law: law.clone(), over: over.clone() }
            }
            &MotionDef::Guided { ref guide, frame, frenet } => {
                MotionDef::Guided { guide: guide.remapped(&|e| map(e))?, frame: renumbered(map, EntKind::Frame, frame)?,
                                    frenet }
            }
            MotionDef::Followed { frame, over } => MotionDef::Followed {
                frame: renumbered(map, EntKind::Frame, *frame)?, over: over.clone() },
        })
    }
}

impl MotionE {
    /// A joint's numbers the solve finds are its frame's, and are renumbered with the frame's
    /// joint (`graft`), so they are not this value's to carry.
    pub fn remapped(&self, map: &Remap) -> Option<MotionE> {
        let MotionE { def, name, class, numbers: _, about } = self;
        Some(MotionE { def: def.remapped(map)?, name: name.clone(), class: class.clone(),
                       numbers: None, about: *about })
    }
}

impl FamilyLeg {
    pub fn remapped(&self, map: &Remap) -> Option<FamilyLeg> {
        let FamilyLeg { face, held, at, ents } = self;
        Some(FamilyLeg { face: renumbered(map, EntKind::Face, *face)?, held: held.clone(), at: *at,
                         ents: renumbered_all(map, ents)? })
    }
}

impl SolidDef {
    /// A solid is its term, and a term missing anything it is written over — a face, an
    /// operand, an extent's target, a family's whole station, a region's probe or a term's
    /// geometry — is not that solid.
    pub fn remapped(&self, map: &Remap) -> Option<SolidDef> {
        let face = |f: u32| renumbered(map, EntKind::Face, f);
        let solid = |s: u32| renumbered(map, EntKind::Solid, s);
        let motion = |m: u32| renumbered(map, EntKind::Motion, m);
        let solids = |v: &[u32]| v.iter().map(|&s| solid(s)).collect::<Option<Vec<_>>>();
        Some(match self {
            SolidDef::Placed { source, motion: m, at } => {
                SolidDef::Placed { source: solid(*source)?, motion: motion(*m)?, at: at.clone() }
            }
            SolidDef::Mirrored { source, axis } => {
                SolidDef::Mirrored { source: solid(*source)?, axis: *axis }
            }
            SolidDef::Swept { source, motion: m, roll } => SolidDef::Swept {
                source: solid(*source)?,
                motion: motion(*m)?,
                roll: match roll {
                    Roll::Through => Roll::Through,
                    Roll::Stated(r) => Roll::Stated(r.clone()),
                },
            },
            SolidDef::Prism { face: f, from, to, draft } => SolidDef::Prism {
                face: face(*f)?, from: from.clone(), to: to.clone(), draft: draft.clone(),
            },
            SolidDef::Through { face: f } => SolidDef::Through { face: face(*f)? },
            SolidDef::Revolve { face: f, axis, sweep, sense } => SolidDef::Revolve {
                face: face(*f)?, axis: map(*axis)?, sweep: sweep.clone(), sense: *sense,
            },
            SolidDef::Body { stock, on, through, bound } => SolidDef::Body {
                stock: solid(*stock)?, on: solids(on)?, through: solids(through)?,
                bound: solids(bound)?,
            },
            SolidDef::Region { probe, terms } => SolidDef::Region {
                probe: renumbered(map, EntKind::Point, *probe)?,
                terms: terms.iter().map(|t| t.remapped(map)).collect::<Option<_>>()?,
            },
            SolidDef::Family { face: f, station, own, over, legs, under } => SolidDef::Family {
                face: face(*f)?,
                station: renumbered_all(map, station)?,
                own: renumbered_all(map, own)?,
                over: over.clone(),
                legs: legs.iter().map(|l| l.remapped(map)).collect::<Option<_>>()?,
                under: match under { Some(m) => Some(motion(*m)?), None => None },
            },
            SolidDef::Given(g, Stand { frame, turns }) => SolidDef::Given(g.clone(), Stand {
                frame: match frame {
                    Some(f) => Some(renumbered(map, EntKind::Frame, *f)?),
                    None => None,
                },
                turns: turns.iter().map(|&(about, k, n)| Some((map(about)?, k, n)))
                    .collect::<Option<_>>()?,
            }),
            SolidDef::Empty => SolidDef::Empty,
        })
    }
}

impl SolidE {
    /// Whether it is a body's own set, made before what is in `union` with the body (#1929,
    /// `Sketch::make_own_set`): a body of its members and no statement's.  Asked of a body's stock;
    /// a body the document declares is so too until a statement joins it.
    pub fn is_own_set(&self) -> bool {
        matches!(&self.def, SolidDef::Body { on, through, bound, .. }
            if through.len() + bound.len() > 0 && self.own == [on, through, bound].map(|s| s.len() as u32))
    }

    /// Its frames and turns are the source's binding: copied, it is evaluated as its own.
    pub fn remapped(&self, map: &Remap) -> Option<SolidE> {
        let SolidE { def, name, class, written, material, binding: _, own } = self;
        Some(SolidE { def: def.remapped(map)?, name: name.clone(), class: class.clone(),
                      written: written.clone(), material: material.clone(), binding: None, own: *own })
    }
}

impl SurfaceE {
    pub fn remapped(&self, map: &Remap) -> Option<SurfaceE> {
        let SurfaceE { solid, edge, span, name, class } = self;
        Some(SurfaceE { solid: renumbered(map, EntKind::Solid, *solid)?, edge: map(*edge)?,
                        span: *span, name: name.clone(), class: class.clone() })
    }
}

impl SetShape {
    pub fn remapped(&self, map: &Remap) -> Option<SetShape> {
        let SetShape { kind, axis, origin, number, stood, reference } = self;
        Some(SetShape {
            kind: *kind,
            axis: renumbered(map, EntKind::Line, *axis)?,
            origin: renumbered_opt(map, EntKind::Point, *origin)?,
            number: number.clone(),
            stood: *stood,
            reference: *reference,
        })
    }
}

impl Held {
    /// What the solve reads of a source, in the copy's own geometry.  It never takes its reader
    /// with it: a part left behind leaves the copy with nothing it can read (`Held::Not`), said
    /// where a relation names it.
    pub fn remapped(&self, map: &Remap) -> Held {
        let read = || Some(match self {
            Held::Not(why) => Held::Not(why.clone()),
            Held::Revolution { axis, edge } => {
                Held::Revolution { axis: map(*axis)?, edge: map(*edge)? }
            }
            Held::Set { probe, shape } => Held::Set {
                probe: renumbered(map, EntKind::Point, *probe)?,
                shape: match shape {
                    Some(s) => Some(s.remapped(map)?),
                    None => None,
                },
            },
        });
        read().unwrap_or_else(|| Held::Not("its source was left behind when it was copied".into()))
    }
}

impl Flank {
    /// An envelope or a traced body goes with its flank; a source read as an envelope's is
    /// (`Held::remapped`) reads nothing where it was left behind.
    pub fn remapped(&self, map: &Remap) -> Option<Flank> {
        Some(match self {
            Flank::Envelope(v) => Flank::Envelope(renumbered(map, EntKind::Envelope, *v)?),
            Flank::Formed(h) => Flank::Formed(h.remapped(map)),
            Flank::Traced(t) => Flank::Traced(renumbered(map, EntKind::Traced, *t)?),
        })
    }
}

impl EnvelopeE {
    pub fn remapped(&self, map: &Remap) -> Option<EnvelopeE> {
        let EnvelopeE { surface, motion, roll, name, class, held } = self;
        Some(EnvelopeE {
            surface: renumbered_opt(map, EntKind::Surface, *surface)?,
            motion: renumbered(map, EntKind::Motion, *motion)?,
            roll: roll.clone(),
            name: name.clone(),
            class: class.clone(),
            held: held.remapped(map),
        })
    }
}

impl Ease {
    pub fn remapped(&self, map: &Remap) -> Option<Ease> {
        let Ease { about, along, numbers } = self;
        Some(Ease { about: renumbered(map, EntKind::Point, *about)?,
                    along: renumbered(map, EntKind::Line, *along)?, numbers: numbers.clone() })
    }
}

impl MeshingE {
    /// Its flanks and its motion, and an ease's point and line, each copied with it (#283).
    pub fn remapped(&self, map: &Remap) -> Option<MeshingE> {
        let MeshingE { flanks, motion, roll, name, class, ease } = self;
        Some(MeshingE {
            flanks: [flanks[0].remapped(map)?, flanks[1].remapped(map)?],
            motion: renumbered(map, EntKind::Motion, *motion)?,
            roll: roll.clone(),
            name: name.clone(),
            class: class.clone(),
            ease: match ease {
                Some(x) => Some(x.remapped(map)?),
                None => None,
            },
        })
    }
}

impl TracedE {
    /// A traced body goes where everything its component was given came along (#326).
    pub fn remapped(&self, map: &Remap) -> Option<TracedE> {
        let TracedE { body, args, values, over, home, pose, name, class } = self;
        // a followed point's body is the whole drawing's, and travels unlowered as its curve does
        let body = match pose.is_empty() {
            true => body.clone(),
            false => crate::traced::Body { flat: Vec::new() },
        };
        Some(TracedE {
            body,
            args: renumbered_all(map, args)?,
            values: values.clone(),
            over: over.clone(),
            home: *home,
            pose: Vec::new(),
            name: name.clone(),
            class: class.clone(),
        })
    }
}

impl DerivedE {
    /// A picture goes with its body and the planes it is drawn in and cut at.
    pub fn remapped(&self, map: &Remap) -> Option<DerivedE> {
        let DerivedE { solid, plane, at, dims, name, class } = self;
        Some(DerivedE {
            solid: renumbered(map, EntKind::Solid, *solid)?,
            plane: renumbered_opt(map, EntKind::Frame, *plane)?,
            at: renumbered_opt(map, EntKind::Frame, *at)?,
            dims: *dims,
            name: name.clone(),
            class: class.clone(),
        })
    }
}

// Object file schema.
crate::record!(DerivedE { solid, plane, at, dims, name, class });
crate::record!(Ease { about, along, numbers });
crate::record!(EnvelopeE { surface, motion, roll, name, class, held });
crate::record!(Extent { text, value });
crate::record!(FaceE { edges, edge_names, holes, plane, name, class });
crate::record!(FaceLoop { edges, edge_names });
crate::record!(FamilyLeg { face, held, at, ents });
crate::choice!(Flank { Envelope(a0), Formed(a0), Traced(a0) });
crate::choice!(Held { Not(a0), Revolution { axis, edge }, Set { probe, shape } });
crate::record!(Length { value, text });
crate::record!(MeshingE { flanks, motion, roll, name, class, ease });
crate::choice!(MotionDef { Rotation { axis, ratio, advance }, Turn { centre, ratio }, Translation { axis,
    advance }, Relative { source, observer }, Inverse { of }, Joint { axis, ratio, advance }, Driven { of,
    law, over }, Guided { guide, frame, frenet }, Followed { frame, over } });
crate::record!(MotionE { def, name, class, numbers, about });
crate::choice!(Roll { Stated(a0), Through });
crate::choice!(Sense { Ccw, Cw });
crate::choice!(SetKind { Cone, Cylinder, Plane });
crate::record!(SetShape { kind, axis, origin, number, stood, reference });
crate::record!(SolidBearing { solid, path, stmt, span });
crate::record!(SolidClaim { requirement, a, b, over, stmt });
crate::choice!(SolidDef { Placed { source, motion, at }, Swept { source, motion, roll }, Prism { face, from,
    to, draft }, Through { face }, Revolve { face, axis, sweep, sense }, Body { stock, on, through, bound },
    Region { probe, terms }, Family { face, station, own, over, legs, under }, Given(a0, a1), Mirrored { source, axis }, Empty });
crate::record!(Stand { frame, turns });
crate::record!(SolidE { def, name, class, written, material, binding, own });
crate::choice!(SolidRequirement { Inside, Fits { gap }, Clear { gap } });
crate::record!(SurfaceE { solid, edge, span, name, class });
crate::record!(Sweep { over, motion, declared });
crate::record!(TracedE { body, args, values, over, home, pose, name, class });
