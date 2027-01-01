//! The CAD recipe as the kernel builds it: every node `solid::cad` writes, its fields typed, so a
//! reader — this kernel's build, its meridian and sections, the swept construction, the native
//! host — matches a `Node`.  A writer makes these values directly; nothing is written as text and
//! read back.  A profile is kept as written (`Section`: its numbers as they stand, an arc's angles
//! and a normal unnormalised), since the native host hands them on as they are; this kernel reads
//! it into its own `Profile` (`Profile::of`).
use crate::geom::{Surface,V};
use crate::build::family::{Family,Spine};
use crate::build::written::Section;

/// A whole recipe: its nodes in the order they are built (each built from those before it) and
/// the id of the one that is the solid.
#[derive(Clone,Debug,Default)]
pub struct Recipe { pub root: i64,pub nodes: Vec<Named> }

/// A node of a recipe's list: its id, its name (the solid's, as the document spells it) and what
/// it is.  The step it adds to a face's route is each body's to say (`Body::steps`).
#[derive(Clone,Debug)]
pub struct Named { pub id: i64,pub name: String,pub node: Node,
    /// What a failure to build it calls it, where its name is none the document wrote (`"said"`,
    /// #879): a round's solid is named by the use of the word that made it, which no author
    /// reads, so whoever wrote the recipe says it by the body it rounds and its label there.
    pub said: Option<String> }

impl Named {
    /// How a failure names the node: what its writer said, else its name between backticks
    /// (nothing for a node of no name) — what a body's `built_names` hold.
    pub fn called(&self) -> String {
        match &self.said {
            Some(said) => said.clone(),
            None if self.name.is_empty() => String::new(),
            None => format!("`{}`",self.name),
        }
    }
}

/// Material that ends a node with no end of its own (`through`, `half`, `endless`): the nodes
/// `sources` it is made of, and the row-major 3x4 `matrix` that puts what the node says among them
/// (none, where it is written): where a copy of the tool is placed, or a copy of the material read from
/// where the material itself stands.  `reach` is a box among them, no node's: about what of the node is
/// kept, where that is closed by what no node has an end for (two half-spaces across a prism).
#[derive(Clone,Debug,Default)]
pub struct Use { pub sources: Vec<i64>,pub matrix: Option<[f64;12]>,pub reach: Option<crate::geom::Box3> }

impl Use {
    /// Where the use puts a profile through `origin` square to `normal`: its origin and normal.
    pub fn frame(&self,origin: V,normal: V) -> (V,V) {
        match &self.matrix {
            None => (origin,normal),
            Some(m) => {
                let r = crate::geom::Rigid::from_rows(m);
                (r.point(origin),r.vector(normal))
            }
        }
    }

    /// The box about `b`, a box about its sources, as the node says where things are.
    pub(crate) fn about(&self,b: crate::geom::Box3) -> crate::geom::Box3 {
        match &self.matrix {
            None => b,
            Some(m) => {
                let back = crate::geom::Rigid::from_rows(m).inverse();
                let corner = |i: usize| std::array::from_fn(|k| if (i>>k)&1 == 0 { b.0[k] } else { b.1[k] });
                crate::geom::hull((0..8).map(|i| back.point(corner(i))))
            }
        }
    }
}

/// What a node makes.
#[derive(Clone,Debug)]
pub enum Node {
    /// A profile swept along its normal from `from` to `to` (along it from its plane), its sides
    /// tapered by `draft` (radians) where there is one (#245).
    Prism { profile: Section,from: f64,to: f64,draft: Option<f64> },
    /// A profile turned by `angle` (radians) about the line through `origin` along `axis`.
    Revolve { profile: Section,origin: V,axis: V,angle: f64 },
    /// The node `source` moved by the row-major 3x4 `matrix`, reflected where the matrix is a
    /// reflection's (`Rigid::reflects`): the solid's image, a B-rep of its own hand.
    Placed { source: i64,matrix: [f64;12] },
    /// A prism through everything spanning, along its profile's normal, the material of each of
    /// its `uses`: the bodies it is cut from or kept in common with (#737), each read from where
    /// that use's placement puts the profile.
    Through { profile: Section,uses: Vec<Use> },
    /// The body rule over nodes built before it.
    Body(Body),
    /// A ball swept (`solid::canal`, #238, #684 D): the ball of `radius` about `centre` carried
    /// along its centre's path (`Spine`); `face` names the tube's faces.
    Canal { centre: V,radius: f64,spine: Spine,face: String },
    /// A region in general position (`solid::bounded`, #238): the common of the pieces kept within,
    /// less those kept outside.
    Region(Vec<Kept>),
    /// A region within reach of a body (`solid::grown`): the node `body`, and each piece glued to
    /// it where they share a face.
    Grown { body: i64,pieces: Vec<Node> },
    /// Pieces glued to one another where they share a face, the first to the next, and the faces
    /// they leave on one plane meeting edge to edge made one (`solid::grown`: a face's pieces
    /// around a boss's foot, glued to the body as one).
    Glued(Vec<Node>),
    /// A region set's pieces (`solid::lowering`, #194).
    Lowered(Lowered),
    /// A face family's walls (`solid::family`, #243 L2).
    Family(Family),
    /// A profile carried rigidly over an interval of a constant twist (`solid::carried`, #846): the
    /// profile moved by the row-major 3x4 `start` (the pose where the interval begins), then carried
    /// by `carry` from there to where it ends — a screw, a turn (a screw of no advance) or a slide.
    Carried { profile: Section,start: [f64;12],carry: crate::geom::Carry },
    /// The convex hull of `points` (`build::hull`), a plane face for each facet, every face called
    /// `face`: a join of sets read as the hull of finitely many points (`solid::joined`).
    Hull { points: Vec<V>,face: String },
    /// **A half-space bounded by the material it is kept with** (#953): the points behind the plane
    /// through `origin` whose unit normal `keep` points into them, as the block standing on that
    /// plane over the box of the material `uses` (built before it) — wide and deep enough to hold
    /// all of it, so nothing but the plane reaches what it is kept in common with.  Its every face
    /// called `face`.
    Half { origin: V,keep: V,uses: Vec<Use>,face: String },
    /// **A set with no end of its own, bounded by the material it is kept with** (#1870): `set` as
    /// far as the box of the material `uses` (built before it) and past it, so that nothing but the
    /// set's own surface reaches what it is kept in common with.  Its every face called `face`.
    Endless { set: Endless,uses: Vec<Use>,face: String },
    /// **Sheets and faces sewn into the solid they enclose** (#953): each piece a planar face of
    /// a profile or a B-spline net, named, joined where their boundaries are one curve to `tol`
    /// (`sew::sewn`) — a closed shell of panels and the faces that close it.
    Sewn { pieces: Vec<SewnPiece>,tol: f64 },
    /// **A body offset by the kernel's own offsets** (`offset`): the node `body`, built in place,
    /// grown or hollowed as `by` says, its round joins the distance set's, its faces called as
    /// `names` says.
    Offset { body: Box<Node>,by: Offset,names: Names },
    /// **A B-rep given whole** (#993 stage 2): one a file gave (`step_read`), handed through
    /// untouched — its faces in their order, each on its own surface, its tolerances as measured.
    /// A B-rep in hand enters a solid graph so too (`graph::Solid::leaf`, #1068 G3).
    Given(Given),
    /// **A tool swept** (#1068 G1): the closed solid the node `tool` fills under `path` over `roll`
    /// (`graph::sweep`, the front door), built whole by the door or, asked for a part of itself,
    /// by a rule (`recipe::plan`): a body cutting it is the sweep then the Boolean, or what a rule
    /// answers in its place, the same set of points.
    Swept(Swept),
}

/// What an `Endless` node bounds (millimetres, each direction a unit vector).
#[derive(Clone,Copy,Debug)]
pub enum Endless {
    /// The points within `radius` of the line through `origin` along `axis`.
    Cylinder { origin: V,axis: V,radius: f64 },
    /// The points whose way from `apex` leans at most `half` (radians, less than a right angle)
    /// off `axis`.
    Cone { apex: V,axis: V,half: f64 },
    /// The points within `by` (> 0) of that cone (#1896): the cone whose apex stands `by / sin half`
    /// further back, rounded there by the ball of `by` about `apex`, which it touches all along the
    /// circle `by sin half` behind `apex`.
    ConeGrown { apex: V,axis: V,half: f64,by: f64 },
    /// All of space: what a region kept within nothing is taken away from.
    Space,
}

/// What an `Offset` node makes of its body.
#[derive(Clone,Debug)]
pub enum Offset {
    /// Every point within `d` (> 0, millimetres) of it (`offset::grown`).
    Grown { d: f64 },
    /// Its hollow within a wall `t` (> 0, millimetres) thick, open at the faces through the
    /// points `open` (`offset::hollow`, `query::faces_through`): with none, the body shrunk by
    /// `t`.
    Hollow { t: f64,open: Vec<V> },
}

/// What an `Offset` node's faces are called.
#[derive(Clone,Debug)]
pub enum Names {
    /// Every face this.
    Every(String),
    /// Each face what the face it was moved from is called (its own half, `FaceOrigin::own`),
    /// and a join's face — a tube about an edge, a ball about a corner — `joins`.
    ByFace { joins: String },
}

impl Node {
    /// **The node with every node it reads renamed by `f`** (#1068 G5): what a node is made of read
    /// apart from the ids one recipe gives its nodes — `plan::identities` renames each by its own
    /// identity, so two recipes writing the same solid write the same node.
    pub fn relabeled(&self,f: &dyn Fn(i64) -> i64) -> Node {
        let all = |v: &[i64]| -> Vec<i64> { v.iter().map(|&x| f(x)).collect() };
        let ended = |v: &[Use]| -> Vec<Use> { v.iter().map(|u| Use {sources:all(&u.sources),..u.clone()}).collect() };
        let body = |b: &Body| Body {stock:f(b.stock),on:all(&b.on),cut:all(&b.cut),bound:all(&b.bound),on_late:all(&b.on_late),
            cut_late:all(&b.cut_late),steps:b.steps.iter().map(|(&k,v)| (f(k),v.clone())).collect(),taken_out:b.taken_out.clone(),floor:b.floor};
        match self {
            Node::Placed {source,matrix} => Node::Placed {source:f(*source),matrix:*matrix},
            Node::Through {profile,uses} => Node::Through {profile:profile.clone(),uses:ended(uses)},
            Node::Body(b) => Node::Body(body(b)),
            Node::Region(kept) => Node::Region(kept.iter().map(|k| Kept {node:k.node.relabeled(f),..k.clone()}).collect()),
            Node::Grown {body,pieces} => Node::Grown {body:f(*body),pieces:pieces.iter().map(|p| p.relabeled(f)).collect()},
            Node::Glued(pieces) => Node::Glued(pieces.iter().map(|p| p.relabeled(f)).collect()),
            Node::Lowered(l) => Node::Lowered(Lowered {stratum:l.stratum.as_ref().map(body),..l.clone()}),
            Node::Half {origin,keep,uses,face} => Node::Half {origin:*origin,keep:*keep,uses:ended(uses),face:face.clone()},
            Node::Endless {set,uses,face} => Node::Endless {set:*set,uses:ended(uses),face:face.clone()},
            Node::Swept(s) => Node::Swept(Swept {tool:f(s.tool),..s.clone()}),
            Node::Offset {body,by,names} => Node::Offset {body:Box::new(body.relabeled(f)),by:by.clone(),names:names.clone()},
            Node::Prism {..} | Node::Revolve {..} | Node::Canal {..} | Node::Family(_) | Node::Carried {..} | Node::Hull {..}
            | Node::Sewn {..} | Node::Given(_) => self.clone(),
        }
    }
}

/// A `Swept` node: the tool's node, the trajectory it is carried along (millimetres, unpaced) and
/// the stretch of it the roll runs over; how finely the tool is meshed for membership (mm; none
/// for the door's own bar, `door::bar`) and the tolerance the sweep is built to (mm).
#[derive(Clone,Debug)]
pub struct Swept { pub tool: i64,pub path: crate::trajectory::Trajectory,pub roll: [f64;2],pub bar: Option<f64>,pub tol: f64 }

/// A `Given` node's B-rep as it was read (millimetres, about the file's origin), a digest of what
/// it was read from, and `by`, the motion that stands it where the recipe has it (millimetres;
/// none where it stands as read): the frame it is placed in, and the other origin a recipe is
/// written about.  The B-rep is shared, copied once, where the build makes it.  Its `Debug` is the
/// digest, its size and that motion, since a read B-rep may be megabytes and a node's `Debug` is
/// read where nodes are told apart.
#[derive(Clone)]
pub struct Given { pub brep: std::sync::Arc<crate::topo::Brep>,pub digest: u64,pub by: crate::geom::Rigid }

impl Given {
    /// `brep` given where it stands, known by its digest (`plan::digest`).
    pub fn of(brep: std::sync::Arc<crate::topo::Brep>) -> Given {
        Given {digest:super::plan::digest(&brep),brep,by:crate::geom::Rigid::identity()}
    }
}

impl std::fmt::Debug for Given {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f,"Given {{ digest: {:016x}, faces: {}",self.digest,self.brep.faces().len())?;
        if self.by != crate::geom::Rigid::identity() { write!(f,", by: {:?}",self.by)?; }
        write!(f," }}")
    }
}

/// One piece of a `Sewn` node: a planar face of a profile, or a sheet of a B-spline net — each
/// named, every face it makes called so.
#[derive(Clone,Debug)]
pub enum SewnPiece {
    Face { profile: Section,face: String },
    Net { net: crate::nurbs::Net,face: String },
}

/// A body: the stock, plus what is `on` it, less what `cut`s it, within what `bound`s it; then what
/// reads the faces that makes: the rounds taken out of it (`taken_out`), then fills (`on_late`) then
/// cuts (`cut_late`) — empty where it has none.
#[derive(Clone,Debug,Default)]
pub struct Body { pub stock: i64,pub on: Vec<i64>,pub cut: Vec<i64>,pub bound: Vec<i64>,
    pub on_late: Vec<i64>,pub cut_late: Vec<i64>,
    /// **The rounds taken out of it** (#993, `taken_out`): a point well inside each such face of the
    /// body its stock, unions, cuts and commons make (`query::faces_through`), the faces round them
    /// run on over the holes they leave.
    pub taken_out: Vec<V>,
    /// The step each operand adds to its faces' routes through this body, by the operand's id
    /// (#760: its path as the body's scope writes it, `hub.body`); an operand it does not list
    /// adds its name whole.
    pub steps: std::collections::BTreeMap<i64,String>,
    /// The least tolerance its Booleans are made to (mm), beside the build's floor: a Boolean a
    /// writer asked at a tolerance of its own (`graph::Solid::combined`); nothing for a drawing's.
    pub floor: f64 }

/// A piece of a `Region`: a primitive, whether the region keeps within it (else outside it), and
/// what every face it gives the region is called, where they are called one thing (a half-space's
/// block, whose plane is a prism's cap and no edge's side).
#[derive(Clone,Debug)]
pub struct Kept { pub node: Node,pub keep: bool,pub face: Option<String> }

/// A `Lowered` node: its runs and rings, the corners' balls, the rolled runs, and which pieces
/// meet at a shared section (`joins`, indices into the pieces then the corners then the rolled).
/// `stratum` is the body a rolled run is rolled against, where there is one.
#[derive(Clone,Debug)]
pub struct Lowered { pub pieces: Vec<Run>,pub corners: Vec<Corner>,pub rolled: Vec<Rolled>,pub joins: Vec<[usize;2]>,
    /// For each join, how far apart the two sections it glues stand: at a seam where two faces meet
    /// tangent to the body's reading of tangent, its pieces' caps not one to a billionth (#962);
    /// else nothing.
    pub gaps: Vec<f64>,
    pub stratum: Option<Body>,pub beyond: Vec<crate::spill::Beyond> }

/// A lowered run or ring: a prism or a revolution, cut off at a slant behind each `within` plane
/// (through its `at`, its `normal` away from the run), and kept within or outside each solid a
/// curved face it ends on bounds (`kept`: that face's surface, and whether inside).
#[derive(Clone,Debug)]
pub struct Run { pub node: Node,pub within: Vec<(V,V)>,pub kept: Vec<(Surface,bool)> }

/// A corner's ball: of `radius` about `centre`, its patch at `vertex` between three faces — none
/// given where one is a sheet no closed form is of: read off the stratum there (`fillet::corner_at`).
#[derive(Clone,Debug)]
pub struct Corner { pub vertex: V,pub centre: V,pub radius: f64,pub faces: Vec<Surface> }

/// A ball rolled along a traced run from `at`, of `radius` — or, where `flat` gives its legs and a
/// point it lies `on`, a chamfer's flat cut along it — cut at each section of `cuts` (a point, the
/// section's normal, its reach), and kept within or outside each of `kept` (a seam's normal surface
/// a piece beyond takes the rest past, #422: a plane's half-space, a curved face's solid); a ball
/// rolled with the stretch between the planes of `wedge` cut away (each a point and its normal
/// into the stretch), a piece beyond taking it; or (`beside`) where the ball stands still,
/// the part of its piece past that end of its run, a run going on from there holding it
/// (`fillet::roll_beside`, #962); or (`whole`) the run's stretch of the whole smooth crease its
/// ball rolls along (#1154 item 2).
#[derive(Clone,Debug)]
pub struct Rolled { pub at: V,pub radius: f64,pub flat: Option<([f64;2],V)>,pub cuts: Vec<(V,V,f64)>,
    pub kept: Vec<(Surface,bool)>,pub wedge: Vec<(V,V)>,pub beside: bool,pub whole: Option<Whole> }

/// **A run's stretch of the whole smooth crease its ball rolls along** (#1154 item 2): round its
/// loop, or on to where a face cuts it off (`fillet::rolls_on`), the ball rolled along all of it
/// in one piece, and of that piece what lies `within` the box its run's edges stand in, grown by
/// the piece's reach and the ball (no other stretch of a loop coming back past its planes), cut
/// at `cuts` (a point, the section's normal toward the run, its reach) where the run ends but the
/// crease goes on; the node's own `cuts` after (a corner's cell at an end taking the rest).
#[derive(Clone,Debug)]
pub struct Whole { pub within: [V;2],pub cuts: Vec<(V,V,f64)> }

/// The identity, row-major 3x4: a `placed` node's matrix leaving its source where it stands.
pub(crate) const UNMOVED: [f64;12] = [1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.];

impl Node {
    /// The node standing for the solid built as `source`, unmoved: `placed` by the identity.
    pub fn unmoved(source: i64) -> Node { Node::Placed {source,matrix:UNMOVED} }

    /// The node's kind, a noun for what a message says of it.
    pub fn kind(&self) -> &'static str {
        match self {
            Node::Prism {..} => "prism",Node::Revolve {..} => "revolve",
            Node::Placed {..} => "placed",Node::Through {..} => "through",Node::Body(_) => "body",
            Node::Canal {..} => "canal",Node::Region(_) => "region",Node::Grown {..} => "grown",Node::Glued(_) => "glued",
            Node::Lowered(_) => "lowered",
            Node::Family(_) => "family",Node::Carried {..} => "carried",Node::Hull {..} => "hull",
            Node::Half {..} => "half",Node::Endless {..} => "endless",Node::Sewn {..} => "sewn",Node::Given(_) => "given",Node::Swept(_) => "swept",
            Node::Offset {..} => "offset",
        }
    }
}

impl Body {
    /// Each set after the stock, in the order the body applies them, by its key.
    pub fn sets(&self) -> [(&'static str,&[i64]);5] {
        [("on",&self.on),("cut",&self.cut),("bound",&self.bound),("on_late",&self.on_late),("cut_late",&self.cut_late)]
    }
    /// Whether its written terms are the whole of it: nothing reads the faces they make.
    pub fn is_written(&self) -> bool { self.on_late.is_empty() && self.cut_late.is_empty() && self.taken_out.is_empty() }
}
