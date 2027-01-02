//! The CAD recipe (`solid::cad::recipe`) built by this kernel: the same millimetre-valued DAG the
//! native host is handed, node by node, so the two kernels can be held to each other.  It is
//! handed over as typed values (`Recipe`, `Node`), never as text.
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::boolean::{combined,Op};
use super::build::{cut_before,drafted,kept,kept_by_solid,prism,revolve,Profile};
use super::geom::{through_span,tolerance,tolerance_over,widen,Rigid,V,EMPTY};
use super::topo::{Brep,EdgeId,FaceOrigin};
use super::{KernelError,Kind};
use std::collections::BTreeMap;
use crate::tolerant::Tol;

/// A node built, or why not.
type Built = Result<Brep,KernelError>;

mod node;
pub mod plan;
mod sectioned;
mod together;
pub use node::{Body,Corner,Endless,Given,Kept,Lowered,Named,Names,Node,Offset,Recipe,Rolled,Run,SewnPiece,Swept,Use,Whole};
// a profile as written and a face family's walls are what `build` takes and makes (#1079): the
// recipe names them as it always did
pub use crate::build::written::{Edge,Section,Stroke,Writer};
pub use crate::build::family::{Family,FamilyWall,Link,Spine};
pub(crate) use crate::build::family::walls;

/// One node of a recipe built from the nodes before it; `Err` names what this kernel does not
/// build yet.
pub fn node(n: &Node,built: &BTreeMap<i64,Brep>) -> Result<Brep,KernelError> { node_named(n,built,&BTreeMap::new(),0.) }

/// `node`, naming each operand in what it says, its Booleans' tolerance never under `floor` (mm):
/// the rounding a recipe read off coordinates far from its origin carries (a part solved at 1e9 mm
/// is placed to 1e-7 mm, wherever it is built about).
pub fn node_named(n: &Node,built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64) -> Result<Brep,KernelError> {
    Ok(n.built(built,built_names,floor)?)
}

/// **A body's written terms built** (#996): its stock, plus everything on it, minus everything
/// that cuts it, within everything that bounds it — the stratum its late terms (a round's fills
/// and cuts) and a lowered region's rolled runs read (#183 F6) — with what its last Boolean knows
/// of its faces (`boolean::Known`), so the late terms go on from it as they would have.
#[derive(Clone,Debug)]
pub struct Stratum { solid: Brep,known: Option<super::boolean::Known> }

/// **A stratum one build made, offered to another** (#996): the stratum, and what it is made of —
/// the identities of its body's written terms and the floor its Booleans were made to
/// (`StratumKey`), read off the recipe, never off the B-reps it was made from (#1068 G5).
#[derive(Clone,Debug)]
pub struct Offered { stratum: std::sync::Arc<Stratum>,key: StratumKey }

/// A `fmt::Write` that hashes what is written to it, so a value's `Debug` text is digested as it is
/// written and never held.
pub(crate) struct Hashing<'h>(pub(crate) &'h mut std::collections::hash_map::DefaultHasher);

impl std::fmt::Write for Hashing<'_> {
    fn write_str(&mut self,s: &str) -> std::fmt::Result {
        std::hash::Hasher::write(self.0,s.as_bytes());
        Ok(())
    }
}

/// **Each node's identity: what it is made of** (#1068 G5), by its id: a digest of its name and of
/// the node itself (its `Debug` text, which writes each number so it reads back exactly; a given
/// B-rep by its digest, `Given::digest`), every node it reads renamed by that node's identity
/// (`Node::relabeled`) — so two nodes, in one recipe or in two, written alike of nodes alike are
/// one node, whatever ids the recipes give them. SipHash under fixed keys: the same identity on
/// every run and every core. A node read before it is written is read by its id.
pub fn identities(recipe: &Recipe) -> BTreeMap<i64,u64> {
    use std::fmt::Write;
    use std::hash::{Hash,Hasher};
    let mut ids: BTreeMap<i64,u64> = BTreeMap::new();
    for n in &recipe.nodes {
        let node = n.node.relabeled(&|x| ids.get(&x).map_or(x,|&i| i as i64));
        let mut h = std::collections::hash_map::DefaultHasher::new();
        n.name.hash(&mut h);
        let _ = write!(Hashing(&mut h),"{node:?}");
        ids.insert(n.id,h.finish());
    }
    ids
}

/// **A stratum another build made, known for this one's** (#996): `offered`, the written terms of a
/// body another build made (a round's reading of the body, `solid::faces`), left in `strata` for
/// body `n` built to `floor`, where it is that body's — its terms the same nodes by identity, to
/// the same floor — so the body's late terms go on from it rather than make it again.  Whether it
/// was.
pub fn known_stratum(strata: &mut Strata,n: &Body,floor: f64,offered: &Offered) -> bool {
    let key = strata.key(n,floor);
    if offered.key != key { return false }
    strata.insert(key,offered.stratum.clone());
    true
}

/// Body `n`'s written terms as `strata` holds them, built to `floor`, offered to another build
/// (`known_stratum`).
pub fn offered(strata: &Strata,n: &Body,floor: f64) -> Option<Offered> {
    let key = strata.key(n,floor);
    let stratum = strata.get(&key)?;
    Some(Offered {stratum,key})
}

/// What a body's stratum is made of: a digest of the identities of its written terms in the order
/// the body takes them, each set apart (`identities`), and the floor its Booleans were made to —
/// so one stratum, however many bodies or builds write its terms (#1068 G5).
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub struct StratumKey { made_of: u64,floor: u64 }

impl StratumKey {
    /// Body `n`'s, built to `floor` (mm), each node it reads by `identity`.
    pub(crate) fn of(n: &Body,floor: f64,identity: &dyn Fn(i64) -> u64) -> StratumKey {
        use std::hash::{Hash,Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for (k,set) in [std::slice::from_ref(&n.stock),&n.on[..],&n.cut[..],&n.bound[..]].into_iter().enumerate() {
            (k,set.len()).hash(&mut h);
            for &x in set { identity(x).hash(&mut h) }
        }
        StratumKey {made_of:h.finish(),floor:floor.to_bits()}
    }
}

/// **The strata one build has made** (#996), by what each is made of (`StratumKey`), and the
/// identities of the recipe's nodes they are read by (`identities`): a body's written terms are
/// built once for the build, however many of its rounds roll a ball against them and whether its
/// own late terms go on from them — not once a round and once more for the body.  Only a body with
/// late terms, a lowered region's stratum, or one a build is asked to offer (`written`) is kept.
#[derive(Clone,Debug,Default)]
pub struct Strata { by: BTreeMap<StratumKey,std::sync::Arc<Stratum>>,ids: BTreeMap<i64,u64> }

impl Strata {
    /// None made, each node read by its id alone (one recipe's).
    pub(crate) fn new() -> Strata { Strata::default() }
    /// None made, each node of `recipe` read by its identity (`identities`).
    pub fn of(recipe: &Recipe) -> Strata { Strata::by(identities(recipe)) }
    /// None made, each node read by `ids` (`identities`).
    pub(crate) fn by(ids: BTreeMap<i64,u64>) -> Strata { Strata {by:BTreeMap::new(),ids} }
    /// Node `id`'s identity: as `identities` read it, else its id.
    pub(crate) fn identity(&self,id: i64) -> u64 { self.ids.get(&id).copied().unwrap_or(id as u64) }
    /// What body `n`'s stratum built to `floor` is made of.
    pub fn key(&self,n: &Body,floor: f64) -> StratumKey { StratumKey::of(n,floor,&|x| self.identity(x)) }
    /// The stratum made of `key`, where this build has made it.
    pub(crate) fn get(&self,key: &StratumKey) -> Option<std::sync::Arc<Stratum>> { self.by.get(key).cloned() }
    fn insert(&mut self,key: StratumKey,s: std::sync::Arc<Stratum>) { self.by.insert(key,s); }
    /// Whether this build has made body `n`'s stratum to `floor` (none read where none is made).
    fn holds(&self,n: &Body,floor: f64) -> bool { !self.by.is_empty() && self.by.contains_key(&self.key(n,floor)) }
}

impl Node {
    /// The node built from the nodes before it (`built`, named by `built_names` in what it says),
    /// its Booleans' tolerance never under `floor` (mm) (`node_named`).
    pub fn built(&self,built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64) -> Built {
        self.built_among(built,built_names,floor,&mut Strata::new())
    }

    /// `built`, a body's written terms read from `strata` where that build has made them, and
    /// left there where this one makes them: every node of one build handed the same `strata`.
    pub fn built_among(&self,built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64,
                       strata: &mut Strata) -> Built {
        match self {
            Node::Prism {profile,from,to,draft} => Ok(drafted(&Profile::of(profile)?,*from,*to,draft.unwrap_or(0.))?),
            Node::Revolve {profile,origin,axis,angle} => Ok(revolve(&Profile::of(profile)?,*origin,*axis,*angle)?),
            // the hull of points, each face called what the set it was read from is
            Node::Hull {points,face} => {
                let mut b = crate::build::hull(points)?;
                b.rename_faces(|_,n| *n = FaceOrigin::face(face.clone()));
                Ok(b)
            }
            Node::Half {origin,keep,uses,face} => half_node(*origin,*keep,uses,face,built),
            Node::Endless {set,uses,face} => endless_node(set,uses,face,built),
            Node::Sewn {pieces,tol} => sewn_node(pieces,*tol),
            Node::Placed {source,matrix} => {
                let source = built.get(source).ok_or_else(|| KernelError::failed("recipe: `source` not built before its user"))?;
                if *matrix == node::UNMOVED { return Ok(source.clone()) }
                source.placed(&Rigid::from_rows(matrix))
            }
            Node::Through {profile,uses} => through_node(profile,uses,built),
            Node::Body(b) => body(b,built,built_names,floor,strata),
            // a ball swept (`solid::canal`, #238): the tube about its centre's path, a screw's or
            // one no closed form carries (#684 D), its disc a face family's wall
            Node::Canal {centre,radius,spine,face} => match spine {
                Spine::Screw {origin,axis,angle,advance} =>
                    Ok(super::build::canal(*centre,*radius,*origin,*axis,*angle,*advance,face)?),
                Spine::Chain(links) => super::build::canal_along(*centre,*radius,links,face),
                // (a path that closes on itself has no end to cap)
                Spine::Tube(f) if f.closes() => Ok(super::build::named(super::build::family::family_solid(f,true)?,face.as_str())),
                Spine::Tube(f) => Ok(super::build::capped(family_node(f)?,&f.loops,*radius,face)?),
            },
            Node::Region(pieces) => region_node(pieces,built,built_names,floor),
            Node::Grown {body,pieces} => grown_node(*body,pieces,built,built_names,floor),
            Node::Glued(pieces) => glued_node(pieces,built,built_names,floor),
            Node::Lowered(l) => lowered_node(l,built,built_names,floor,strata),
            Node::Family(f) => family_node(f),
            Node::Offset {body,by,names} => offset_node(&body.built_among(built,built_names,floor,strata)?,by,names),
            // a B-rep given whole (#993 stage 2): handed through untouched, moved only where the
            // recipe is written about another origin than the file's
            Node::Given(g) if g.by == Rigid::identity() => Ok(crate::topo::Brep::clone(&g.brep)),
            Node::Given(g) => Ok(g.brep.moved(&g.by)),
            // a profile carried over an interval of a constant twist (#846), from where it begins
            Node::Carried {profile,start,carry} =>
                Ok(super::build::carried(&Profile::of(profile)?.moved(&Rigid::from_rows(start)),*carry)?),
            // a tool swept (#1068 G1), whole: the door's own road (`plan::door`)
            Node::Swept(s) => {
                let tool = built.get(&s.tool).ok_or_else(|| KernelError::failed("recipe: a sweep's `tool` not built before it"))?;
                plan::door(tool,s,crate::swept::closed::BUDGET).map_err(KernelError::from)
            }
        }
    }
}

/// An `offset` node's body `b` grown or hollowed by the kernel's own offsets, the joins round
/// (`offset::Join::Round`: the distance set's), each face named as the node says. Made once of a
/// body (`Brep::kept_of`): the solid it is, the gate that solid is held to and each body built on
/// it ask the same.
fn offset_node(b: &Brep,by: &Offset,names: &Names) -> Built {
    b.kept_of(format!("offset|{by:?}|{names:?}"),|| offset_made(b,by,names)).map(|p| (*p).clone())
}

/// `offset_node`'s body, made.
fn offset_made(b: &Brep,by: &Offset,names: &Names) -> Built {
    use super::offset::{grown,hollow,Join};
    let mut out = match by {
        Offset::Grown {d} => grown(b,*d,Join::Round)?,
        Offset::Hollow {t,open} => {
            let open = super::query::faces_through(b,open).map_err(|e| e.saying(|e| format!("recipe: a face left open: {e}")))?;
            hollow(b,&open,*t,Join::Round)?
        }
    };
    out.rename_faces(|_,name| {
        *name = match names {
            Names::Every(n) => FaceOrigin::face(n.clone()),
            Names::ByFace {joins} if name.is_empty() => FaceOrigin::face(joins.clone()),
            Names::ByFace {..} => FaceOrigin::face(name.own().to_string()),
        };
    });
    Ok(out)
}

/// The box about the sources of `u`, where they stand, and its reach; a refusal of one not built calls it `what`.
fn sources_box(u: &Use,built: &BTreeMap<i64,Brep>,what: &str) -> Result<super::geom::Box3,KernelError> {
    let mut bounds = u.reach.unwrap_or(EMPTY);
    for s in &u.sources {
        widen(&mut bounds,built.get(s).ok_or_else(|| KernelError::failed(format!("recipe: {what} not built before it")))?.bounds());
    }
    Ok(bounds)
}

/// The box about the material `uses`, each where the node they end has it (`Use::about`).
fn material_box(uses: &[Use],built: &BTreeMap<i64,Brep>,what: &str) -> Result<super::geom::Box3,KernelError> {
    let mut bounds = EMPTY;
    for u in uses {
        let b = sources_box(u,built,what)?;
        if (0..3).all(|k| b.0[k] <= b.1[k]) { widen(&mut bounds,u.about(b)); }
    }
    Ok(bounds)
}

/// A `half` node (#953): the block behind the plane through `origin` (`keep` its unit normal
/// into the half-space) standing on it over the box of the material `uses` — reaching past that box's
/// farthest corner across the plane and along `keep`, so its only face the box's material can
/// meet is the plane's.  Every face called `face`.
fn half_node(origin: V,keep: V,uses: &[Use],face: &str,built: &BTreeMap<i64,Brep>) -> Built {
    use crate::util::space::{add,dot,norm,scale,sub};
    let bounds = material_box(uses,built,"a half-space's material")?;
    if (0..3).any(|k| !(bounds.0[k] <= bounds.1[k])) {
        return Err(KernelError::failed("recipe: a half-space kept with no material"));
    }
    let len = norm(keep);
    if !(len > 0.) { return Err(KernelError::failed("recipe: a half-space of no direction")) }
    let keep = scale(keep,1./len);
    let middle: V = std::array::from_fn(|k| (bounds.0[k]+bounds.1[k])/2.);
    let h = 0.5*norm(sub(bounds.1,bounds.0)).max(f64::MIN_POSITIVE);
    // the middle's foot on the plane, and a reach past every corner of the box from it
    let foot = add(middle,scale(keep,-dot(sub(middle,origin),keep)));
    let reach = 2.*(h+norm(sub(middle,foot)));
    let p = super::build::square(foot,keep,reach);
    let names = vec![vec![face.to_string();p.loops[0].len()]];
    let mut b = prism(&Profile {names,..p},0.,reach)?;
    b.rename_faces(|_,n| *n = FaceOrigin::face(face));
    Ok(b)
}

/// An `endless` node (#1870): `set` reaching past every corner of the box of the material `uses`, the
/// block standing for all of space short of where a cylinder or a cone is ended, so no two ends
/// are flush.  A cone whose apex the whole box is behind is a short one at that apex, clear of it.
/// A cone grown is one section turned once, its ball's arc running on into its generator where they
/// touch (#1896): no two solids tangent to each other are joined.
fn endless_node(set: &Endless,uses: &[Use],face: &str,built: &BTreeMap<i64,Brep>) -> Built {
    use crate::util::space::{add,dot,norm,scale,sub};
    let bounds = material_box(uses,built,"a set's material")?;
    if (0..3).any(|k| !(bounds.0[k] <= bounds.1[k])) {
        return Err(KernelError::failed("recipe: a set with no end kept with no material"));
    }
    let middle: V = std::array::from_fn(|k| (bounds.0[k]+bounds.1[k])/2.);
    let h = 0.5*norm(sub(bounds.1,bounds.0)).max(f64::MIN_POSITIVE);
    let unit = |d: V| {
        let len = norm(d);
        if len > 0. { Ok(scale(d,1./len)) } else { Err(KernelError::failed("recipe: a set about no direction")) }
    };
    let mut b = match *set {
        Endless::Cylinder {origin,axis,radius} => {
            let d = unit(axis)?;
            let foot = add(origin,scale(d,dot(sub(middle,origin),d)));
            prism(&super::build::disc(foot,d,radius),-3.*h,3.*h)?
        }
        Endless::Cone {apex,axis,half} => endless_cone(apex,unit(axis)?,half,None,middle,h)?,
        Endless::ConeGrown {apex,axis,half,by} => endless_cone(apex,unit(axis)?,half,Some(by),middle,h)?,
        Endless::Space => {
            let up = [0.,0.,1.];
            prism(&super::build::square(middle,up,2.*h),-2.*h,2.*h)?
        }
    };
    b.rename_faces(|_,n| *n = FaceOrigin::face(face));
    Ok(b)
}

/// The cone opening `half` off the unit `d` from `apex`, `grown` by a length where it is, past the box
/// about `middle` whose corners stand `h` from it: its section in a meridian turned once.
fn endless_cone(apex: V,d: V,half: f64,grown: Option<f64>,middle: V,h: f64) -> Built {
    use crate::util::space::{add,dot,scale,sub};
    use super::build::ProfileEdge;
    if !(half > 0. && half < std::f64::consts::FRAC_PI_2) {
        return Err(KernelError::failed("recipe: a cone no narrower than square"));
    }
    if grown.is_some_and(|by| !(by > 0. && by.is_finite())) {
        return Err(KernelError::failed("recipe: a cone grown by no length"));
    }
    let f = super::geom::Frame::about(apex,d);
    let at = |rho: f64,z: f64| add(apex,add(scale(f.x,rho),scale(d,z)));
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let reach = dot(sub(middle,apex),d).max(0.)+3.*h;
    let (sin,cos) = (half.dsin(),half.dcos());
    // where the generator begins, and what leads to it from the axis: the apex, or the ball's arc
    // from its pole to where it touches the generator
    let by = grown.unwrap_or(0.);
    let (start,tip) = (at(by*cos,-by*sin),at(0.,reach));
    let rim = at(by*cos+(reach+by*sin)*half.dtan(),reach);
    let mut edges = vec![line(start,rim),line(rim,tip),line(tip,at(0.,-by))];
    if by > 0. {
        let frame = super::geom::Frame::new(apex,scale(f.y,-1.),scale(d,-1.));
        edges.push(ProfileEdge::Arc {frame,r:by,span:Some([0.,std::f64::consts::FRAC_PI_2-half])});
    }
    Ok(revolve(&Profile {origin:apex,normal:f.y,loops:vec![edges],names:Vec::new()},apex,d,std::f64::consts::TAU)?)
}

/// A `sewn` node (#953): each piece made — a profile's planar face, a net's sheet — its faces
/// named, and all sewn into the solid they enclose to `tol` (`sew::sewn`): refused where they do
/// not close (`Kind::Open`, the edge bounding one face said by the kernel).
fn sewn_node(pieces: &[SewnPiece],tol: f64) -> Built {
    let mut made = Vec::with_capacity(pieces.len());
    for p in pieces {
        let (mut b,face) = match p {
            SewnPiece::Face {profile,face} => (super::build::face(&Profile::of(profile)?)?,face),
            SewnPiece::Net {net,face} => (super::build::sheet(net.clone())?,face),
        };
        b.rename_faces(|_,n| *n = FaceOrigin::face(face.clone()));
        made.push(b);
    }
    super::sew::sewn(&made,tol)
}

/// A `family` node: each wall's sheet over the pieces of its interval, the solid they bound.
fn family_node(f: &Family) -> Built { Ok(super::build::family::family(&walls(f)?,f.vanish,f.carry)?) }

/// A `through` node: a prism spanning its sources' material along the profile's normal (their
/// `bounds` enclose it, issue #59), padded as the native host pads it.
fn through_node(profile: &Section,uses: &[Use],built: &BTreeMap<i64,Brep>) -> Built {
    let profile = Profile::of(profile)?;
    let mut spans = Vec::with_capacity(uses.len());
    for u in uses {
        let bounds = sources_box(u,built,"a `through` source")?;
        let (o,n) = u.frame(profile.origin,profile.normal);
        spans.push((o,crate::util::space::scale(n,1./crate::util::space::norm(n)),bounds));
    }
    let (from,to) = through_span(spans).ok_or_else(|| KernelError::failed("recipe: a `through` prism applied to no material"))?;
    Ok(prism(&profile,from,to)?)
}

/// A `region` node, a region in general position (`solid::bounded`, #238): the common of the
/// primitives it keeps within, less those it keeps outside, each bounded past its material.
fn region_node(pieces: &[Kept],built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64) -> Built {
    let mut solid: Option<Brep> = None;
    for piece in pieces {
        let mut b = piece.node.built(built,built_names,floor)?;
        if let Some(face) = &piece.face {
            b.rename_faces(|_,n| *n = FaceOrigin::face(face.clone()));
        }
        solid = Some(match solid {
            None if piece.keep => b,
            None => return Err(KernelError::failed("recipe: a region's first piece is one it keeps within")),
            Some(s) => combined(&s,&b,if piece.keep { Op::Common } else { Op::Cut },floor)?,
        });
    }
    solid.ok_or_else(|| KernelError::failed("recipe: a region of no pieces"))
}

/// A `grown` node: the node `body`, each piece glued to it where they share a
/// face (`boolean::glued`, nothing intersected) — a face's prism on the face, an edge's wedge
/// between two prisms, a corner's sector between wedges — in turn until every piece is, and the
/// edges and vertices the glued faces took with them dropped.
fn grown_node(body: i64,pieces: &[Node],built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64) -> Built {
    let mut solid = built.get(&body).ok_or_else(|| KernelError::failed("recipe: a grown node's `body` not built before it"))?.clone();
    let mut left = pieces.iter().map(|p| p.built(built,built_names,floor)).collect::<Result<Vec<_>,_>>()?;
    let tol = 8.*tolerance_over(solid.size(),floor);
    while !left.is_empty() {
        let before = left.len();
        let mut k = 0;
        while k < left.len() {
            match super::boolean::glued(&solid,&left[k],tol) {
                Some(b) => { solid = b; left.remove(k); }
                None => k += 1,
            }
        }
        if left.len() == before { return Err(KernelError::failed("recipe: a grown body's piece shares no face with the rest")) }
    }
    let solid = solid.compacted();
    solid.check(tol)?;
    Ok(solid)
}

/// A `glued` node: its first piece, each other glued to it where they share a
/// face (`boolean::glued`) in turn until every piece is, then the faces they leave on one plane
/// meeting edge to edge made one (`boolean::planes_joined`) — the feet of a face's pieces, one
/// face as the body's own is.
fn glued_node(pieces: &[Node],built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64) -> Built {
    let mut left = pieces.iter().map(|p| p.built(built,built_names,floor)).collect::<Result<Vec<_>,_>>()?;
    if left.is_empty() { return Err(KernelError::failed("recipe: a glued node of no pieces")) }
    let mut solid = left.remove(0);
    let tol = 8.*tolerance_over(solid.size(),floor);
    while !left.is_empty() {
        let before = left.len();
        let mut k = 0;
        while k < left.len() {
            match super::boolean::glued(&solid,&left[k],tol) {
                Some(b) => { solid = b; left.remove(k); }
                None => k += 1,
            }
        }
        if left.len() == before { return Err(KernelError::failed("recipe: a glued piece shares no face with the rest")) }
    }
    let solid = super::boolean::planes_joined(&solid,Tol::new(tol))?.compacted();
    solid.check(tol)?;
    Ok(solid)
}

/// A `lowered` node, a region set's pieces (`solid::lowering`, #194): each run a prism or a
/// revolution, each corner the ball's patch built where it stands, each rolled run the ball rolled
/// along it; those joined (a run ending in the section a corner's cell begins in, meeting nowhere
/// else) glued there, never intersected; the chains unioned (`chained`).
fn lowered_node(n: &Lowered,built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64,
                strata: &mut Strata) -> Built {
    let mut pieces = n.pieces.iter().map(|piece| lowered_run(piece,built,built_names,floor)).collect::<Result<Vec<_>,_>>()?;
    let stratum = match &n.stratum {
        Some(s) if !n.rolled.is_empty() || n.corners.iter().any(|c| c.faces.is_empty()) => Some(written(s,built,built_names,floor,strata)?),
        _ => None,
    };
    let stratum = || stratum.as_ref().map(|s| &s.solid).ok_or_else(|| KernelError::failed("recipe: no `stratum`"));
    for c in &n.corners {
        let (vertex,centre,radius) = (c.vertex,c.centre,c.radius);
        // (a face no closed form is of: the corner read off the body the runs are rolled along)
        if c.faces.is_empty() {
            let b = stratum()?;
            let corner = || super::fillet::corner_at(b,vertex,radius,tolerance_over(b.size(),floor));
            pieces.push((*b.kept_of(format!("{c:?}|{floor:?}"),|| corner().map(|c| c.piece).map_err(|e| e.saying(|e| format!("a corner: {e}"))))?).clone());
            continue;
        }
        let [a,b,s] = &c.faces[..] else { return Err(KernelError::failed("recipe: a corner stands between three faces")) };
        let tol = tolerance_over(1.+radius+crate::util::space::norm(vertex),floor);
        pieces.push(super::fillet::corner_among(vertex,centre,radius,[a,b,s],tol).map_err(|e| e.saying(|e| format!("a corner: {e}")))?);
    }
    // a ball rolled along a traced run (#194): against the body the region rounds as its terms
    // but the late ones make it (the stratum), each piece the material it adds or takes
    let first_rolled = pieces.len();
    if !n.rolled.is_empty() {
        let stratum = stratum()?;
        let tol = tolerance_over(stratum.size(),floor);
        for k in &n.rolled {
            pieces.push(rolled_run(k,stratum,tol,floor)?);
        }
    }
    // a ring's section beyond a seam's normal surface (#422), fitted: glued to its ring as a rolled
    // piece is to a corner's cell (a chamfer's on the seam's normal surface, a round's at its ends)
    for b in &n.beyond {
        let tol = tolerance_over(1.+crate::util::space::norm(b.ends[0])+b.section.size(),floor);
        let (mut piece,square) = match b.section {
            super::spill::Across::Round { .. } => super::spill::round_beyond(b,tol)
                .map_err(|e| e.saying(|e| format!("a round beyond a seam: {e}")))?,
            super::spill::Across::Flat { .. } => (super::spill::flat_beyond(b,tol)
                .map_err(|e| e.saying(|e| format!("a flat beyond a seam: {e}")))?,Vec::new()),
        };
        // the whole length of an edge (#962): cut off where its run ends, as the run's own piece is,
        // and square to the edge where it was carried to
        for &(at,normal) in b.run.iter().flatten().chain(&square) {
            piece = kept(&piece,at,normal.map(|x| -x),floor)
                .map_err(|e| e.saying(|e| format!("a piece beyond a seam cut off at its end: {e}")))?;
        }
        pieces.push(piece);
    }
    // (a refusal to join them says first what an author can change, the round and where it is)
    chained(&pieces,&n.joins,&n.gaps,[n.pieces.len(),first_rolled],floor).map_err(|e| match n.rolled.first() {
        Some(k) => {
            let what = if k.flat.is_some() { "the chamfer".to_string() } else { format!("the round of radius {} mm",k.radius) };
            e.saying(|e| format!("{what} near ({:.3}, {:.3}, {:.3}) mm does not join the pieces beside it, not built yet: {e}",
                k.at[0],k.at[1],k.at[2]))
        }
        None => e,
    })
}

/// **The whole creases `nodes`' runs are stretches of rolled along `stratum`, each once**, together,
/// one to a core, and kept in it (`Brep::kept_of`) for the runs to find: built at once, runs of one
/// crease would each roll it.  A crease refused is left to the run that asks it to say.
pub fn creases_rolled(nodes: &[&Node],stratum: &Brep,floor: f64) {
    let tol = tolerance_over(stratum.size(),floor);
    let runs: Vec<&Rolled> = nodes.iter().filter_map(|n| if let Node::Lowered(l) = n { Some(&l.rolled) } else { None })
        .flatten().filter(|k| k.whole.is_some() && k.flat.is_none() && !k.beside).collect();
    let keys = crate::util::par::map(&runs,|k| super::fillet::whole_key(stratum,k.at,k.radius,tol));
    let mut seen = std::collections::BTreeSet::new();
    let each: Vec<&Rolled> = runs.into_iter().zip(keys).filter(|(_,k)| k.as_ref().is_some_and(|k| seen.insert(k.clone())))
        .map(|(r,_)| r).collect();
    crate::util::par::map(&each,|k| drop(super::fillet::roll_whole(stratum,k.at,k.radius,tol)));
}

/// One rolled run of a `lowered` node: the ball rolled along it against the `stratum`, or a
/// chamfer's flat cut along it instead (#218's 6), cut at the section of each corner standing at
/// an end of its run, which takes the rest (#218's 7). Made once of a stratum (`Brep::kept_of`):
/// the gate of the region the run is of and the body it is a term of ask the same piece.
fn rolled_run(k: &Rolled,stratum: &Brep,tol: f64,floor: f64) -> Built {
    stratum.kept_of(format!("{k:?}|{tol:?}|{floor:?}"),|| run_rolled(k,stratum,tol,floor)).map(|p| (*p).clone())
}

/// `rolled_run`'s piece, made.
fn run_rolled(k: &Rolled,stratum: &Brep,tol: f64,floor: f64) -> Built {
    let mut piece = match k.flat {
        // a run's stretch of a flat along a whole fitted sheet (#904)
        Some((legs,on)) if k.whole.is_some() => {
            let along = super::fillet::flat_whole(stratum,k.at,legs,Some(on),tol).map_err(|e| e.saying(|e| format!("a flat along a sheet: {e}")))?;
            stretch(along,k.at,0.,k.whole.as_ref().expect("a stretch"),floor)?
        }
        Some((legs,on)) => super::fillet::flat_along(stratum,k.at,legs,Some(on),tol).map_err(|e| e.saying(|e| format!("a flat along a run: {e}")))?,
        None if k.beside => super::fillet::roll_beside(stratum,k.at,k.radius,tol)
            .map_err(|e| e.saying(|e| format!("a standing ball beside a run: {e}")))?,
        None => match &k.whole {
            // a run's stretch of a whole smooth crease (#1154 item 2)
            Some(w) => {
                // (along a fitted sheet cut into faces, one run to the ball, no crease of several: #904)
                let rolled = if super::fillet::whole_key(stratum,k.at,k.radius,tol).is_some() {
                    super::fillet::roll_whole(stratum,k.at,k.radius,tol)
                } else {
                    super::fillet::roll(stratum,k.at,k.radius,tol).map(std::sync::Arc::new)
                }.map_err(|e| e.saying(|e| format!("a round along a whole smooth crease: {e}")))?;
                let along = super::fillet::Spined {piece:rolled.piece.clone(),spine:rolled.spine.clone(),reach:rolled.reach,trims:rolled.trims.clone()};
                stretch(along,k.at,k.radius,w,floor)?
            }
            None => super::fillet::roll_across(stratum,k.at,k.radius,tol,&k.wedge)
                .map_err(|e| e.saying(|e| format!("a rolled round: {e}")))?.piece,
        },
    };
    // the stretch a piece beyond a seam takes (#422): what lies past both planes of the wedge, cut
    // away — a box about the piece kept past each
    if !k.wedge.is_empty() {
        let (lo,hi) = piece.bounds();
        let (middle,half) = (crate::util::space::lerp(lo,hi,0.5),crate::util::space::distance(lo,hi));
        let mut block = super::build::prism(&super::build::square(crate::util::space::sub(middle,[0.,0.,half]),[0.,0.,1.],half),0.,2.*half)?;
        for &(at,normal) in &k.wedge {
            block = kept(&block,at,normal,floor).map_err(|e| e.saying(|e| format!("a rolled round's wedge: {e}")))?;
        }
        piece = super::boolean::combined(&piece,&block,super::boolean::Op::Cut,floor)
            .map_err(|e| e.saying(|e| format!("a rolled round cut short of a seam: {e}")))?;
    }
    for &(at,normal,reach) in &k.cuts {
        piece = cut_before(&piece,at,normal,reach,floor).map_err(|e| e.saying(|e| format!("a rolled round cut at a corner: {e}")))?;
    }
    // short of a seam's normal surface, a piece beyond taking the rest (#422)
    for (surface,inside) in &k.kept {
        piece = match surface {
            super::geom::Surface::Plane(f) => kept(&piece,f.o,if *inside { f.z.map(|x| -x) } else { f.z },floor),
            _ => kept_by_solid(&piece,surface,*inside,floor),
        }.map_err(|e| e.saying(|e| format!("a flat along a run kept short of a seam: {e}")))?;
    }
    // (a piece along an edge the body it is rolled against has: one of nothing would round nothing, and
    // the body be built as though no round were asked, #1979)
    if piece.faces().is_empty() {
        return Err(KernelError::failed(format!("the body has no edge at [{:.4}, {:.4}, {:.4}] for its run: what is rolled there is cut down \
            to nothing",k.at[0],k.at[1],k.at[2])))
    }
    Ok(piece)
}

/// A run's stretch of the piece `rolled` along its whole smooth crease (#1154 item 2): what lies
/// within the box its edges stand in, grown by how far the piece stands from them (where it is
/// cut at all: a loop comes back past the planes it is cut at, the box keeps its other stretches
/// out), cut at each of `w.cuts`.  At an end of the run a face cuts the crease off at, the box
/// takes in the canal rolled on past it too, its spine from the vertex to its cap: a crease a face
/// cuts off at a few degrees leaves its round standing within the cut millimetres on, and the run
/// cut off there is the run that round is the field's (Benchy's band, the knuckle's run a few
/// hundredths long before a carrier's cylinder cuts it off, the sliver of its round 3 mm on).
fn stretch(rolled: super::fillet::Spined,on: [f64;3],radius: f64,w: &Whole,floor: f64) -> Built {
    let (slices,between) = sliced(&rolled,on,radius,w);
    let mut piece = rolled.piece.clone();
    if let Some(&(a,..)) = w.cuts.first() {
        let grow = 2.*rolled.reach+radius;
        let [mut lo,mut hi] = w.within;
        let spine = super::geom::Curve::BSpline(std::sync::Arc::new(rolled.spine.clone()));
        let [d0,d1] = rolled.spine.domain();
        let near = 1e-9*(1.+lo.iter().chain(&hi).fold(0.,|m: f64,x| m.max(x.abs())));
        for t in &rolled.trims {
            if (0..3).any(|i| t.o[i] < lo[i]-near || t.o[i] > hi[i]+near) { continue }
            // (the spine on past the vertex, away from the run's other end)
            let (uv,ua) = (spine.inverse(t.o),spine.inverse(a));
            let span = if ua < uv { [uv,d1] } else { [d0,uv] };
            for k in 0..=256 {
                let x = spine.point(span[0]+(span[1]-span[0])*k as f64/256.);
                for i in 0..3 { lo[i] = lo[i].min(x[i]); hi[i] = hi[i].max(x[i]) }
            }
        }
        let block = super::build::block(lo.map(|x| x-grow),hi.map(|x| x+grow))?;
        piece = super::boolean::combined(&piece,&block,super::boolean::Op::Common,floor)
            .map_err(|e| e.saying(|e| format!("a round along a whole smooth crease kept to its run: {e}")))?;
    }
    if between {
        let [(o,keep,_),(q,beyond,_)] = w.cuts[..] else { unreachable!("two ends") };
        let far = 2.*rolled.reach+radius+crate::util::space::distance(o,q);
        let rest = super::build::prism(&super::build::square(o,keep,far),-far,0.)
            .and_then(|b| kept(&b,q,beyond.map(|x| -x),floor))
            .and_then(|b| super::boolean::combined(&piece,&b,super::boolean::Op::Cut,floor));
        return rest.map_err(|e| e.saying(|e| format!("a round along a whole smooth crease cut between its run's ends: {e}")))
    }
    for (&(at,normal,reach),&slices) in w.cuts.iter().zip(&slices) {
        let reach = if slices { reach.min(2.*rolled.reach+radius) } else { reach };
        piece = cut_before(&piece,at,normal,reach,floor)
            .map_err(|e| e.saying(|e| format!("a round along a whole smooth crease cut at its run's end: {e}")))?;
    }
    // (cut about its end alone, the crease's other stretch is left past the cut, and one standing in
    // the box beside it — a tooth space's far flank — past none: of the parts, the one the run's own
    // crease runs along)
    if !w.cuts.is_empty() {
        let parts = piece.connected_shells();
        let off = |part: &[super::topo::FaceId]| {
            let of = piece.sub(part);
            let l = super::query::Located::new(&of,super::geom::tolerance(of.size()));
            (0..of.edges().len()).map(|e| l.edge_gap(e as u32,on)).fold(f64::INFINITY,f64::min)
        };
        if let (true,Some((_,part))) = (parts.len() > 1,parts.iter().map(|p| (off(p),p)).min_by(|a,b| a.0.total_cmp(&b.0))) {
            piece = piece.sub(part);
        }
    }
    Ok(piece)
}

/// **Which of `w`'s cuts, each a plane without end, cross the run's stretch somewhere but at the
/// cut's own end**, read along the spine from where it passes `on` to the cut either way: a run
/// most of the way round a loop, the plane square to it at one end passing through it beside the
/// other (a boss's root on a plate, its two faces' runs each half the circle and a hair apart).
/// **And whether the run's two ends stand so near one another that either's cut would take the
/// other's** (a boss's foot reaching just past its plate's edge round, all of its circle but a few
/// degrees on the plate, #948): then what is not the run's is what lies behind both planes at once,
/// the rest of the loop there and nothing of the run.
fn sliced(rolled: &super::fillet::Spined,on: [f64;3],radius: f64,w: &Whole) -> (Vec<bool>,bool) {
    use crate::util::space::{distance,dot,sub};
    const STATIONS: usize = 512;
    let spine = super::geom::Curve::BSpline(std::sync::Arc::new(rolled.spine.clone()));
    let [d0,d1] = rolled.spine.domain();
    let index = |p| (((spine.inverse(p)-d0)/(d1-d0)*STATIONS as f64).round() as usize)%STATIONS;
    let round = distance(spine.point(d0),spine.point(d1)) <= 1e-6*(1.+radius);
    let ends: Vec<usize> = w.cuts.iter().map(|c| index(c.0)).collect();
    let from = index(on);
    let mut run = vec![from];
    let mut of_run = [false;STATIONS];
    of_run[from] = true;
    for step in [1,STATIONS-1] {
        let mut i = from;
        for _ in 0..STATIONS {
            if ends.contains(&i) { break }
            let next = (i+step)%STATIONS;
            // (an open crease's spine ends: no step from its last station to its first, nor back)
            if !round && (i.min(next),i.max(next)) == (0,STATIONS-1) { break }
            i = next;
            of_run[i] = true;
            run.push(i);
        }
    }
    let point = |i: usize| spine.point(d0+(d1-d0)*i as f64/STATIONS as f64);
    let at: Vec<_> = run.into_iter().map(point).collect();
    let near = 2.*rolled.reach+radius;
    let slices: Vec<bool> = w.cuts.iter().map(|&(o,keep,_)| at.iter().any(|&p| distance(p,o) > near && dot(sub(p,o),keep) < 0.)).collect();
    // (either cut's block reaches `near` each way from its end; a station within half a radius of an
    // end's plane beside it is on neither side, the ball's section there leaning off the plane)
    let between = match w.cuts[..] {
        [(o,keep,_),(q,beyond,_)] if round && distance(o,q) <= 3f64.sqrt()*near => {
            let off = |i: usize| { let p = point(i); [(o,keep),(q,beyond)].map(|(o,n)| (dot(sub(p,o),n),distance(p,o))) };
            let read: Vec<([bool;2],bool)> = (0..STATIONS).filter_map(|i| { let x = off(i);
                x.iter().all(|&(d,far)| d.abs() > 0.5*radius || far > near).then(|| (x.map(|(d,_)| d < 0.),of_run[i])) }).collect();
            read.iter().any(|(behind,run)| *run && (behind[0] || behind[1]))
                && read.iter().all(|(behind,run)| (behind[0] && behind[1]) != *run)
        }
        _ => false,
    };
    (slices,between)
}

/// One run of a `lowered` node, a prism or a revolution, cut off where its edge ends: at a slant
/// (`within`), or carried on into a curved face (`kept`).
fn lowered_run(piece: &Run,built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64) -> Built {
    let mut b = piece.node.built(built,built_names,floor)?;
    // a run cut off at a slant where its edge ends (a run-out): kept behind each face's
    // plane (through `at`, its `normal` away from the run)
    for &(at,normal) in &piece.within {
        let keep = normal.map(|x| -x);
        b = kept(&b,at,keep,floor).map_err(|e| e.saying(|e| format!("a run cut off at its end: {e}")))?;
    }
    // one carried on into a curved face it ends on (#218): kept within or outside the
    // cylinder or the ball its surface bounds
    for (surface,inside) in &piece.kept {
        b = kept_by_solid(&b,surface,*inside,floor).map_err(|e| e.saying(|e| format!("a run cut off at a curved end: {e}")))?;
    }
    Ok(b)
}

/// A lowered region's pieces, those `joins` names glued at their shared sections into chains, each
/// walked from its first piece breadth first at the tolerance of its pieces (looser at a rolled
/// piece's, those from `first_rolled` on, and at a seam's whose two sections stand `gaps` apart),
/// and the chains set beside one another (`beside`).  A piece that crosses one its chain holds is
/// not glued to it: it starts a chain of its own, and the two are unioned (`crosses`).  The pieces
/// before `first_corner` are runs and rings.
fn chained(pieces: &[Brep],joins: &[[usize;2]],gaps: &[f64],[first_corner,first_rolled]: [usize;2],floor: f64) -> Built {
    if joins.iter().flatten().any(|&k| k >= pieces.len()) { return Err(KernelError::failed("recipe: a join names no piece")) }
    if gaps.len() != joins.len() { return Err(KernelError::failed("recipe: a join's gap is not given")) }
    let mut next: Vec<Vec<(usize,f64)>> = vec![Vec::new();pieces.len()];
    for (&[i,j],&gap) in joins.iter().zip(gaps) {
        next[i].push((j,gap));
        next[j].push((i,gap));
    }
    let tol = tolerance_over(pieces.iter().map(Brep::size).fold(1.,f64::max),floor);
    let mut solid: Option<Brep> = None;
    let mut done = vec![false;pieces.len()];
    for first in 0..pieces.len() {
        if done[first] { continue }
        done[first] = true;
        let mut chain = pieces[first].clone();
        let mut held = vec![first];
        let mut measured = false;
        let mut queue = std::collections::VecDeque::from([first]);
        while let Some(i) = queue.pop_front() {
            for &(k,gap) in &next[i] {
                if done[k] || crosses(pieces,&next,&held,k,first_corner,floor) { continue }
                done[k] = true;
                held.push(k);
                // a rolled piece's cap is cut from its fitted canal: its edges are the cell's
                // to within the canal's fit (`fillet::roll`'s bar, a ten-millionth of the
                // boundary), and the shared edges are measured once the chain is whole; so at a
                // seam of the body's two faces meeting tangent only to its reading of tangent
                // (#962), its two sections as far apart as they stand
                let rolled_join = [i,k].iter().any(|&p| p >= first_rolled);
                let size = chain.size().max(pieces[k].size());
                let mut bar = if rolled_join { super::fillet::join_bar(size,tol) } else { 8.*tol };
                if gap > 0. { bar = bar.max(8.*tol+2.*gap); }
                chain = super::boolean::glued(&chain,&pieces[k],bar)
                    .ok_or_else(|| KernelError::failed("two pieces joined at a section share no face there"))?;
                measured |= rolled_join || gap > 0.;
                queue.push_back(k);
            }
        }
        if measured { let mut ed = chain.edit(); ed.measure_tolerances(); chain = ed.finish(); }
        solid = Some(match solid { None => chain,Some(s) => beside(&s,&chain,floor)? });
    }
    solid.ok_or_else(|| KernelError::failed("recipe: a lowered region of no pieces"))
}

/// **Whether piece `k` crosses one of those a chain has `held`** — other than one it is joined to,
/// or one joined to the same corner or rolled piece it is (the runs of one corner, each in its own
/// section of it; the pieces from `first_corner` on).  Two runs joined to one run or ring are read
/// as any other two: either side of an edge shorter than their sections are deep, nothing keeps
/// them apart (a plate's short end, the runs of its long sides meeting past the end's, #952).
/// Glued on, the chain would lie twice over what the two share, no solid. A chain going round comes
/// back to itself so where two of its runs end across one another with no corner between them (a
/// boat's well: its floor's crease and its two sides' rims, a ball's corner each side of the ramp's
/// foot, and the rims crossing at the stem).
fn crosses(pieces: &[Brep],next: &[Vec<(usize,f64)>],held: &[usize],k: usize,first_corner: usize,floor: f64) -> bool {
    let joined = |i: usize,j: usize| next[i].iter().any(|n| n.0 == j);
    let (lo,hi) = pieces[k].bounds();
    held.iter().filter(|&&i| !joined(i,k) && !next[k].iter().any(|&(m,_)| m >= first_corner && joined(m,i))).any(|&i| {
        let (a,b) = pieces[i].bounds();
        if (0..3).any(|x| a[x] > hi[x] || lo[x] > b[x]) { return false }
        let size = pieces[i].size().max(pieces[k].size());
        combined(&pieces[i],&pieces[k],Op::Common,floor)
            .is_ok_and(|c| !c.faces().is_empty() && super::props::volume(&c) > 1e-9*size.dpowi(3))
    })
}

/// Two chains of a lowered region unioned, or — where they only touch, along a line their ends
/// share (a rim's run and a ring's stretch each side of a reflex corner, kept off one another by
/// the walls they end on) — side by side as two shells: their union is no manifold there, but
/// nothing of either lies in the other, so a body taking each takes both.
fn beside(a: &Brep,b: &Brep,floor: f64) -> Built {
    let size = a.size().max(b.size());
    let nothing = |c: &Brep| c.faces().is_empty() || super::props::volume(c).abs() <= 1e-9*size.dpowi(3);
    super::boolean::unioned_or_apart(a,b,floor,nothing).or_else(|(union,apart)| if apart { Ok(a.joined(b)) } else { Err(union) })
}

/// A body: the stock, plus everything on it, minus everything that cuts it, within everything that
/// bounds it — in that order, as the native host combines them; then what reads the faces that
/// makes (a round's fills, then its cuts: the stratum, #183 F6), where `n` lists them.
fn body(n: &Body,built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64,strata: &mut Strata) -> Built {
    body_by(n,built_names,floor,strata,&mut || stock(built,n),&mut |x,_,_| fetched(built,x))
}

/// Body `n`'s stock as `built` holds it.
fn stock(built: &BTreeMap<i64,Brep>,n: &Body) -> Result<Brep,KernelError> {
    built.get(&n.stock).cloned().ok_or_else(|| KernelError::failed("recipe: `stock` not built before its user"))
}

/// An operand `built` holds, as a body's sets fetch it (`combined_sets_by`).
fn fetched(built: &BTreeMap<i64,Brep>,x: i64) -> Result<Fetched<'_>,KernelError> {
    Ok(Fetched::Operand(std::borrow::Cow::Borrowed(built.get(&x).ok_or_else(|| KernelError::failed("recipe: an operand not built before its body"))?)))
}

/// **What a body's step is handed for an operand** (#1068): the operand built (whole, or within the
/// region the step asked it in, `plan`), or the step itself answered — the body so far with the
/// operand applied, by a rule fused over the two (`plan::Rule::Pieces`, `Arrangement`). Fetched with
/// no body so far, an operand read of it `Asks` for one, and is fetched again with it.
pub(crate) enum Fetched<'b> { Operand(std::borrow::Cow<'b,Brep>),Done(Brep),Asks }

/// `body`, its stock and its operands fetched as a build hands them: `stock` the stock as the
/// body's request asks it, `fetch` each operand by its id, the set's Boolean and the body so far
/// (none where the operands before it are not applied yet: `Fetched::Asks`).
pub(crate) fn body_by<'b,E: From<KernelError>>(n: &Body,built_names: &BTreeMap<i64,String>,floor: f64,strata: &mut Strata,
    stock: &mut dyn FnMut() -> Result<Brep,E>,fetch: &mut dyn FnMut(i64,Op,Option<&Brep>) -> Result<Fetched<'b>,E>) -> Result<Brep,E> {
    let floor = floor.max(n.floor);
    // a body nothing goes on from is built straight into its own B-rep, kept nowhere
    if n.is_written() && !strata.holds(n,floor) {
        let mut solid = stock()?;
        combined_sets_by(n,false,&mut solid,&mut None,built_names,floor,fetch)?;
        return Ok(solid)
    }
    let stratum = written_by(n,built_names,floor,strata,stock,fetch)?;
    let (mut solid,mut known) = (stratum.solid.clone(),stratum.known.clone());
    if !n.taken_out.is_empty() { (solid,known) = (rounds_out(&solid,&n.taken_out,floor)?,None) }
    combined_sets_by(n,true,&mut solid,&mut known,built_names,floor,fetch)?;
    Ok(solid)
}

/// `solid` with the rounds through the points `on` taken out, to its own tolerance and never under
/// `floor`. Made once of a body (`Brep::kept_of`): the construction gated is the one built.
pub fn rounds_out(solid: &Brep,on: &[V],floor: f64) -> Built {
    let tol = floor.max(super::geom::tolerance(solid.size()));
    solid.kept_of(format!("taken out|{on:?}|{tol:?}"),|| {
        let faces = super::query::faces_through(solid,on).map_err(|e| e.saying(|e| format!("recipe: a round taken out: {e}")))?;
        super::taken_out::taken_out(solid,&faces,tol)
    }).map(|b| (*b).clone())
}

/// Body `n`'s written terms built (`Stratum`): `strata`'s where this build has made them, else made
/// and left there.  A failure is said each time it is asked, as it was made.  What a build asked to
/// offer a body's stratum (`solid::exact`) builds it by.
pub fn written(n: &Body,built: &BTreeMap<i64,Brep>,built_names: &BTreeMap<i64,String>,floor: f64,strata: &mut Strata)
    -> Result<std::sync::Arc<Stratum>,KernelError> {
    written_by(n,built_names,floor.max(n.floor),strata,&mut || stock(built,n),&mut |x,_,_| fetched(built,x))
}

/// `written`, its stock and operands fetched as a build hands them (`body_by`).
fn written_by<'b,E: From<KernelError>>(n: &Body,built_names: &BTreeMap<i64,String>,floor: f64,strata: &mut Strata,
    stock: &mut dyn FnMut() -> Result<Brep,E>,fetch: &mut dyn FnMut(i64,Op,Option<&Brep>) -> Result<Fetched<'b>,E>)
    -> Result<std::sync::Arc<Stratum>,E> {
    let key = strata.key(n,floor);
    if let Some(s) = strata.get(&key) { return Ok(s) }
    let mut solid = stock()?;
    // what each step knows of the faces it hands the next (`boolean::Known`, #589)
    let mut known: Option<super::boolean::Known> = None;
    combined_sets_by(n,false,&mut solid,&mut known,built_names,floor,fetch)?;
    let stratum = std::sync::Arc::new(Stratum {solid,known});
    strata.insert(key,stratum.clone());
    Ok(stratum)
}

/// Body `n`'s written sets (stock on, cut, bound), or its late ones (`late_sets`: what reads the
/// faces the rest make, fills then cuts), combined with `solid` in turn, `known` handed from each
/// step to the next.
fn combined_sets_by<'b,E: From<KernelError>>(n: &Body,late_sets: bool,solid: &mut Brep,known: &mut Option<super::boolean::Known>,
    built_names: &BTreeMap<i64,String>,floor: f64,fetch: &mut dyn FnMut(i64,Op,Option<&Brep>) -> Result<Fetched<'b>,E>) -> Result<(),E> {
    let sets = n.sets();
    let (sets,ops) = if late_sets { (&sets[3..],&[Op::Union,Op::Cut][..]) } else { (&sets[..3],&[Op::Union,Op::Cut,Op::Common][..]) };
    // the rounds and chamfers applied so far, for where one leaves the body touching itself
    let mut late: Vec<std::borrow::Cow<'b,Brep>> = Vec::new();
    for (&(key,list),&op) in sets.iter().zip(ops) {
        let written = !late_sets;
        let mut step = |solid: &mut Brep,known: &mut Option<super::boolean::Known>,x: i64,operand: std::borrow::Cow<'b,Brep>| -> Result<(),E> {
            // (as a failure calls it, `Named::called`)
            let name = built_names.get(&x).cloned().unwrap_or_default();
            // a written operand's end all but flush with a face of the body is on it (#836); what
            // reads the faces is built on them already
            let combine = if written { super::boolean::combined_written } else { super::boolean::combined_known };
            let (s,k) = combine(solid,known.as_ref(),&operand,op,floor).map_err(|e| {
                // **what the stratum leaves**: each round or chamfer is read off the body as the
                // terms before them leave it, never off another, so two of separate statements
                // meeting at a vertex (a fill and a run of other radii) or across a corner a fill
                // rounds (a rim's run and a ring's stretch) leave material touching itself along a
                // line, which no manifold boundary holds (#197, #218). An open boundary is no such
                // meeting: the kernel lost a face applying the round
                match (written,e.kind) {
                    (false,Kind::NotManifold) => e.saying(|e| format!("{key}: rounds or chamfers of separate statements meet where \
                        the body they each read leaves them touching along a line, not built yet (#218): {e}")),
                    (false,Kind::Open) => e.saying(|e| format!("{key}: the kernel left the body open applying a round or \
                        chamfer to it, a failure of its own: {e}")),
                    _ if name.is_empty() => e.saying(|e| format!("{key}: {e}")),
                    _ => e.saying(|e| format!("{key} {name}: {e}")),
                }
            })?;
            if !written {
                let applied: Vec<&Brep> = late.iter().map(|b| &**b).collect();
                if let Some(why) = touching_alone(solid,&s,&applied) {
                    return Err(KernelError::new(Kind::NotManifold,if name.is_empty() { format!("{key}: {why}") }
                        else { format!("{key} {name}: {why}") }).into());
                }
                late.push(operand);
            }
            (*solid,*known) = (s,Some(k));
            Ok(())
        };
        // the written operands fetched and not applied yet: those standing clear of one another are
        // applied at once, a plate's holes in one arrangement and not one for each (`together`, #1916)
        let mut waiting: Vec<(i64,std::borrow::Cow<'b,Brep>)> = Vec::new();
        let mut applied = |solid: &mut Brep,known: &mut Option<super::boolean::Known>,waiting: &mut Vec<(i64,std::borrow::Cow<'b,Brep>)>| -> Result<(),E> {
            let mut left = std::mem::take(waiting);
            let apart = together::Apart::of(solid,&left.iter().map(|(_,o)| &**o).collect::<Vec<_>>(),floor);
            let mut at = 0;
            while at < left.len() {
                let run = apart.run(solid,&|i| &*left[i].1,op,at);
                let end = at+run.len().max(1);
                match together::combined(solid,known.as_ref(),&run,op,floor,written) {
                    Some((s,k)) => (*solid,*known) = (s,Some(k)),
                    None => {
                        drop(run);
                        for (x,o) in &mut left[at..end] { step(solid,known,*x,std::mem::replace(o,std::borrow::Cow::Owned(Brep::default())))? }
                    }
                }
                at = end;
            }
            Ok(())
        };
        for &x in list {
            // an operand built of itself alone is fetched before those waiting are applied; one read of
            // the body so far (a sweep, `Fetched::Asks`) after, and whatever refuses it is said after
            // what refuses them
            let ahead = written && op != Op::Common;
            let mut fetched = if ahead { fetch(x,op,None) } else { fetch(x,op,Some(solid)) };
            if !matches!(fetched,Ok(Fetched::Operand(_))) { applied(solid,known,&mut waiting)?; }
            if matches!(fetched,Ok(Fetched::Asks)) { fetched = fetch(x,op,Some(solid)); }
            let operand = match fetched? {
                Fetched::Operand(o) => o,
                // the step answered by a rule fused over the body and the operand (#1068): what the
                // body knew of its faces goes no further
                Fetched::Done(s) => { (*solid,*known) = (s,None); continue }
                Fetched::Asks => return Err(KernelError::failed("recipe: an operand asked for the body it was given").into()),
            };
            // (an operand with nothing of it where the step reads it: the step changes nothing,
            // or, kept in common, leaves nothing)
            if operand.faces().is_empty() && written {
                if op == Op::Common { (*solid,*known) = (Brep::default(),None) }
                continue
            }
            waiting.push((x,operand));
            if !ahead { applied(solid,known,&mut waiting)?; }
        }
        applied(solid,known,&mut waiting)?;
    }
    Ok(())
}

/// **A round or a chamfer leaves no body touching itself alone** (#996 item 4): where `after`, the
/// body `before` with a round or a chamfer applied, touches itself along a line (`Brep::self_touching`:
/// the Boolean holds such a line twice, `Brep::unpinched`, read to the tolerance the export reads
/// it to and each edge's own) that this one made, and no round or chamfer applied before it
/// (`late`) has a part in that line, the line is between this one's material and the body's own:
/// no reading of rounds of separate statements against each other makes it (#218, which the export
/// says at the vertex), and no manifold solid is that, so it is refused here, at the statement,
/// rather than built and handed on to a `--where`, a later Boolean or round, or an export.  What
/// it says.  Read by provenance: the faces of the line's two edges by their names (`FaceOrigin`, which
/// the Booleans keep) — the line is this one's where one of them is named as none of `before`'s
/// faces is (a body that touches itself already is the statement's that made it so), and an
/// earlier one's where one is named as a face of it, or where the line lies within or on an earlier
/// one's own solid (`Located::solid_place` at its middle): a cut whose faces alone bound the line
/// pinches what it takes between them, and what it pinches is a fill's where the line stands in
/// that fill (a pocket's rim rounded beside its corners' fills).  Cheap: the lines are a pass over
/// the edges, only a line's own faces are asked, and an earlier term only where they say nothing.
fn touching_alone(before: &Brep,after: &Brep,late: &[&Brep]) -> Option<String> {
    use std::collections::BTreeSet;
    use super::query::{Located,Place};
    let tol = 1e-9*after.size().max(1.);
    let lines = after.self_touching_edges(tol);
    if lines.is_empty() { return None }
    fn names(b: &Brep) -> BTreeSet<&FaceOrigin> { b.faces().iter().map(|f| &f.name).collect() }
    let had = names(before);
    let earlier: BTreeSet<&FaceOrigin> = late.iter().flat_map(|&b| names(b)).collect();
    // the names of the faces at the line, its two edges' faces
    let at = |es: [EdgeId;2]| -> Vec<&FaceOrigin> {
        after.faces().iter().filter(|f| f.loops.iter().flatten().any(|c| es.contains(&c.edge)))
            .map(|f| &f.name).collect()
    };
    let alone = |&[e,f]: &[EdgeId;2]| {
        let named = at([e,f]);
        if !named.iter().any(|n| !had.contains(n)) || named.iter().any(|n| earlier.contains(n)) { return false }
        let edge = &after.edges()[e.index()];
        let middle = edge.point(0.5*(edge.t[0]+edge.t[1]),after.vertices());
        !late.iter().any(|&o| Located::new(o,tol).solid_place(middle) != Place::Out)
    };
    let [e,_] = lines.into_iter().find(alone)?;
    let [a,b] = after.edges()[e.index()].v.map(|v| after.vertices()[v.index()].p);
    Some(format!("it leaves the solid touching itself along a line from [{:.4}, {:.4}, {:.4}] to [{:.4}, {:.4}, {:.4}] mm, \
        where its material, read off the body as its other terms leave it, meets the body's own and no other round or \
        chamfer: no manifold solid is that, and the round or chamfer is not built so",a[0],a[1],a[2],b[0],b[1],b[2]))
}

/// The recipe's root, built, each face named by its node ([`FaceOrigin`]): a primitive's by the
/// node's name, a placement's copies by the placement and the route to the primitive in its source
/// — the walk `solid::document::operand_primitives` makes over the solids, made over the nodes, so
/// the names are `solid::exact`'s.
pub fn build(recipe: &Recipe) -> Result<Brep,KernelError> { Ok(recipe.build()?) }

impl Recipe {
    /// The root, built (`build`): planned from the root (`plan::Plan`), each node built only as
    /// far as what reads it needs, in the mode `SOLVENT_PLAN` asks (planned unless it says `plain`).
    pub fn build(&self) -> Built {
        Ok(plan::Plan::new(self,plan::Mode::asked()).built()?)
    }
}

/// A route one step further on (`solid::document::placed_name`).
pub(crate) fn placed_name(name: &str,path: &str) -> String {
    if path.is_empty() { name.to_string() } else { format!("{name}.{path}") }
}

impl Recipe {
    /// A recipe whose every operand is a whole revolution about one line, or a ball centred on it,
    /// built as its meridian region turned once about that line: the region in the half-plane of
    /// the line towards `seam`, so every face of revolution starts its parameters there (one of the
    /// line's own where `seam` runs along it). Each
    /// operand's region is a thin prism of it standing on that half-plane (a ball's, its
    /// half-disc), the bodies combine them by this kernel's Booleans (lines and arcs swept: planes
    /// and cylinders, exact), and the root's cap is the region. A `Kind::Refused` error says why a
    /// recipe is not such a solid, so a caller builds it by its Booleans instead.
    pub fn meridian(&self,seam: V) -> Result<(Brep,V,V),KernelError> {
        let (profile,origins,origin,axis) = meridian_region(self,seam)?;
        let mut b = revolve(&profile,origin,axis,std::f64::consts::TAU)?;
        b.rename_faces(|_,n| {
            if let Ok(t) = n.face.parse::<usize>() {
                *n = if t == 0 { FaceOrigin::empty() } else { origins.get(t-1).cloned().unwrap_or_default() };
            }
        });
        Ok((b,origin,axis))
    }
}

impl Node {
    /// A ball, where the node is one: a whole revolution of a profile of lines on its axis and arcs
    /// of one circle centred on it (`tol` mm) — its centre and its radius.
    pub(crate) fn ball(&self,tol: f64) -> Result<Option<(V,f64)>,KernelError> {
        use crate::util::space::{cross,norm,scale,sub};
        use super::build::ProfileEdge;
        let &Node::Revolve {ref profile,origin,axis,angle} = self else { return Ok(None) };
        if (angle.abs()-std::f64::consts::TAU).abs() > 1e-9 { return Ok(None) }
        let (o,a) = (origin,scale(axis,1./norm(axis)));
        let on = |p: V| norm(cross(sub(p,o),a)) <= tol;
        let mut found: Option<(V,f64)> = None;
        for e in Profile::of(profile)?.recognised().loops.iter().flatten() {
            match *e {
                ProfileEdge::Line {a: p,b: q} => if !on(p) || !on(q) { return Ok(None) },
                ProfileEdge::Arc {frame,r,..} => {
                    if !on(frame.o) { return Ok(None) }
                    match found {
                        None => found = Some((frame.o,r)),
                        Some((c,q)) => if norm(sub(c,frame.o)) > tol || (q-r).abs() > tol { return Ok(None) },
                    }
                }
                ProfileEdge::Spline(_) | ProfileEdge::Exact(_) => return Ok(None),
            }
        }
        Ok(found)
    }
}

/// The tolerance a recipe of revolutions is read to: of the reach of its revolutions' lines.
pub(super) fn revolutions_tolerance(nodes: &[Named]) -> f64 {
    let mut size: f64 = 1.;
    for n in nodes {
        if let Node::Revolve {origin,axis,..} = &n.node { size = size.max(crate::util::space::norm(*origin)+crate::util::space::norm(*axis)); }
    }
    tolerance(size)
}

/// Whether a revolution turning by `angle` (called `name`) is a whole turn: `Err` refuses it, by
/// name.
pub(super) fn whole_turn(angle: f64,name: &str) -> Result<(),KernelError> {
    if (angle.abs()-std::f64::consts::TAU).abs() > 1e-9 { Err(KernelError::refused(format!("`{name}` is a partial revolution"))) } else { Ok(()) }
}
/// Why a revolution's profile is no meridian (`meridian_of`).
pub(super) enum Unread {
    /// A spline (one not a conic's arc, where conics are read).
    Spline,
    /// Points of it either side of its line.
    Crosses,
    /// Every point of it within the tolerance of its line.
    OnLine,
}

/// A revolution's profile as its meridian: each loop's edges as steps in the half-plane of the
/// line through `o` along the unit `a` that the profile lies on, in `(r, z)` — along that side
/// from the line, and along the line from `o` — loop by loop and edge by edge as the profile lists
/// them; a spline that is a conic's arc read as that conic where `conics`.
pub(super) fn meridian_of(profile: &Profile,o: V,a: V,tol: f64,conics: bool) -> Result<Vec<Vec<super::planar::Seg>>,Unread> {
    use crate::util::space::{add,dot,norm,scale,sub,unit};
    use super::build::ProfileEdge;
    use super::geom::Frame;
    use super::planar::Seg;
    // a conic's arc: a rational quadratic Bézier, its ends weighed alike
    let conic = |b: &super::nurbs::BSpline| -> Option<([V;3],f64)> {
        if !conics || b.degree != 2 || b.poles.len() != 3 || b.knots.len() != 6 { return None }
        let w = b.weights.as_deref().unwrap_or(&[1.;3]);
        if (w[0]-w[2]).abs() > 1e-12*w[0] { return None }
        Some(([b.poles[0],b.poles[1],b.poles[2]],w[1]/w[0]))
    };
    // the side of the line every point of it is on
    let mut side: Option<V> = None;
    let arc_at = |frame: &Frame,r: f64,w: f64| add(frame.o,add(scale(frame.x,r*w.dcos()),scale(frame.y,r*w.dsin())));
    for e in profile.loops.iter().flatten() {
        let pts: Vec<V> = match *e {
            ProfileEdge::Line {a: p,b: q} => vec![p,q],
            ProfileEdge::Arc {frame,r,span} => {
                let [a0,a1] = span.unwrap_or([0.,std::f64::consts::TAU]);
                (0..=16).map(|k| arc_at(&frame,r,a0+(a1-a0)*k as f64/16.)).collect()
            }
            ProfileEdge::Spline(ref b) if conic(b).is_some() => b.poles.clone(),
            ProfileEdge::Spline(_) | ProfileEdge::Exact(_) => return Err(Unread::Spline),
        };
        for p in pts {
            let d = sub(p,o);
            let d = sub(d,scale(a,dot(d,a)));
            if norm(d) <= tol { continue }
            let d = unit(d);
            match side { None => side = Some(d), Some(s) => if dot(s,d) < 1.-1e-9 { return Err(Unread::Crosses) } }
        }
    }
    let Some(side) = side else { return Err(Unread::OnLine) };
    let q = |p: V| { let d = sub(p,o); [dot(d,side),dot(d,a)] };
    Ok(profile.loops.iter().map(|l| l.iter().map(|e| match *e {
        ProfileEdge::Line {a: p,b: r} => Seg::Line {a:q(p),b:q(r)},
        ProfileEdge::Arc {frame,r,span} => {
            let [w0,w1] = span.unwrap_or([0.,std::f64::consts::TAU]);
            let c = q(frame.o);
            let p0 = q(arc_at(&frame,r,w0));
            // the frame's turn as the half-plane sees it
            let (x,y) = ([dot(frame.x,side),dot(frame.x,a)],[dot(frame.y,side),dot(frame.y,a)]);
            let sense = (x[0]*y[1]-x[1]*y[0]).signum();
            Seg::Arc {c,r,a0:(p0[1]-c[1]).datan2(p0[0]-c[0]),sweep:sense*(w1-w0)}
        }
        ProfileEdge::Exact(_) => unreachable!("refused above"),
        ProfileEdge::Spline(ref b) => {
            let ([a,m,c],w) = conic(b).expect("refused above");
            Seg::Conic {a:q(a),m:q(m),b:q(c),w}
        }
    }).collect()).collect())
}

/// The sine of a seam's angle with the line under which it is read as along it: its part across
/// the line is square to it only to the rounding over this.
const ALONG: f64 = 1e-3;

/// `meridian`'s region: a profile in the half-plane of its line towards `seam` (its outer loop
/// first; a seam along the line, `ALONG`, names none, and the line's own is taken), with the
/// line's point and direction.
fn meridian_region(recipe: &Recipe,seam: V) -> Result<(Profile,Vec<FaceOrigin>,V,V),KernelError> {
    use crate::util::space::{across,cross,dot,norm,scale,sub};
    use super::build::ProfileEdge;
    use super::planar::Region;
    let nodes = &recipe.nodes;
    let unit = |a: V| scale(a,1./norm(a));
    let tol = revolutions_tolerance(nodes);
    let ball = |n: &Node| n.ball(tol);
    let mut line = None;
    for Named {node,..} in nodes {
        if let Node::Revolve {origin,axis,..} = node { if ball(node)?.is_none() { line = Some((*origin,unit(*axis))); break } }
    }
    let Some((origin,axis)) = line else { return Err(KernelError::refused("no revolution of it is about a line of its own")) };
    let on_line = |p: V| norm(cross(sub(p,origin),axis)) <= tol;
    // the seam's part across the line, where it has one: a seam along the line names no half-plane,
    // what is left of it rounding (a line drawn along it is off it by the solve's own noise), and
    // the one read then is the line's own (`across`)
    let square = sub(seam,scale(axis,dot(seam,axis)));
    let seam = if norm(square) > ALONG*norm(seam) { unit(square) } else { across(axis).0 };
    // the half-plane's coordinates: along `seam` from the line, and along it
    let mut regions: BTreeMap<i64,Region> = BTreeMap::new();
    // each step tagged by its face's origin, one past its place here: the Booleans keep a step's
    // tag, and give a stretch two operands share the tag of a face that answers to both (#1958)
    let mut names: Vec<FaceOrigin> = Vec::new();
    for Named {id,name,node,..} in nodes {
        let region = match node {
            Node::Revolve {profile,origin: o,axis: a,angle} => {
                whole_turn(*angle,name)?;
                let profile = Profile::of(profile)?;
                if let Some((c,r)) = ball(node)? {
                    if !on_line(c) { return Err(KernelError::refused(format!("`{name}` is a ball off the line"))) }
                    // its half-disc: from the axis round through the half-plane and back along it
                    let z = dot(sub(c,origin),axis);
                    let arc = (0..profile.loops.len()).flat_map(|l| (0..profile.loops[l].len()).map(move |k| (l,k)))
                        .find(|&(l,k)| matches!(profile.loops[l][k],ProfileEdge::Arc {..})).map_or(String::new(),|(l,k)| profile.name(l,k));
                    names.push(FaceOrigin::under(name,arc));
                    let tag = names.len() as u32;
                    Region::half_disc(z,r).tagged(&|_,_| tag)
                } else {
                    let a = unit(*a);
                    if norm(cross(a,axis)) > 1e-12 || !on_line(*o) {
                        return Err(KernelError::refused(format!("`{name}` is a revolution about another line")))
                    }
                    let loops = match meridian_of(&profile,origin,axis,tol,true) {
                        Ok(loops) => loops,
                        Err(Unread::Spline) => return Err(KernelError::refused(format!("`{name}`'s profile has a spline"))),
                        Err(Unread::Crosses) => return Err(KernelError::refused(format!("`{name}`'s section crosses its axis"))),
                        Err(Unread::OnLine) => return Err(KernelError::refused(format!("`{name}` has no section off its axis"))),
                    };
                    let first = names.len() as u32+1;
                    for (l,edges) in profile.loops.iter().enumerate() {
                        for k in 0..edges.len() { names.push(FaceOrigin::under(name,profile.name(l,k))); }
                    }
                    let mut tag = first;
                    Region::new(loops.into_iter().map(|l| l.into_iter()
                        .map(|seg| { let step = super::planar::Step {seg,chart:None,tag}; tag += 1; step }).collect()).collect())
                }
            }
            // a prism of whole circles about the line, along it: the turn of its section, from its
            // hole's radius (or the line) to its rim's, between its caps
            Node::Prism {profile,from,to,draft} if draft.unwrap_or(0.) == 0. => {
                let profile = Profile::of(profile)?;
                let n = unit(profile.normal);
                let circles: Option<Vec<f64>> = profile.loops.iter().map(|l| match l.as_slice() {
                    [ProfileEdge::Arc {frame,r,span:None}] if on_line(frame.o) => Some(*r),
                    _ => None,
                }).collect();
                let Some(radii) = circles.filter(|_| norm(cross(n,axis)) <= 1e-12) else {
                    return Err(KernelError::refused(format!("`{name}` is a prism, not a revolution")))
                };
                let outer = (0..radii.len()).max_by(|&i,&j| radii[i].total_cmp(&radii[j])).ok_or_else(|| KernelError::failed("recipe: a prism of no loop"))?;
                let holes: Vec<usize> = (0..radii.len()).filter(|&i| i != outer).collect();
                if holes.len() > 1 || holes.iter().any(|&i| radii[i] >= radii[outer]) {
                    return Err(KernelError::refused(format!("`{name}` is a prism of circles nested more than a rim and its hole")))
                }
                let base = dot(sub(profile.origin,origin),axis);
                let along = dot(n,axis);
                let ((z0,far),(z1,near)) = {
                    let (a,b) = ((base+from.min(*to)*along,"far"),(base+from.max(*to)*along,"near"));
                    if a.0 <= b.0 { (a,b) } else { (b,a) }
                };
                let (rim,hole) = (radii[outer],holes.first().map_or(0.,|&i| radii[i]));
                let first = names.len() as u32+1;
                names.push(FaceOrigin::under(name,far));
                names.push(FaceOrigin::under(name,profile.name(outer,0)));
                names.push(FaceOrigin::under(name,near));
                names.push(holes.first().map_or_else(FaceOrigin::empty,|&i| FaceOrigin::under(name,profile.name(i,0))));
                let corners = [[hole,z0],[rim,z0],[rim,z1],[hole,z1]];
                Region::new(vec![(0..4).map(|k| super::planar::Step {seg:super::planar::Seg::Line {a:corners[k],b:corners[(k+1)%4]},
                    chart:None,tag:first+k as u32}).collect()])
            }
            Node::Body(b) => {
                let mut region = regions.get(&b.stock).ok_or_else(|| KernelError::failed("recipe: a stock not built before its body"))?.clone();
                // (no late set: a body of revolutions has no readers of its faces)
                for ((key,list),op) in b.sets().into_iter().zip([super::planar::Op::Union,super::planar::Op::Cut,super::planar::Op::Common]) {
                    for x in list {
                        let operand = regions.get(x).ok_or_else(|| KernelError::failed("recipe: an operand not built before its body"))?;
                        let mut shared = |own: u32,other: u32| answering(&mut names,own,other);
                        region = super::planar::boolean_shared(&region,operand,op,tol,&mut shared).map_err(|e| e.saying(|e| format!("`{name}`'s meridian, {key}: {e}")))?;
                    }
                }
                region
            }
            node => return Err(KernelError::refused(format!("`{name}` is a {}, not a revolution",node.kind()))),
        };
        regions.insert(*id,region);
    }
    let root = regions.remove(&recipe.root).ok_or_else(|| KernelError::failed("recipe: no root"))?;
    if root.loops.is_empty() { return Err(KernelError::refused("the meridian region is empty")) }
    let tag_str = |t: u32| t.to_string();
    Ok((region_profile(&root,origin,seam,axis,&tag_str),names,origin,axis))
}

/// The tag of the face tagged `own` answering to `other`'s names as well (`FaceOrigin::answer_to`), a tag
/// one past its origin's place in `names`: the same for the same names, so the stretches of one face that
/// answer alike stay one.
fn answering(names: &mut Vec<FaceOrigin>,own: u32,other: u32) -> u32 {
    let mut both = names[own as usize-1].clone();
    both.answer_to(&names[other as usize-1]);
    let at = names.iter().position(|n| *n == both).unwrap_or_else(|| { names.push(both); names.len()-1 });
    at as u32+1
}

/// A meridian region as the profile a revolution turns: back into the half-plane through `origin`
/// along `axis`, towards `seam`, the outer loop first (the one enclosing most), each edge named by
/// its step's tag.
pub fn region_profile(
    root: &super::planar::Region,
    origin: V,
    seam: V,
    axis: V,
    name: &dyn Fn(u32) -> String,
) -> Profile {
    use crate::util::space::{add,cross,scale};
    use super::build::ProfileEdge;
    use super::geom::Frame;
    use super::planar::Seg;
    let at = |p: [f64;2]| add(origin,add(scale(seam,p[0]),scale(axis,p[1])));
    let normal = cross(seam,axis);
    let loops = root.outer_first();
    let names = loops.iter().map(|l| l.iter().map(|s| name(s.tag)).collect()).collect();
    let loops = loops.iter().map(|l| l.iter().map(|s| match s.seg {
        Seg::Line {a,b} => ProfileEdge::Line {a:at(a),b:at(b)},
        Seg::Arc {c,r,a0,sweep} => ProfileEdge::Arc {frame:Frame::new(at(c),normal,seam),r,
            span:Some(if sweep > 0. { [a0,a0+sweep] } else { [a0+sweep,a0] })},
        // a conic's arc is the rational quadratic B-spline over the same three points, exactly
        Seg::Conic {a,m,b,w} => ProfileEdge::Spline(std::sync::Arc::new(super::nurbs::BSpline::of(2,vec![0.,0.,0.,1.,1.,1.],vec![at(a),at(m),at(b)],(w != 1.).then(|| vec![1.,w,1.]),false))),
    }).collect()).collect();
    Profile {origin,normal,loops,names}
}

/// The centres of the spheres the recipe's revolutions make where they are on the axis: the
/// slicings a bevel gear's end spheres suggest (mm).
pub fn sphere_centres(recipe: &Recipe,frame: crate::swept::sector::Frame,size: f64) -> Vec<V> {
    use crate::util::space::{cross,distance,dot,norm,scale,sub};
    let on_axis = |p: V| { let d = sub(p,frame.origin); norm(sub(d,scale(frame.axis,dot(d,frame.axis)))) <= 1e-6*size };
    let mut centres: Vec<V> = Vec::new();
    for named in &recipe.nodes {
        let &Node::Revolve {ref profile,origin: o,axis: a,..} = &named.node else { continue };
        // a circle about a point of the revolution's own axis turns into a sphere about it
        let on_revolution = |p: V| norm(cross(sub(p,o),a)) <= 1e-6*size*norm(a);
        for edge in profile.loops.iter().flatten() {
            let Stroke::Circle {center: c,..} = edge.shape else { continue };
            if on_revolution(c) && on_axis(c) && !centres.iter().any(|&k| distance(k,c) <= 1e-6*size) { centres.push(c); }
        }
    }
    centres
}

/// The blank of `recipe` as its meridian region turned once from the half-plane along `seam`, or
/// by its Booleans turned about the axis till its seams lie there.
pub fn blank_from(recipe: &Recipe,origin: V,axis: V,seam: V) -> Result<Brep,KernelError> {
    use crate::util::space::{cross,norm,sub};
    match recipe.meridian(seam) {
        Ok((b,o,a)) => {
            if norm(cross(a,axis)) > 1e-9 || norm(cross(sub(o,origin),axis)) > 1e-6 {
                return Err(KernelError::failed("the blank's meridian is about another line than the indexing's"))
            }
            Ok(b)
        }
        Err(e) if e.kind == Kind::Refused => crate::swept::sector::turned_to(&recipe.build()?,origin,axis,seam),
        Err(e) => Err(e.into()),
    }
}
