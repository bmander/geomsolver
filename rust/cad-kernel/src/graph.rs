//! **A solid graph a Rust program writes** (#1068 G3): the recipe's second writer. Where a function
//! of the kernel returns a finished `Brep`, its handle here (`Solid`) returns a node of a graph, and
//! nothing is built until the root is (`Solid::built`) — then the graph is planned from its root
//! (`recipe::plan`), each node built only as far as what reads it needs, a cut by a sweep answered
//! by the first rule that takes it rather than the whole sweep and then the Boolean.
//!
//! ```ignore
//! let swept = sweep(&spring, &path, [0., TAU], tol)?;   // a node: nothing built
//! let cut = combined(&plate, &swept, Op::Cut, tol)?;    // the root, planned and built
//! ```
//!
//! `graph::sweep` returns a handle, and `combined` takes a B-rep or a handle on either side
//! (`Operand`): two B-reps are combined at once, as ever, and a handle among them makes the call the
//! root of a graph, planned and built — so a program written as `sweep` then `combined` takes the
//! plan with no change to what it says. A longer graph is written with the handles' own `combined`
//! (or `cut`, `union`, `common`) and built once, by `built`.
//!
//! A `Brep` in hand enters the graph as a leaf (`Solid::leaf`, `From<Brep>`), so a program moves
//! over one call at a time. A primitive's handle (`prism`, `revolve`, `block`, `sphere`, `canal`)
//! writes a node built whole as the graph is lowered to its recipe (`Solid::recipe`), once however
//! many read it: whole satisfies any request. What is
//! cheap and reads no other node is checked as a node is written (a sweep's tool with no face, a
//! roll that is not finite); anything else is refused where the root is built, as the value of the
//! node it stopped at (`plan::Refusal`), named by what the writer called it (`named`).
use std::sync::{Arc,Mutex};
use crate::boolean::Op;
use crate::build::Profile;
use crate::geom::{Rigid,V};
use crate::recipe::{self,Named,Node,Recipe};
use crate::recipe::plan::{self,Mode,Plan,Refusal,Taken};
use crate::swept::closed::Unbuilt;
use crate::topo::Brep;
use crate::trajectory::Trajectory;
use crate::KernelError;

/// **A handle to a node of a solid graph**: cheap to clone, shared by every node that reads it (one
/// node, however many read it, built once).
#[derive(Clone,Debug)]
pub struct Solid(Arc<Written>);

/// A node as its writer wrote it, and what the writer called it.
#[derive(Debug)]
struct Written { node: Kind,name: Mutex<Option<String>> }

/// What a written node is.
enum Kind {
    /// A B-rep in hand.
    Leaf(Arc<Brep>),
    /// A primitive, built whole as the graph is lowered: what it is, for a message, and how.
    Primitive(&'static str,Box<dyn Fn() -> Result<Brep,KernelError>+Send+Sync>),
    /// A tool swept (`graph::sweep`).
    Swept { tool: Solid,path: Trajectory,roll: [f64;2],bar: Option<f64>,tol: f64 },
    /// Two solids combined by a Boolean, to a tolerance.
    Combined { a: Solid,b: Solid,op: Op,tol: f64 },
    /// A solid moved rigidly.
    Placed { source: Solid,by: Rigid },
}

impl std::fmt::Debug for Kind {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Kind::Leaf(b) => write!(f,"Leaf({} faces)",b.faces().len()),
            Kind::Primitive(what,_) => write!(f,"Primitive({what})"),
            Kind::Swept {roll,bar,tol,..} => write!(f,"Swept {{ roll: {roll:?}, bar: {bar:?}, tol: {tol} }}"),
            Kind::Combined {op,tol,..} => write!(f,"Combined {{ op: {op:?}, tol: {tol} }}"),
            Kind::Placed {by,..} => write!(f,"Placed {{ by: {by:?} }}"),
        }
    }
}

impl Solid {
    fn of(node: Kind) -> Solid { Solid(Arc::new(Written {node,name:Mutex::new(None)})) }

    /// **A B-rep in hand, as a leaf of the graph.**
    pub fn leaf(b: Brep) -> Solid { Solid::of(Kind::Leaf(Arc::new(b))) }

    /// The node called `name` where a refusal names it.
    pub fn named(self,name: impl Into<String>) -> Solid {
        *self.0.name.lock().unwrap_or_else(|p| p.into_inner()) = Some(name.into());
        self
    }

    /// The B-rep of a leaf; none for any other node (built only by `built`).
    pub fn brep(&self) -> Option<&Brep> { match &self.0.node { Kind::Leaf(b) => Some(b),_ => None } }

    /// **The closed solid `tool` sweeps under `path` over `roll`**, built to `tol` (`graph::sweep`'s
    /// node): built nowhere until the root is, and then by the door or by a rule. Refused here only
    /// by what is cheap and reads no other node.
    pub fn swept(tool: &Solid,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<Solid,Unbuilt> {
        Solid::swept_at(tool,path,roll,None,tol)
    }

    /// `swept`, the tool meshed for membership within `bar` (mm) rather than the door's own bar
    /// (`swept::door::bar`).
    pub fn swept_at(tool: &Solid,path: &Trajectory,roll: [f64;2],bar: Option<f64>,tol: f64) -> Result<Solid,Unbuilt> {
        if tool.brep().is_some_and(|b| b.faces().is_empty()) { return Err(Unbuilt::failed("the tool has no face")) }
        if !(roll[0].is_finite() && roll[1].is_finite()) { return Err(Unbuilt::failed("the roll is not finite")) }
        if let Some(bar) = bar { if !(bar > 0. && bar.is_finite()) { return Err(Unbuilt::failed("the membership bar is not a length")) } }
        Ok(Solid::of(Kind::Swept {tool:tool.clone(),path:path.clone(),roll,bar,tol}))
    }

    /// **This solid and `other` combined by `op`**, the Boolean made to `tol` (mm): a node.
    pub fn combined(&self,other: &Solid,op: Op,tol: f64) -> Solid {
        Solid::of(Kind::Combined {a:self.clone(),b:other.clone(),op,tol})
    }
    /// This solid less `other`.
    pub fn cut(&self,other: &Solid,tol: f64) -> Solid { self.combined(other,Op::Cut,tol) }
    /// This solid and `other`.
    pub fn union(&self,other: &Solid,tol: f64) -> Solid { self.combined(other,Op::Union,tol) }
    /// What this solid and `other` share.
    pub fn common(&self,other: &Solid,tol: f64) -> Solid { self.combined(other,Op::Common,tol) }
    /// This solid moved by `by`.
    pub fn moved(&self,by: &Rigid) -> Solid { Solid::of(Kind::Placed {source:self.clone(),by:*by}) }

    /// A primitive's node, `build` run as the graph is lowered (`recipe`).
    pub fn primitive(what: &'static str,build: impl Fn() -> Result<Brep,KernelError>+Send+Sync+'static) -> Solid {
        Solid::of(Kind::Primitive(what,Box::new(build)))
    }
    /// `build::prism`'s node.
    pub fn prism(p: &Profile,from: f64,to: f64) -> Solid {
        let p = p.clone();
        Solid::primitive("prism",move || Ok(crate::build::prism(&p,from,to)?))
    }
    /// `build::revolve`'s node.
    pub fn revolve(p: &Profile,origin: V,axis: V,angle: f64) -> Solid {
        let p = p.clone();
        Solid::primitive("revolution",move || Ok(crate::build::revolve(&p,origin,axis,angle)?))
    }
    /// `build::block`'s node.
    pub fn block(lo: V,hi: V) -> Solid { Solid::primitive("block",move || Ok(crate::build::block(lo,hi)?)) }
    /// `build::sphere`'s node.
    pub fn sphere(c: V,axis: V,r: f64) -> Solid { Solid::primitive("ball",move || Ok(crate::build::sphere(c,axis,r)?)) }
    /// `build::canal`'s node.
    pub fn canal(c: V,r: f64,origin: V,axis: V,angle: f64,advance: f64,name: &str) -> Solid {
        let name = name.to_string();
        Solid::primitive("canal",move || Ok(crate::build::canal(c,r,origin,axis,angle,advance,&name)?))
    }

    /// **The root built**, planned in the mode the context asks (`Mode::asked`).
    pub fn built(&self) -> Result<Brep,Refusal> { self.built_in(Mode::asked()) }

    /// The root built, planned in `mode`.
    pub fn built_in(&self,mode: Mode) -> Result<Brep,Refusal> { self.planned(mode).0 }

    /// The root built in `mode`, and how each node built was answered (`plan::Taken`).
    pub(crate) fn planned(&self,mode: Mode) -> (Result<Brep,Refusal>,Vec<Taken>) {
        let recipe = match self.recipe() { Ok(r) => r,Err(r) => return (Err(r),Vec::new()) };
        let mut plan = Plan::new(&recipe,mode).unnamed();
        let out = plan.built();
        (out,plan.taken().to_vec())
    }

    /// **The graph as a recipe** (#1068 open 1: the recipe grows into the graph): each node once,
    /// however many read it, its readers after it; a leaf and a primitive as a B-rep given whole
    /// (a primitive built here, refused by its node where it is not), a Boolean as a body of one
    /// step, a placement by its matrix.
    #[doc(hidden)]
    pub fn recipe(&self) -> Result<Recipe,Refusal> {
        let mut nodes: Vec<Named> = Vec::new();
        let mut ids: std::collections::BTreeMap<usize,i64> = std::collections::BTreeMap::new();
        let root = self.lowered(&mut nodes,&mut ids)?;
        Ok(Recipe {root,nodes})
    }

    fn lowered(&self,nodes: &mut Vec<Named>,ids: &mut std::collections::BTreeMap<usize,i64>) -> Result<i64,Refusal> {
        let key = Arc::as_ptr(&self.0) as usize;
        if let Some(&id) = ids.get(&key) { return Ok(id) }
        let given = |b: Arc<Brep>| Node::Given(recipe::Given::of(b));
        let (kind,node) = match &self.0.node {
            Kind::Leaf(b) => ("leaf",given(b.clone())),
            Kind::Primitive(what,build) => {
                let id = nodes.len() as i64;
                let b = build().map_err(|e| Refusal {node:id,called:self.called(what,id),why:plan::Why::Kernel(e)})?;
                (*what,given(Arc::new(b)))
            }
            Kind::Swept {tool,path,roll,bar,tol} => {
                let tool = tool.lowered(nodes,ids)?;
                ("sweep",Node::Swept(recipe::Swept {tool,path:path.clone(),roll:*roll,bar:*bar,tol:*tol}))
            }
            Kind::Combined {a,b,op,tol} => {
                let (a,b) = (a.lowered(nodes,ids)?,b.lowered(nodes,ids)?);
                let mut body = recipe::Body {stock:a,floor:*tol,..Default::default()};
                match op { Op::Union => body.on.push(b),Op::Cut => body.cut.push(b),Op::Common => body.bound.push(b) }
                ("Boolean",Node::Body(body))
            }
            Kind::Placed {source,by} => {
                let source = source.lowered(nodes,ids)?;
                let r = by.r;
                ("placement",Node::Placed {source,matrix:[r[0][0],r[0][1],r[0][2],by.t[0],r[1][0],r[1][1],r[1][2],by.t[1],
                    r[2][0],r[2][1],r[2][2],by.t[2]]})
            }
        };
        let id = nodes.len() as i64;
        let name = self.0.name.lock().unwrap_or_else(|p| p.into_inner()).clone();
        let said = Some(self.called(kind,id));
        nodes.push(Named {id,name:name.unwrap_or_default(),node,said});
        ids.insert(key,id);
        Ok(id)
    }

    /// What a refusal calls this node: its writer's name, else its kind and its place in the graph.
    fn called(&self,kind: &str,id: i64) -> String {
        match &*self.0.name.lock().unwrap_or_else(|p| p.into_inner()) {
            Some(n) => format!("`{n}`"),
            None => format!("the {kind} (node {id})"),
        }
    }
}

impl From<Brep> for Solid { fn from(b: Brep) -> Solid { Solid::leaf(b) } }

/// One step of the body rule: `solid` combined with `operand` by `op`, to a tolerance of the two's
/// size (never under `floor`, mm), and checked.
///
/// Either side may be a node of a solid graph (`graph::Solid`, #1068 G3) as well as a B-rep in hand
/// (`graph::Operand`): two B-reps are combined at once; with a node among them the call is the root
/// of a graph, planned and built (`recipe::plan`) — a cut by a sweep answered by the first rule
/// that takes it, the same set of points as the sweep built whole and then cut.
pub fn combined<A: Operand+?Sized,B: Operand+?Sized>(solid: &A,operand: &B,op: Op,floor: f64)
    -> Result<Brep,KernelError> {
    match (solid.in_hand(),operand.in_hand()) {
        (Some(a),Some(b)) => crate::boolean::combined(a,b,op,floor),
        _ => Ok(solid.node().combined(&operand.node(),op,floor).built()?),
    }
}

/// **Either side of a Boolean** (`combined`): a B-rep in hand, or a handle to a node of a
/// solid graph.
pub trait Operand {
    /// The B-rep, where the operand is one in hand.
    fn in_hand(&self) -> Option<&Brep>;
    /// The operand as a node of a graph (a B-rep in hand as a leaf).
    fn node(&self) -> Solid;
}

impl Operand for Brep {
    fn in_hand(&self) -> Option<&Brep> { Some(self) }
    fn node(&self) -> Solid { Solid::leaf(self.clone()) }
}

impl Operand for Solid {
    fn in_hand(&self) -> Option<&Brep> { None }
    fn node(&self) -> Solid { self.clone() }
}

impl<T: Operand+?Sized> Operand for &T {
    fn in_hand(&self) -> Option<&Brep> { (**self).in_hand() }
    fn node(&self) -> Solid { (**self).node() }
}

impl<T: Operand+?Sized> Operand for Arc<T> {
    fn in_hand(&self) -> Option<&Brep> { (**self).in_hand() }
    fn node(&self) -> Solid { (**self).node() }
}

impl<T: Operand+?Sized> Operand for Box<T> {
    fn in_hand(&self) -> Option<&Brep> { (**self).in_hand() }
    fn node(&self) -> Solid { (**self).node() }
}

impl<T: Operand+Clone> Operand for std::borrow::Cow<'_,T> {
    fn in_hand(&self) -> Option<&Brep> { (**self).in_hand() }
    fn node(&self) -> Solid { (**self).node() }
}

/// **The closed solid `tool` sweeps under `path` over `roll`**, built to `tol` (the door's roads,
/// `swept::door`, in their order), or refused by what stops it, with its witness. A tool or a motion with
/// no closed form is swept where `tol` is a thousandth or more, its sheets being fitted.
/// Membership reads the tool meshed within `swept::door::bar(tool)`; a caller with a bar of its own
/// calls `swept::closed::closed`.
///
/// **It writes a node and builds nothing** (#1068 G3): the sweep is a node of a solid graph
/// (`Solid`), refused here only by what is cheap and reads no other node (a tool with no face,
/// a roll that is not finite, a tool too small to bar). It is built where its root is: `built()`
/// alone (its own road, `swept::door::whole`), or as the operand of `combined`, which plans the cut —
/// the sweep asked only for what the blank can reach, or the cut answered at once by a rule.
pub fn sweep(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<Solid,Unbuilt> {
    crate::swept::door::barred(tool,roll)?;
    Solid::swept(&Solid::leaf(tool.clone()),path,roll,tol)
}

/// **The solid `tool` sweeps under `path` over `roll` cut from `blank`** (#699 C on #735's one
/// arrangement): the blank split by the same candidates `swept::closed::closed` splits its box by, all at once
/// (`boolean::arrangement_within`, the blank the domain), each cell kept where it is no member of
/// the sweep, and the blank's boundary with the swept cells the result (`boolean::selection`). No
/// closed solid is built and then subtracted: the blank and the sweep's candidates are one
/// arrangement, classified once — the closed solid is the same arrangement over a box, its cells
/// kept where they are members. A sweep missing the blank leaves it whole. (The contact's road,
/// `swept::closed::contacts_within`, and a prism under a motion keeping a plane, `planar_solid`, are the exceptions:
/// each closed solid is built alone and then cut from the blank.)
///
/// Since #1068 G2 it is the solid graph `blank − sweep(tool, path, roll)` (`recipe::plan`), planned:
/// the rules a cut by a sweep is answered by (pieces, the one arrangement, the shadow, the clip, the
/// reach trim) asked in their order, the sweep built whole by its own road and subtracted where
/// none applies.
pub fn cut_from(blank: &Brep,tool: &Brep,path: &Trajectory,roll: [f64;2],bar: f64,tol: f64) -> Result<Brep,Unbuilt> {
    cut_from_within(blank,tool,path,roll,bar,tol,crate::swept::closed::BUDGET)
}

/// `cut_from` within `budget` (`swept::closed::BUDGET` is `cut_from`'s): the graph planned, each
/// rule's answer and the sweep's own road each metered against it (`swept::closed::metered`).
pub fn cut_from_within(blank: &Brep,tool: &Brep,path: &Trajectory,roll: [f64;2],bar: f64,tol: f64,budget: crate::util::meter::Budget)
    -> Result<Brep,Unbuilt> {
    plan::cut_by_sweep(blank,tool,path,roll,Some(bar),tol,budget)
}
