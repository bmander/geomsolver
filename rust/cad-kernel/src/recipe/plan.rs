//! **A solid graph built by what its root needs** (#1068): a recipe evaluated from its root, each
//! node built under a **request** — `Whole`, or `Within` a region — and each request answered by
//! the first **rule** whose precondition holds, or by the node's own road.
//!
//! **The contract of `Within(R)`**: the solid returned holds the same points as the node's own
//! solid everywhere inside `R`; outside it may hold anything. Requests are handed down by one
//! identity: for any `R` holding `A`, `A − B = A − (B ∩ R)` and `A ∩ B = A ∩ (B ∩ R)`. So a body
//! asked for under `q` asks:
//!
//! | node | its stock, and what goes on it | what cuts it, what bounds it |
//! |---|---|---|
//! | a body's written terms | `q` | `Within` the reach of the body built so far, met with `q` |
//! | a body's late terms (a round's fills and cuts) | `Whole` | `Whole` |
//! | placed, `M·A` | `q` carried back by `M⁻¹` | |
//! | a sweep | its tool `Whole` | |
//! | any other node | what it reads, `Whole` (whole satisfies any request) | |
//!
//! A body with late terms is asked `Whole` by every reader: a round reads the faces its body's
//! written terms make, everywhere. A node any reader asks for `Whole` (`Plan::asks`, read off the
//! graph before anything is built) is built whole, once, and every reader takes that; a node asked
//! only within regions is built within each and kept by (node, region).
//!
//! **The rules** (`Rule`), asked in a fixed order, the first whose precondition holds taken; where
//! a rule declines, the next is asked, and the last is the node's own road (a sweep's, the door's).
//! Two are **fused**: they answer a body's step `A − S` (`S` a sweep, or a placement of one, asked
//! by no reader whole) and never build the operand:
//!
//! 1. `Pieces` — a path of pieces whose tool is of revolution: the sweep over a roll of stretches is
//!    the union of the sweeps over each, and a cut by a union is the cuts in turn (`pieces::cut`).
//! 2. `Arrangement` — any path but one of pieces with a screw among them: the blank and the sweep's
//!    candidates split at once and classified by membership (`closed::arranged_cut`); it declines a
//!    tool the closed class refuses by what it is (`Curved`, `Folded`), which the contact's road
//!    reads below.
//!
//! The rest answer the operand, a sweep asked within a region:
//!
//! 3. `Shadow` — a slide carrying the tool from wholly before the region to wholly past it, read on
//!    boxes: inside the region the sweep is the prism over the tool's shadow along the slide
//!    (`through::within`).
//! 4. `Clip` — a screw, a turn or a slide, the closed class refusing the tool by what it is, the
//!    tool reaching past the cylinder about the motion's axis holding the region: the motion
//!    carries every cylinder about its axis onto itself, so what of the tool lies outside never
//!    enters (`closed::clipped_within`).
//! 5. `ReachTrim` — the same tools: the contact's road, its whole trim where it closes and else its
//!    pieces outside the region's box dropped and the box's faces kept where the sweep holds them
//!    (`closed::contacts_within`). Its first step is the sweep's own road for such a tool, so its
//!    refusal is the node's.
//!
//! **A writer's rules** (`Rules`, #1068 G4) come before all of these, at a body: what reads what
//! the kernel does not know — a drawing's classes of sweep, read off its field and its contacts —
//! answers the body's stock and the steps cutting sweeps it takes, at once, and never builds the
//! stock's node: `Envelope` (a planar sweep's envelope kept), `Region` (a subtraction sweep's
//! region taken) and `Sheet` (the generating class's and the constant twist's sheets, fitted only
//! where they pass through the blank). The steps it leaves go to the rules above, from what it
//! built.
//!
//! Each answer is judged inside its region by its own road, as each judged it when it read a blank
//! (`judge`, the trim's own, the shadow's grid): nothing is built wrong. **The plan with no rule
//! applied** (`Mode::Plain`: every node whole, a sweep by the door and then the Boolean) is always
//! available, and is the oracle the planned build is held to, as sets.
//!
//! A refusal is the value of the node it stopped at (`Refusal`): the node by the name its writer
//! gave it, and the sweep's own refusal (`Unbuilt`, its witness) or the kernel's error. A rule's
//! refusal is not the node's: where every rule declines, the refusal is the node's own road's, the
//! one that names what stops the sweep — the closed class's where the contact's road refuses too.
//! A build past its budget, or judged wrong, is refused as it is.
//!
//! A graph some node of which is built from itself has no order to build it in: it is refused by that
//! node (`cyclic`) before anything is asked or built, since every walk below ends only where the
//! graph does.
//!
//! The plan is deterministic: the order and every precondition read the graph and what is built,
//! never a clock, the same on every run and every core.
use std::collections::{BTreeMap,BTreeSet};
use std::sync::Arc;
use crate::boolean::Op;
use crate::geom::{Rigid,V};
use crate::swept::closed::{self,Reaches,Unbuilt};
use crate::topo::Brep;
use crate::trajectory::Trajectory;
use crate::util::meter::Budget;
use crate::KernelError;
use super::{Body,Fetched,Named,Node,Recipe,Strata,Swept};

/// **How a graph is planned**: the context's (`util::context::Mode`), which a caller sets
/// (`SOLVENT_PLAN=plain` where it reads its environment).
pub use crate::util::context::Mode;

/// **`f` with every graph it builds planned in `mode`** (`Mode::asked`), under this thread's
/// context otherwise: so one program builds a graph both ways, the plan with no rule applied the
/// oracle the planned one is held to.
pub fn in_mode<R>(mode: Mode,f: impl FnOnce() -> R) -> R {
    crate::util::context::current().planning(mode).run(f)
}

/// What a node is asked for: all of it, or the part of it within a region.
#[derive(Clone,Debug)]
pub(crate) enum Request { Whole,Within(Region) }

/// **A region a node is asked within**: the points within every one of its bounds.
#[derive(Clone,Debug,Default)]
pub struct Region { bounds: Vec<Bound> }

/// A bound of a region: a box, or the reach of a solid's material (its own points, which the
/// rules grow by their own margins).
#[derive(Clone,Debug)]
pub enum Bound { Box(V,V),Of(Arc<Brep>) }

impl Region {
    /// The reach of `b`'s material.
    pub fn of(b: Brep) -> Region { Region {bounds:vec![Bound::Of(Arc::new(b))]} }
    /// The box from `lo` to `hi`.
    pub fn boxed(lo: V,hi: V) -> Region { Region {bounds:vec![Bound::Box(lo,hi)]} }
    /// The points within both.
    pub fn met(mut self,other: &Region) -> Region { self.bounds.extend(other.bounds.iter().cloned()); self }
    /// Its bounds.
    pub fn bounds_of(&self) -> &[Bound] { &self.bounds }
    /// Whether its boxes share no point: nothing of any solid lies in it.
    pub(crate) fn empty(&self) -> bool {
        let (lo,hi) = Reaches::bounds(self);
        (0..3).any(|k| !(lo[k] <= hi[k]))
    }
    /// The region carried by `m`: each box by the box of its corners carried (holding it), each
    /// solid moved.
    pub(crate) fn carried(&self,m: &Rigid) -> Region {
        Region {bounds:self.bounds.iter().map(|b| match b {
            Bound::Box(lo,hi) => {
                let (lo,hi) = crate::geom::boxed(&crate::affine::Affine::of_rigid(m),(*lo,*hi));
                Bound::Box(lo,hi)
            }
            Bound::Of(s) => Bound::Of(Arc::new(s.moved(m))),
        }).collect()}
    }
    /// What a cache knows the region by: each box by its corners' bits, each solid by its address
    /// (one plan's: the region holds the solid while the plan keeps what it built within it).
    fn key(&self) -> Vec<[u64;6]> {
        self.bounds.iter().map(|b| match b {
            Bound::Box(lo,hi) => [0,lo[0].to_bits(),lo[1].to_bits(),lo[2].to_bits(),hi[0].to_bits(),hi[1].to_bits() ^ hi[2].to_bits().rotate_left(17)],
            Bound::Of(s) => [1,Arc::as_ptr(s) as usize as u64,0,0,0,0],
        }).collect()
    }
}

impl Reaches for Region {
    /// The box its bounds' boxes share (empty where they share none).
    fn bounds(&self) -> crate::geom::Box3 {
        self.bounds.iter().fold(([f64::NEG_INFINITY;3],[f64::INFINITY;3]),|(lo,hi),b| {
            let (l,h) = match b { Bound::Box(l,h) => (*l,*h),Bound::Of(s) => s.bounds() };
            (std::array::from_fn(|k| lo[k].max(l[k])),std::array::from_fn(|k| hi[k].min(h[k])))
        })
    }
    fn size(&self) -> f64 {
        self.bounds.iter().map(|b| match b { Bound::Box(l,h) => crate::util::space::distance(*l,*h),Bound::Of(s) => s.size() })
            .fold(f64::INFINITY,f64::min)
    }
    fn radial(&self,o: V,z: V) -> f64 {
        self.bounds.iter().map(|b| match b {
            Bound::Box(l,h) => closed::box_radial((*l,*h),o,z),
            Bound::Of(s) => closed::radial_reach(s,o,z),
        }).fold(f64::INFINITY,f64::min)
    }
    fn axial(&self,o: V,z: V) -> [f64;2] {
        self.bounds.iter().map(|b| match b {
            Bound::Box(l,h) => closed::box_axial((*l,*h),o,z),
            Bound::Of(s) => closed::axial_span(s,o,z),
        }).fold([f64::NEG_INFINITY,f64::INFINITY],|[a,b],[c,d]| [a.max(c),b.min(d)])
    }
}

/// **A way to answer a request**, its precondition read before it builds, its identity why its
/// answer meets the request's contract (the module's list, in its order): a writer's three
/// (`Rules`) first, then the kernel's own.
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum Rule { Envelope,Region,Sheet,Pieces,Arrangement,Shadow,Clip,ReachTrim }

/// **Rules a graph's writer brings** (#1068 G4): ways to answer a body that read what the kernel
/// is not handed — a drawing's classes of sweep, admitted against its field (`dispatch::sweep`'s
/// rows their preconditions) — asked of a planned body (`Mode::Planned`) with nothing put on it
/// and no late term, before anything of it is built. `body` answers the body's stock and the steps
/// cutting sweeps it takes, at once (`Brought`), or nothing (`None`): every step it leaves is
/// asked of the kernel's rules in turn, from the body as it left it. Its precondition and its
/// identity are the writer's to state; an answer is the body's stock less the cuts it names, to
/// the graph's tolerance, and its refusal the body's.
pub trait Rules {
    fn body(&self,id: i64,body: &Body) -> Option<Result<Brought,KernelError>>;
}

/// **A body's stock and some of its cuts, answered at once** by a writer's rules: the stock less
/// those cuts, and each cut (a step's operand) with the rule that answered it.
pub struct Brought { pub solid: Brep,pub cuts: Vec<(i64,Rule)> }

/// How a node's request was answered.
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum By {
    /// By the node's own road (a sweep's, the door's).
    Own,
    /// By a rule.
    Rule(Rule),
}

/// **A node built, and how** (`Plan::taken`): its id, whether it was asked within a region, and
/// what answered.
#[derive(Clone,Debug,PartialEq)]
pub struct Taken { pub node: i64,pub within: bool,pub by: By }

/// **A refusal, the value of the node it stopped at** (#1068): the node's id and its name as its
/// writer called it (`Named::called`), and why.
#[derive(Clone,Debug)]
pub struct Refusal { pub node: i64,pub called: String,pub why: Why }

/// Why a node was not built: its sweep's own refusal, with its witness, or the kernel's error.
#[derive(Clone,Debug)]
pub enum Why { Swept(Unbuilt),Kernel(KernelError) }

impl std::fmt::Display for Refusal {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        let why = match &self.why { Why::Swept(u) => crate::swept::closed::said(u),Why::Kernel(e) => e.msg.clone() };
        if self.called.is_empty() { f.write_str(&why) } else { write!(f,"{}: {why}",self.called) }
    }
}

/// A node refused, as the kernel's error: its words as said, a sweep's refusal `Kind::Refused`
/// and the kernel's its own kind, the witness kept, about the node it stopped at.
impl From<Refusal> for KernelError {
    fn from(r: Refusal) -> KernelError {
        let e = match r.why { Why::Swept(u) => KernelError::from(u),Why::Kernel(e) => e };
        let e = if r.called.is_empty() { e } else { e.saying(|m| format!("{}: {m}",r.called)) };
        e.of(crate::About::Node(r.node))
    }
}


/// What a rule did with a request.
enum Answer { Built(Brep),Declined,Refused(Unbuilt) }

/// **A recipe planned and built from its root**: what each node is asked for (`asks`), what each
/// built (whole, and within each region), how each was answered (`taken`), and the strata its
/// bodies made.
pub struct Plan<'r> {
    recipe: &'r Recipe,
    of: BTreeMap<i64,&'r Named>,
    called: BTreeMap<i64,String>,
    mode: Mode,
    floor: f64,
    /// Whether faces are named by their nodes (`FaceOrigin`, a drawing's recipe) or left as the kernel
    /// built them (a graph a Rust program wrote, `graph`).
    named: bool,
    budget: Budget,
    /// Each node's routes (`build`'s naming), read off the graph.
    routes: BTreeMap<i64,(String,BTreeMap<String,String>)>,
    /// Whether some reader asks each node whole (`true`), or only within regions.
    asked: BTreeMap<i64,bool>,
    whole: BTreeMap<i64,Brep>,
    /// What each node built whole by its identity (`recipe::identities`, #1068 G5): one node
    /// however many write it.
    same: BTreeMap<u64,Brep>,
    /// What each node built within a region, by its identity and the region's key.
    within: BTreeMap<(u64,Vec<[u64;6]>),(Region,Brep)>,
    /// A sweep's own road, asked once, by the sweep's identity.
    door: BTreeMap<u64,Result<Brep,Unbuilt>>,
    /// The closed class's refusal of a sweep by what its tool is, where its arrangement declined so.
    closed: BTreeMap<i64,Unbuilt>,
    /// A sweep's arrangement's refusal by anything else, where it declined so: the node's, where its
    /// own road then refuses only by what its tool is (`Plan::swept`).
    declined: BTreeMap<i64,Unbuilt>,
    strata: Strata,
    /// Each node's identity (`recipe::identities`).
    ids: BTreeMap<i64,u64>,
    taken: Vec<Taken>,
    /// The writer's rules, asked of each body first (`Rules`).
    rules: Option<&'r dyn Rules>,
}

impl<'r> Plan<'r> {
    /// `recipe` planned in `mode`, its faces named by their nodes, built to no floor and within the
    /// sweeps' budget (`closed::BUDGET`).
    pub fn new(recipe: &'r Recipe,mode: Mode) -> Plan<'r> {
        let of: BTreeMap<i64,&Named> = recipe.nodes.iter().map(|n| (n.id,n)).collect();
        let called = recipe.nodes.iter().map(|n| (n.id,n.called())).collect();
        let ids = super::identities(recipe);
        let mut plan = Plan {recipe,of,called,mode,floor:0.,named:true,budget:closed::BUDGET,routes:routes(recipe),
            asked:BTreeMap::new(),whole:BTreeMap::new(),same:BTreeMap::new(),within:BTreeMap::new(),door:BTreeMap::new(),
            closed:BTreeMap::new(),declined:BTreeMap::new(),strata:Strata::by(ids.clone()),ids,taken:Vec::new(),rules:None};
        plan.asked = plan.asks();
        plan
    }
    /// The same, its faces left as the kernel built them (no `FaceOrigin` route).
    pub fn unnamed(mut self) -> Plan<'r> { self.named = false; self }
    /// The same, its Booleans never under `floor` (mm).
    pub fn floor(mut self,floor: f64) -> Plan<'r> { self.floor = floor; self }
    /// The same, each sweep's road and each rule's answer metered against `budget`.
    pub fn budget(mut self,budget: Budget) -> Plan<'r> { self.budget = budget; self }
    /// The same, `rules` the writer's, asked of each body before the kernel's (`Rules`).
    pub fn rules(mut self,rules: &'r dyn Rules) -> Plan<'r> { self.rules = Some(rules); self }

    /// **What each node is asked for**, read off the graph before anything is built (the module's
    /// table): from the root, whole; `true` where any reader asks it whole.
    fn asks(&self) -> BTreeMap<i64,bool> {
        let mut asked: BTreeMap<i64,bool> = BTreeMap::new();
        asked.insert(self.recipe.root,true);
        let plain = self.mode == Mode::Plain;
        let ask = |asked: &mut BTreeMap<i64,bool>,id: i64,whole: bool| {
            let w = asked.entry(id).or_insert(whole);
            *w |= whole || plain;
        };
        for n in self.recipe.nodes.iter().rev() {
            let Some(&whole) = asked.get(&n.id) else { continue };
            match &n.node {
                Node::Body(b) => {
                    // a body whose late terms read its faces is asked whole by every reader
                    let whole = whole || !b.is_written();
                    asked.insert(n.id,whole);
                    ask(&mut asked,b.stock,whole);
                    for &x in &b.on { ask(&mut asked,x,whole) }
                    for &x in b.cut.iter().chain(&b.bound) { ask(&mut asked,x,false) }
                    for &x in b.on_late.iter().chain(&b.cut_late) { ask(&mut asked,x,true) }
                }
                Node::Placed {source,..} => ask(&mut asked,*source,whole),
                Node::Swept(s) => ask(&mut asked,s.tool,true),
                node => match reads(node) {
                    Some(ids) => for id in ids { ask(&mut asked,id,true) },
                    // (what reads nodes this walk does not list reads every node before it, whole)
                    None => for m in self.recipe.nodes.iter().take_while(|m| m.id != n.id) { ask(&mut asked,m.id,true) },
                },
            }
        }
        asked
    }

    /// **The root, built** (its request `Whole`).
    pub fn built(&mut self) -> Result<Brep,Refusal> {
        let root = self.recipe.root;
        if !self.of.contains_key(&root) {
            return Err(Refusal {node:root,called:String::new(),why:Why::Kernel(KernelError::failed("recipe: no root"))})
        }
        if let Some(refused) = cyclic(self.recipe,[root]) { return Err(refused) }
        let out = self.eval(root,Request::Whole);
        // (what each node was answered by, where the context says the plan: how a rule's case is found)
        if crate::util::context::says(crate::util::context::Say::Plan) { eprintln!("plan: {:?}",answered(&self.taken)) }
        out
    }

    /// How each node built was answered, in the order they were.
    pub fn taken(&self) -> &[Taken] { &self.taken }

    /// Node `id` built under `request`, kept by it.
    pub(crate) fn eval(&mut self,id: i64,request: Request) -> Result<Brep,Refusal> {
        if let Some(b) = self.whole.get(&id) { return Ok(b.clone()) }
        let identity = self.identity(id);
        // (a node another wrote alike, built whole already)
        if let Some(b) = self.same.get(&identity).cloned() {
            self.whole.insert(id,b.clone());
            return Ok(b)
        }
        let whole = self.asked.get(&id).copied().unwrap_or(true);
        let mut request = if whole { Request::Whole } else { request };
        if let Request::Within(r) = &request { if r.empty() { return Ok(Brep::default()) } }
        let named = *self.of.get(&id).ok_or_else(|| self.refusal(id,Why::Kernel(KernelError::failed("recipe: a node read before it is written"))))?;
        // (what a region does not narrow is built whole, once, whatever region its readers ask)
        if !self.narrows(id) { request = Request::Whole }
        if let Request::Within(r) = &request {
            if let Some((_,b)) = self.within.get(&(identity,r.key())) { return Ok(b.clone()) }
        }
        let b = self.node(named,&request)?;
        let b = if self.named { self.name(named,b) } else { b };
        match request {
            Request::Whole => { self.whole.insert(id,b.clone()); self.same.insert(identity,b.clone()); }
            Request::Within(r) => { self.within.insert((identity,r.key()),(r,b.clone())); }
        }
        Ok(b)
    }

    /// Whether node `id` built within a region can be less than it whole: a body, a sweep, a
    /// placement of either.
    fn narrows(&self,id: i64) -> bool {
        match self.of.get(&id).map(|n| &n.node) {
            Some(Node::Body(_) | Node::Swept(_)) => true,
            Some(Node::Placed {source,..}) => self.narrows(*source),
            _ => false,
        }
    }

    /// Node `id`'s identity, else its id.
    fn identity(&self,id: i64) -> u64 { self.ids.get(&id).copied().unwrap_or(id as u64) }

    fn refusal(&self,id: i64,why: Why) -> Refusal { Refusal {node:id,called:self.called.get(&id).cloned().unwrap_or_default(),why} }

    /// Node `n` built under `request`, unnamed.
    fn node(&mut self,n: &'r Named,request: &Request) -> Result<Brep,Refusal> {
        let id = n.id;
        let kernel = |plan: &Plan,e: KernelError| plan.refusal(id,Why::Kernel(e));
        match &n.node {
            Node::Body(b) => self.body(id,b,request),
            Node::Placed {source,matrix} => {
                let m = Rigid::from_rows(matrix);
                // (a region holds solids, which a reflection does not move: asked whole there)
                let carried = match request {
                    Request::Within(r) if !m.reflects() => Request::Within(r.carried(&m.inverse())),
                    _ => Request::Whole,
                };
                self.eval(*source,carried)?.placed(&m).map_err(|e| kernel(self,e))
            }
            Node::Swept(s) => self.swept(id,s,request),
            node => {
                let ids: Vec<i64> = match reads(node) {
                    Some(ids) => ids,
                    None => self.recipe.nodes.iter().take_while(|m| m.id != id).map(|m| m.id).collect(),
                };
                for x in ids { self.eval(x,Request::Whole)?; }
                let mut strata = std::mem::take(&mut self.strata);
                let built = node.built_among(&self.whole,&self.called,self.floor,&mut strata);
                self.strata = strata;
                self.taken.push(Taken {node:id,within:false,by:By::Own});
                built.map_err(|e| kernel(self,e))
            }
        }
    }

    /// A body under `request`: its stock asked as the body is, what goes on it so, what cuts or
    /// bounds it within the reach of the body built so far (met with the request), a cut by a sweep
    /// asked of the fused rules first; its late terms whole.
    fn body(&mut self,id: i64,b: &'r Body,request: &Request) -> Result<Brep,Refusal> {
        // the writer's rules first, where they read the body: its stock and the cuts they take
        let brought = match (self.mode,self.rules) {
            (Mode::Planned,Some(rules)) if b.on.is_empty() && b.is_written() =>
                rules.body(id,b).transpose().map_err(|e| self.refusal(id,Why::Kernel(e)))?,
            _ => None,
        };
        // (and the body walked over the cuts they left)
        let (mut stocked,left) = match brought {
            Some(Brought {solid,cuts}) => {
                for &(x,rule) in &cuts { self.taken.push(Taken {node:x,within:false,by:By::Rule(rule)}) }
                let cut = b.cut.iter().copied().filter(|x| !cuts.iter().any(|(c,_)| c == x)).collect();
                (Some(solid),Some(Body {cut,..b.clone()}))
            }
            None => (None,None),
        };
        let b = left.as_ref().unwrap_or(b);
        let called = self.called.clone();
        let floor = self.floor;
        let mut strata = std::mem::take(&mut self.strata);
        let request = request.clone();
        let out = {
            let cell = std::cell::RefCell::new(&mut *self);
            let mut stock = || match stocked.take() {
                Some(solid) => Ok(solid),
                None => cell.borrow_mut().eval(b.stock,request.clone()).map_err(Failed::Refused),
            };
            let mut fetch = |x: i64,op: Op,solid: Option<&Brep>| -> Result<Fetched<'static>,Failed> {
                cell.borrow_mut().operand(id,x,op,solid,&request).map_err(Failed::Refused)
            };
            super::body_by(b,&called,floor,&mut strata,&mut stock,&mut fetch)
        };
        self.strata = strata;
        let out = out.map_err(|e| match e { Failed::Refused(r) => r,Failed::Kernel(e) => self.refusal(id,Why::Kernel(e)) });
        if out.is_ok() { self.taken.push(Taken {node:id,within:matches!(request,Request::Within(_)),by:By::Own}) }
        out
    }

    /// Operand `x` of body `id`'s step `op`, the body so far `solid`, the body asked under `request`;
    /// `Fetched::Asks` where no body is given and the operand is read of it.
    fn operand(&mut self,id: i64,x: i64,op: Op,solid: Option<&Brep>,request: &Request) -> Result<Fetched<'static>,Refusal> {
        if op == Op::Union { return Ok(Fetched::Operand(std::borrow::Cow::Owned(self.eval(x,request.clone())?))) }
        // (the body so far a region only where the operand is asked within one and can be narrowed; a
        // sweep a fused rule reads is both, `fused`)
        if self.asked.get(&x).copied().unwrap_or(true) || !self.narrows(x) {
            return Ok(Fetched::Operand(std::borrow::Cow::Owned(self.eval(x,Request::Whole)?)))
        }
        let Some(solid) = solid else { return Ok(Fetched::Asks) };
        if self.mode == Mode::Planned && op == Op::Cut {
            if let Some(done) = self.fused(id,x,solid)? { return Ok(Fetched::Done(done)) }
        }
        let mut region = Region::of(solid.clone());
        if let Request::Within(r) = request { region = region.met(r) }
        Ok(Fetched::Operand(std::borrow::Cow::Owned(self.eval(x,Request::Within(region))?)))
    }

    /// **The fused rules** at body `body`'s step cutting `x` from `solid`: where `x` is a sweep, or a
    /// chain of placements ending in one, none of them asked whole by any reader — the body so far
    /// carried back into the sweep's frame, the rules asked there, and the answer carried out again
    /// (a rigid motion moves both sides of the step alike). `None` where none applies.
    fn fused(&mut self,body: i64,x: i64,solid: &Brep) -> Result<Option<Brep>,Refusal> {
        let mut at = x;
        let mut m: Option<Rigid> = None;
        let s = loop {
            if self.asked.get(&at).copied().unwrap_or(true) || self.whole.contains_key(&at) { return Ok(None) }
            match &self.of.get(&at).map(|n| &n.node) {
                Some(Node::Placed {source,matrix}) => {
                    let p = Rigid::from_rows(matrix);
                    // a reflected sweep's rules are asked of no solid carried into its frame
                    if p.reflects() { return Ok(None) }
                    // (the inner placement first, then those outside it)
                    m = Some(match m { None => p,Some(q) => p.then(&q) });
                    at = *source;
                }
                Some(Node::Swept(s)) => break s,
                _ => return Ok(None),
            }
        };
        let tool = self.eval(s.tool,Request::Whole)?;
        let tool = if self.named { self.tool_named(&tool,s.tool,x) } else { tool };
        let blank = match &m { Some(m) => std::borrow::Cow::Owned(solid.moved(&m.inverse())),None => std::borrow::Cow::Borrowed(solid) };
        let bar = s.bar.unwrap_or_else(|| crate::swept::door::bar(&tool));
        for rule in [Rule::Pieces,Rule::Arrangement] {
            let answer = match rule {
                Rule::Pieces => self.metered_option(|| crate::swept::pieces::cut(&blank,&tool,&s.path,s.roll,bar,s.tol)),
                Rule::Arrangement if closed::united_path(&s.path) => Answer::Declined,
                Rule::Arrangement => match self.metered(|| closed::arranged_cut(&blank,&tool,&s.path,s.roll,bar,s.tol)) {
                    Answer::Refused(u @ (Unbuilt::Curved {..} | Unbuilt::Folded {..})) => { self.closed.insert(at,u); Answer::Declined }
                    Answer::Refused(u) if !matches!(u,Unbuilt::Budget {..} | Unbuilt::Wrong {..}) => {
                        if crate::debug() { eprintln!("plan: the arrangement declined ({u:?}): the operand asked") }
                        self.declined.insert(at,u);
                        Answer::Declined
                    }
                    a => a,
                },
                _ => unreachable!("a fused rule"),
            };
            match answer {
                Answer::Built(b) => {
                    self.taken.push(Taken {node:x,within:true,by:By::Rule(rule)});
                    if crate::debug() { eprintln!("plan: `{}` less `{}` by {rule:?}",self.called_of(body),self.called_of(x)) }
                    return Ok(Some(match &m { Some(m) => b.moved(m),None => b }))
                }
                Answer::Declined => {}
                Answer::Refused(u) => return Err(self.refusal(x,Why::Swept(u))),
            }
        }
        Ok(None)
    }

    fn called_of(&self,id: i64) -> String { self.called.get(&id).cloned().unwrap_or_default() }

    /// A sweep under `request`: within a region, the operand rules in their order; else, or where
    /// none applies, its own road (the door), asked once.
    fn swept(&mut self,id: i64,s: &'r Swept,request: &Request) -> Result<Brep,Refusal> {
        let tool = self.eval(s.tool,Request::Whole)?;
        let bar = s.bar.unwrap_or_else(|| crate::swept::door::bar(&tool));
        if let (Mode::Planned,Request::Within(r)) = (self.mode,request) {
            // the closed class's refusal by what the tool is (as the arrangement declined it, or read
            // off the tool and the motion under a constant twist), read once
            let refused = match self.closed.get(&id) {
                Some(u) => Some(u.clone()),
                None if s.path.screw().is_some() => closed::reads(&tool,&s.path).err()
                    .filter(|u| matches!(u,Unbuilt::Curved {..} | Unbuilt::Folded {..})),
                None => None,
            };
            // under a constant twist, the contact's road's tools
            let contact = s.path.screw().is_some() && refused.is_some();
            // whether its sheet folds: past a fold the contact's image in the shadow's plane turns at
            // cusps, which the shadow's fitted pieces do not hold to its bar
            let folded = matches!(refused,Some(Unbuilt::Folded {..}));
            for rule in [Rule::Shadow,Rule::Clip,Rule::ReachTrim] {
                let answer = match rule {
                    Rule::Shadow if folded => Answer::Declined,
                    Rule::Shadow => self.metered_option(|| crate::swept::through::within(r,&tool,&s.path,s.roll,bar,s.tol)),
                    Rule::Clip if contact => self.metered_option(|| closed::clipped_within(&tool,&s.path,s.roll,bar,s.tol,r)),
                    Rule::ReachTrim if contact => match self.metered(|| closed::contacts_within(&tool,&s.path,s.roll,bar,s.tol,Some(r))) {
                        // (its first step the sweep's own road for such a tool: its refusal the node's)
                        Answer::Refused(u) if !matches!(u,Unbuilt::Budget {..} | Unbuilt::Wrong {..}) => {
                            if crate::debug() { eprintln!("plan: the contact's road refused too: {u:?}") }
                            Answer::Refused(refused.clone().unwrap_or(u))
                        }
                        a => a,
                    },
                    _ => Answer::Declined,
                };
                match answer {
                    Answer::Built(b) => {
                        self.taken.push(Taken {node:id,within:true,by:By::Rule(rule)});
                        return Ok(b)
                    }
                    Answer::Declined => {}
                    Answer::Refused(u) => return Err(self.refusal(id,Why::Swept(u))),
                }
            }
        }
        let budget = self.budget;
        let built = self.door.entry(self.identity(id)).or_insert_with(|| door(&tool,s,budget)).clone();
        self.taken.push(Taken {node:id,within:false,by:By::Own});
        // (its own road refusing by what the tool is, where its arrangement with the blank read
        // further and refused by something else: that refusal the node's, not the tool's kind)
        built.map_err(|u| {
            let u = match (u,self.declined.get(&id)) {
                (Unbuilt::Curved {..} | Unbuilt::Folded {..},Some(d)) => d.clone(),
                (u,_) => u,
            };
            self.refusal(id,Why::Swept(u))
        })
    }

    /// A rule's answer, metered against the plan's budget: built, or refused.
    fn metered(&self,f: impl FnOnce() -> Result<Brep,Unbuilt>) -> Answer {
        match closed::metered(self.budget,f) { Ok(b) => Answer::Built(b),Err(u) => Answer::Refused(u) }
    }

    /// A rule's answer that may not apply (`None`): declined then, and where it refuses by what it
    /// reads; a build past its budget or judged wrong refused as it is.
    fn metered_option(&self,f: impl FnOnce() -> Option<Result<Brep,Unbuilt>>) -> Answer {
        // (a rule that does not apply answers `Motion`, declined as any other refusal by what it reads)
        match closed::metered(self.budget,|| f().unwrap_or(Err(Unbuilt::Motion))) {
            Ok(b) => Answer::Built(b),
            Err(u @ (Unbuilt::Budget {..} | Unbuilt::Wrong {..})) => Answer::Refused(u),
            Err(_) => Answer::Declined,
        }
    }

    /// The tool of the sweep `x` reaches (through its placements) with its faces named as that
    /// sweep's would be (`name`): under the key of the outermost placement, each its tool face's
    /// own name — so a fused rule's faces from the tool read as the plain plan's.
    fn tool_named(&self,tool: &Brep,tool_id: i64,x: i64) -> Brep {
        let key = self.of.get(&x).map_or(String::new(),|n| n.name.clone());
        let tool_key = self.of.get(&tool_id).map_or(String::new(),|n| n.name.clone());
        let mut tool = tool.clone();
        tool.rename_faces(|_,name| {
            let (of,face) = name.parts();
            if of == tool_key {
                let own = if face.is_empty() { of.to_string() } else { face.to_string() };
                *name = crate::topo::FaceOrigin::under(key.clone(),own);
            }
        });
        tool
    }

    /// `b`, built for node `n`, its faces named by `n` ([`crate::topo::FaceOrigin`]): a primitive's
    /// by the node's name, a placement's copies by the placement and the route to the primitive in
    /// its source, a sweep's by the sweep and its tool's face — the walk
    /// `solid::document::operand_primitives` makes over the solids, made over the nodes, so the
    /// names are `solid::exact`'s.
    fn name(&self,n: &Named,mut b: Brep) -> Brep {
        match &n.node {
            Node::Lowered(_) | Node::Body(_) => {}
            Node::Placed {source,..} => {
                let source = self.routes.get(source).map(|(_,p)| p);
                b.rename_faces(|_,name| {
                    let (of,face) = name.parts();
                    let path = source.and_then(|p| p.get(of)).map_or(of,String::as_str);
                    *name = crate::topo::FaceOrigin::under(super::placed_name(&n.name,path),face);
                });
            }
            Node::Swept(_) => b.rename_faces(|_,name| {
                let (of,face) = name.parts();
                if of != n.name {
                    let own = if face.is_empty() { of.to_string() } else { face.to_string() };
                    *name = crate::topo::FaceOrigin::under(n.name.clone(),own);
                }
            }),
            _ => b.rename_faces(|_,name| {
                let face = name.joined();
                *name = crate::topo::FaceOrigin::under(n.name.clone(),face);
            }),
        }
        b
    }
}

/// What a body's step can fail by in a plan: an operand's refusal, its own node's, or the kernel's
/// error in the step itself.
enum Failed { Refused(Refusal),Kernel(KernelError) }

impl From<KernelError> for Failed { fn from(e: KernelError) -> Failed { Failed::Kernel(e) } }
impl From<Refusal> for Failed { fn from(r: Refusal) -> Failed { Failed::Refused(r) } }

/// **Each node's routes** (`Recipe::build`'s naming): a primitive's own name, a body's the routes of
/// its operands through the steps it names them by, a placement's its source's one step further on.
fn routes(recipe: &Recipe) -> BTreeMap<i64,(String,BTreeMap<String,String>)> {
    let mut routes: BTreeMap<i64,(String,BTreeMap<String,String>)> = BTreeMap::new();
    for Named {id,name,node,..} in &recipe.nodes {
        let mut own = BTreeMap::new();
        match node {
            Node::Lowered(_) => {}
            Node::Body(body) => for id in std::iter::once(&body.stock).chain(body.sets().into_iter().flat_map(|(_,l)| l)) {
                let Some((operand,paths)) = routes.get(id) else { continue };
                // the step the body names it by, else its name whole
                let short = body.steps.get(id).map_or(operand.as_str(),String::as_str);
                for (primitive,path) in paths {
                    // a swept solid's own sweep, split off as its stock, adds no step
                    let route = if operand == name { path.clone() } else { super::placed_name(short,path) };
                    own.entry(primitive.clone()).or_insert(route);
                }
            },
            Node::Placed {source,..} => for path in routes.get(source).into_iter().flat_map(|(_,p)| p.values()) {
                own.insert(super::placed_name(name,path),path.clone());
            },
            _ => { own.insert(name.to_string(),String::new()); }
        }
        routes.insert(*id,(name.clone(),own));
    }
    routes
}

/// The nodes node `n` reads as it is built, where this walk knows them; `None` where it reads nodes
/// no field lists. A lowered region reads what its pieces do and the terms of the stratum it rolls
/// a ball against.
pub fn reads(n: &Node) -> Option<Vec<i64>> {
    let all = |pieces: &mut dyn Iterator<Item = &Node>| -> Option<Vec<i64>> {
        let mut out = Vec::new();
        for p in pieces { out.extend(reads(p)?); }
        Some(out)
    };
    Some(match n {
        Node::Prism {..} | Node::Revolve {..} | Node::Hull {..} | Node::Sewn {..} | Node::Canal {..} | Node::Family(_)
        | Node::Carried {..} | Node::Given(_) => Vec::new(),
        Node::Placed {source,..} => vec![*source],
        Node::Through {uses,..} | Node::Half {uses,..} | Node::Endless {uses,..} => uses.iter().flat_map(|u| u.sources.iter().copied()).collect(),
        Node::Body(b) => std::iter::once(&b.stock).chain(b.sets().into_iter().flat_map(|(_,l)| l)).copied().collect(),
        Node::Grown {body,pieces} => { let mut out = all(&mut pieces.iter())?; out.push(*body); out }
        Node::Region(kept) => all(&mut kept.iter().map(|k| &k.node))?,
        Node::Glued(pieces) => all(&mut pieces.iter())?,
        Node::Swept(s) => vec![s.tool],
        Node::Offset {body,..} => reads(body)?,
        Node::Lowered(l) => {
            let mut out = all(&mut l.pieces.iter().map(|p| &p.node))?;
            out.extend(l.stratum.iter().flat_map(|b| std::iter::once(&b.stock).chain(b.sets().into_iter().flat_map(|(_,l)| l)).copied()));
            out
        }
    })
}

/// **A node built from itself**, met by walking down from `from` through what each node reads
/// (`reads`), as a refusal about it: the node by the name its writer gave it — the first of the
/// cycle's with one — and the others it is built through, in order, the first few of a long cycle. `None` where every node met has
/// what it reads before it. The walk keeps its own stack, so a graph of any depth is read.
pub fn cyclic(recipe: &Recipe,from: impl IntoIterator<Item = i64>) -> Option<Refusal> {
    let of: BTreeMap<i64,(usize,&Named)> = recipe.nodes.iter().enumerate().map(|(k,n)| (n.id,(k,n))).collect();
    let next = |id: i64| -> Vec<i64> {
        let Some(&(k,n)) = of.get(&id) else { return Vec::new() };
        reads(&n.node).unwrap_or_else(|| recipe.nodes[..k].iter().map(|m| m.id).collect())
    };
    let called = |id: i64| of.get(&id).map_or(String::new(),|(_,n)| n.called());
    // the path walked down, each node with what it reads that is not walked yet; and every node met
    let mut path: Vec<(i64,Vec<i64>)> = Vec::new();
    let (mut met,mut on): (BTreeSet<i64>,BTreeSet<i64>) = Default::default();
    for start in from {
        if !met.insert(start) { continue }
        on.insert(start);
        path.push((start,next(start)));
        while let Some((id,left)) = path.last_mut() {
            let Some(x) = left.pop() else { on.remove(id); path.pop(); continue };
            if on.contains(&x) {
                let at = path.iter().position(|(n,_)| *n == x).expect("a node on the path");
                let mut cycle: Vec<i64> = path[at..].iter().map(|(n,_)| *n).collect();
                let first = cycle.iter().position(|&n| !called(n).is_empty()).unwrap_or(0);
                cycle.rotate_left(first);
                let through: Vec<String> = cycle[1..].iter().map(|&n| called(n)).filter(|c| !c.is_empty()).collect();
                let more = through.len().saturating_sub(4);
                let mut through = through[..through.len()-more].join(", ");
                if !through.is_empty() { through.insert_str(0,", through "); }
                if more > 0 { through.push_str(&format!(" and {more} more")); }
                return Some(Refusal {node:cycle[0],called:called(cycle[0]),
                    why:Why::Kernel(KernelError::failed(format!("recipe: it is built from itself{through}")))})
            }
            if met.insert(x) { on.insert(x); path.push((x,next(x))) }
        }
    }
    None
}

/// **A sweep's own road** (the door's): the closed solid its tool sweeps, whole, metered against
/// `budget`, membership read at the sweep's bar or the door's (`door::bar`).
pub(crate) fn door(tool: &Brep,s: &Swept,budget: Budget) -> Result<Brep,Unbuilt> {
    if tool.faces().is_empty() { return Err(Unbuilt::failed("the tool has no face")) }
    let bar = s.bar.unwrap_or_else(|| crate::swept::door::bar(tool));
    closed::closed_within(tool,&s.path,s.roll,bar,s.tol,budget)
}

/// **`blank` less the sweep of `tool` under `path` over `roll`**, as a graph planned in the mode
/// asked (`Mode::asked`): `graph::cut_from`'s, and so the drawing's road's. Membership read
/// at `bar` (none: the door's).
pub(crate) fn cut_by_sweep(blank: &Brep,tool: &Brep,path: &Trajectory,roll: [f64;2],bar: Option<f64>,tol: f64,budget: Budget)
    -> Result<Brep,Unbuilt> {
    let recipe = cut_recipe(blank,tool,path,roll,bar,tol);
    let mut plan = Plan::new(&recipe,Mode::asked()).unnamed().budget(budget);
    plan.built().map_err(|r| match r.why { Why::Swept(u) => u,Why::Kernel(e) => Unbuilt::Failed(e) })
}

/// The graph `blank − sweep(tool, path, roll)`: the blank and the tool as leaves (`Given`), the
/// sweep, and the body cutting it (nodes 0 to 3, the body the root).
pub fn cut_recipe(blank: &Brep,tool: &Brep,path: &Trajectory,roll: [f64;2],bar: Option<f64>,tol: f64) -> Recipe {
    let leaf = |id: i64,name: &str,b: &Brep| Named {id,name:name.into(),said:None,
        node:Node::Given(super::Given::of(Arc::new(b.clone())))};
    Recipe {root:3,nodes:vec![leaf(0,"blank",blank),leaf(1,"tool",tool),
        Named {id:2,name:"swept".into(),said:None,node:Node::Swept(Swept {tool:1,path:path.clone(),roll,bar,tol})},
        Named {id:3,name:"cut".into(),said:None,node:Node::Body(Body {stock:0,cut:vec![2],floor:tol,..Default::default()})}]}
}

/// A digest of what a B-rep is (its `Debug` text, which writes each number so it reads back
/// exactly, hashed as it is written): the identity of a leaf (`Given`).
pub(crate) fn digest(b: &Brep) -> u64 {
    use std::fmt::Write;
    use std::hash::Hasher;
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let _ = write!(super::Hashing(&mut h),"{b:?}");
    h.finish()
}

/// Which nodes a plan built, as sets of ids by how each was answered: a test's reading of
/// `Plan::taken`.
pub fn answered(taken: &[Taken]) -> BTreeMap<By,BTreeSet<i64>> {
    let mut out: BTreeMap<By,BTreeSet<i64>> = BTreeMap::new();
    for t in taken { out.entry(t.by).or_default().insert(t.node); }
    out
}

