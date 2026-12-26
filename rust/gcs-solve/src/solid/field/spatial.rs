//! Immutable spatial composition of analytic material fields.
use super::{min,max,union_support,intersection_support,Error,I,V,RevolvedField,ExtrudedField,RegionField,BuiltField,SweptField,OperandId};
use crate::motion::{Family,MotionBounds};
use super::adf::{Adf,Resolution};
use super::memo::Memo;
use crate::interval::minimum::{self,Options};
use std::{collections::HashMap,sync::Arc};

type Cache = HashMap<(usize,[[u64;2];3]),I>;

#[derive(Clone,Debug)]
pub(super) enum Node {
    Revolved(RevolvedField),
    Extruded(ExtrudedField),
    Region(RegionField),
    Built(BuiltField),
    /// A sweep, as the tool of another (#1548).
    Swept(SweptField),
    Transformed {source:SpatialField,pose:MotionBounds},
    Union(SpatialField,SpatialField),
    Intersection(SpatialField,SpatialField),
    Difference(SpatialField,SpatialField),
}

/// A continuous one-Lipschitz field in world coordinates. Material means
/// closure({f<0}), not the entire zero set. Booleans need not remain distances.
/// Clones share immutable geometry. Spatial expression depth is limited to 64;
/// each revolved or extruded leaf also enforces the planar field's own depth limit.
/// Whether any node is reached by more than one path is decided once, when the
/// node is made: `bounds` is asked it on every roll of every sweep query. So is how many
/// leaves it has as a reading numbers them (`leaves`): a Boolean's second operand's are
/// numbered on from its first's, whatever point is read.
///
/// **A field read by a search is cached for a mesher** (#961): where a leaf of it is read by a
/// nearest-point search (`RegionField::searched`: a round over a body's faces, read point by point
/// because its exact build was refused; `BuiltField::searched`: a boundary with a fitted wall), a mesher's reads at a resolution (`Source::Cached`) come
/// from an adaptive distance field over the whole of it (`cached`), as a sweep's do: exact at the
/// octree's corners, refined only where the surface may pass and to the resolution the pass needs,
/// so the searches a surface costs follow the facets drawn rather than every value and gradient
/// the refinement asks.  Kept with the field, so its clones share it.
#[derive(Clone,Debug)]
pub struct SpatialField {node:Arc<Node>,depth:u8,shares:bool,leaves:usize,swept:usize,searched:bool,adfs:Arc<Memo<[u64;3],Adf>>}

impl From<RevolvedField> for SpatialField {
    fn from(source: RevolvedField) -> Self { Self {node:Arc::new(Node::Revolved(source)),depth:1,shares:false,leaves:1,swept:0,searched:false,adfs:Default::default()} }
}
impl From<ExtrudedField> for SpatialField {
    fn from(source: ExtrudedField) -> Self { Self {node:Arc::new(Node::Extruded(source)),depth:1,shares:false,leaves:1,swept:0,searched:false,adfs:Default::default()} }
}
impl From<RegionField> for SpatialField {
    fn from(source: RegionField) -> Self {
        let searched = source.searched();
        Self {node:Arc::new(Node::Region(source)),depth:1,shares:false,leaves:1,swept:0,searched,adfs:Default::default()}
    }
}
impl From<BuiltField> for SpatialField {
    fn from(source: BuiltField) -> Self {
        let searched = source.searched();
        Self {node:Arc::new(Node::Built(source)),depth:1,shares:false,leaves:1,swept:0,searched,adfs:Default::default()}
    }
}
/// A sweep as a leaf, its own source's leaves numbered as its own: read by the search over its roll
/// at every point asked, and over a box by the interval search over the whole of it, never by poses
/// sampled of it. Made for a sweep's tool (`MaterialField::tool`) and nothing else: a body's swept
/// material is a `MaterialField`.
impl From<SweptField> for SpatialField {
    fn from(source: SweptField) -> Self {
        let (leaves,swept) = (source.source().leaf_count(),source.sweeps());
        Self {node:Arc::new(Node::Swept(source)),depth:1,shares:false,leaves,swept,searched:false,adfs:Default::default()}
    }
}

impl SpatialField {
    /// Conservative support of all regularized material. No query domain is
    /// supplied by the caller; unknown supports remain explicit.
    pub fn support_bounds(&self) -> Result<Option<V>,Error> {
        self.support(&mut HashMap::new())
    }
    fn support(&self,cache: &mut HashMap<usize,Option<V>>) -> Result<Option<V>,Error> {
        let key = Arc::as_ptr(&self.node) as usize;
        if let Some(value) = cache.get(&key) { return Ok(*value); }
        let value = match self.node.as_ref() {
            Node::Revolved(source) => source.support_bounds()?,
            Node::Extruded(source) => source.support_bounds()?,
            Node::Region(source) => source.support_bounds()?,
            Node::Built(source) => source.support_bounds()?,
            Node::Swept(source) => source.support_bounds()?,
            Node::Transformed {source,pose} => source.support(cache)?.map(|b| pose.point(b)).transpose()?,
            Node::Union(a,b) => union_support(a.support(cache)?,b.support(cache)?),
            Node::Intersection(a,b) => intersection_support(a.support(cache)?,b.support(cache)?),
            Node::Difference(a,_) => a.support(cache)?,
        };
        cache.insert(key,value);
        Ok(value)
    }
    fn made(node: Node,depth: u8) -> Result<Self,Error> {
        if depth > 64 { return Err(Error::OutsideDomain); }
        let leaves = match &node {
            Node::Revolved(_) | Node::Extruded(_) | Node::Region(_) | Node::Built(_) => 1,
            Node::Swept(source) => source.source().leaf_count(),
            Node::Transformed {source,..} => source.leaves,
            Node::Union(a,b) | Node::Intersection(a,b) | Node::Difference(a,b) => a.leaves+b.leaves,
        };
        let searched = match &node {
            Node::Revolved(_) | Node::Extruded(_) | Node::Region(_) | Node::Built(_) | Node::Swept(_) => false,
            Node::Transformed {source,..} => source.searched,
            Node::Union(a,b) | Node::Intersection(a,b) | Node::Difference(a,b) => a.searched || b.searched,
        };
        let swept = match &node {
            Node::Revolved(_) | Node::Extruded(_) | Node::Region(_) | Node::Built(_) => 0,
            Node::Swept(source) => source.sweeps(),
            Node::Transformed {source,..} => source.swept,
            Node::Union(a,b) | Node::Intersection(a,b) | Node::Difference(a,b) => a.swept.max(b.swept),
        };
        let mut field = Self {node:Arc::new(node),depth,shares:false,leaves,swept,searched,adfs:Default::default()};
        field.shares = field.shares_nodes();
        Ok(field)
    }

    /// Apply one fixed pose of the supplied solved motion. A point parameter
    /// defines one mathematical rigid transform, even though its stored matrix
    /// is enclosed by intervals. A range of poses is a different operation.
    pub fn transformed(self,under: &Family,at: f64) -> Result<Self,Error> {
        self.posed(under.bounds(I::point(at)?)?)
    }
    /// The same material where `pose` puts it, a motion or a reflection.
    pub(crate) fn posed(self,pose: MotionBounds) -> Result<Self,Error> {
        let depth = self.depth+1;
        Self::made(Node::Transformed {source:self,pose},depth)
    }

    fn combine(self,other: Self,make: impl FnOnce(Self,Self)->Node) -> Result<Self,Error> {
        let depth = self.depth.max(other.depth)+1;
        Self::made(make(self,other),depth)
    }
    pub fn union(self,other: Self) -> Result<Self,Error> { self.combine(other,Node::Union) }
    pub fn intersection(self,other: Self) -> Result<Self,Error> { self.combine(other,Node::Intersection) }
    pub fn difference(self,other: Self) -> Result<Self,Error> {
        // Regularized CSG identity A - (A - B) = A intersect B. The raw min/max
        // expression leaves zeros on A's discarded boundary, arbitrarily far
        // from the intersection. A subsequent sweep cannot separate those zeros
        // from material. Only shared immutable nodes establish this identity;
        // no sampled geometry or approximate coefficient comparison is involved.
        if let Node::Difference(a,b) = other.node.as_ref() {
            if Arc::ptr_eq(&self.node,&a.node) { return self.intersection(b.clone()); }
        }
        self.combine(other,Node::Difference)
    }

    /// The field at a point in plain floating point, from the midpoints of
    /// every enclosed coefficient and pose: a reading for tests against a
    /// tolerance far wider than the enclosures' widths (is this point of a
    /// face on the tool's boundary, which side of it is material), never an
    /// interval claim. Shared nodes are simply evaluated again.
    pub fn value(&self,p: [f64;3]) -> f64 {
        match self.node.as_ref() {
            Node::Revolved(source) => source.value(p),
            Node::Extruded(source) => source.value(p),
            Node::Region(source) => source.value(p),
            Node::Built(source) => source.value(p),
            Node::Swept(source) => source.value(p,[0.;2]),
            Node::Transformed {source,pose} => source.value(pose.inverse_point_mid(p)),
            Node::Union(a,b) => a.value(p).min(b.value(p)),
            Node::Intersection(a,b) => a.value(p).max(b.value(p)),
            Node::Difference(a,b) => a.value(p).max(-b.value(p)),
        }
    }

    /// `value(p)`, a sweep in it found to a length, or a share of its
    /// own value where that is coarser.
    pub(super) fn value_to(&self,p: [f64;3],accuracy: [f64;2]) -> f64 {
        if self.swept == 0 { return self.value(p); }
        match self.node.as_ref() {
            Node::Swept(source) => source.value(p,accuracy),
            Node::Transformed {source,pose} => source.value_to(pose.inverse_point_mid(p),accuracy),
            Node::Union(a,b) => a.value_to(p,accuracy).min(b.value_to(p,accuracy)),
            Node::Intersection(a,b) => a.value_to(p,accuracy).max(b.value_to(p,accuracy)),
            Node::Difference(a,b) => a.value_to(p,accuracy).max(-b.value_to(p,accuracy)),
            _ => self.value(p),
        }
    }

    /// `value(p)` where it is between `lo` and `hi`, and elsewhere a number on its side of them, no
    /// farther past than it is: a Boolean's second operand asked only for what the first leaves
    /// open, and a region's terms (`RegionField::value_under`) no further than settles them.  A
    /// round cut from a body is searched for only where it may be nearer than the body's own
    /// boundary.
    pub fn within(&self,p: [f64;3],lo: f64,hi: f64) -> f64 {
        match self.node.as_ref() {
            Node::Revolved(_) | Node::Extruded(_) | Node::Built(_) | Node::Swept(_) => self.value(p),
            Node::Region(source) => source.value_under(p,hi),
            Node::Transformed {source,pose} => source.within(pose.inverse_point_mid(p),lo,hi),
            Node::Union(a,b) => {
                let x = a.within(p,lo,hi);
                if x <= lo { x } else { x.min(b.within(p,lo,hi.min(x))) }
            }
            Node::Intersection(a,b) => {
                let x = a.within(p,lo,hi);
                if x >= hi { x } else { x.max(b.within(p,lo.max(x),hi)) }
            }
            Node::Difference(a,b) => {
                let x = a.within(p,lo,hi);
                if x >= hi { x } else { x.max(-b.within(p,-hi,-lo.max(x))) }
            }
        }
    }

    /// A number with `value(p)`'s sign, a region's terms read no further than settles it
    /// (`RegionField::sign`).
    pub fn sign(&self,p: [f64;3]) -> f64 {
        match self.node.as_ref() {
            Node::Region(source) => source.sign(p),
            Node::Swept(source) => source.query(p,&super::Query::sign(),f64::INFINITY,&mut None,0).value,
            _ => self.value(p),
        }
    }

    /// The field at a point enclosed as far as its sign asks (`RegionField::side_bounds`), where it
    /// is a region alone.
    pub fn side_bounds(&self,p: [f64;3]) -> Option<[f64;2]> {
        match self.node.as_ref() { Node::Region(source) => Some(source.side_bounds(p)),_ => None }
    }

    /// Whether `value(p) < t`, its Booleans' second operands read only where their first leaves it
    /// open and a prism's loop's nearest edge sought only within the level: what a point's being
    /// inside asks.
    pub fn below(&self,p: [f64;3],t: f64) -> bool { self.side(p,t) == super::Side::Below }
    fn side(&self,p: [f64;3],t: f64) -> super::Side {
        use super::Side;
        match self.node.as_ref() {
            Node::Extruded(source) => source.side_of(p,t),
            Node::Revolved(source) => source.side(p,t),
            Node::Region(_) | Node::Built(_) | Node::Swept(_) => Side::of(self.value(p),t),
            Node::Transformed {source,pose} => source.side(pose.inverse_point_mid(p),t),
            Node::Union(a,b) => a.side(p,t).min(|| b.side(p,t)),
            Node::Intersection(a,b) => a.side(p,t).max(|| b.side(p,t)),
            Node::Difference(a,b) => a.side(p,t).max(|| b.side(p,-t).negated()),
        }
    }

    /// The value, gradient and deciding leaf at a point (`reading.rs`), to `q`'s step and tie,
    /// leaves numbered depth-first from `first`.
    pub fn reading(&self,p: [f64;3],q: &super::Query,first: usize) -> super::Reading {
        use super::reading::{higher,leaf,lower};
        match self.node.as_ref() {
            Node::Revolved(_) | Node::Extruded(_) | Node::Region(_) | Node::Built(_) => {
                let l = self.leaf().unwrap();
                leaf(|x| l.value(x),p,q.step,first,l.value_piece(p).1)
            }
            Node::Swept(source) => source.query(p,q,f64::INFINITY,&mut None,first),
            Node::Transformed {source,pose} => {
                let r = source.reading(pose.inverse_point_mid(p),q,first);
                super::Reading {gradient:pose.gradient_mid(r.gradient),..r}
            }
            Node::Union(a,b) => { let (x,y) = (a.reading(p,q,first),b.reading(p,q,first+a.leaves)); lower(x,y,q.tie) }
            Node::Intersection(a,b) => { let (x,y) = (a.reading(p,q,first),b.reading(p,q,first+a.leaves)); higher(x,y,q.tie) }
            Node::Difference(a,b) => {
                let (x,y) = (a.reading(p,q,first),b.reading(p,q,first+a.leaves));
                higher(x,y.negated(),q.tie)
            }
        }
    }

    /// The value and gradient at `p` from the field's adaptive distance field refined to
    /// `resolution` (`adf.rs`), where a leaf of it is read by a search (`searched`): exact
    /// (`value`) at the octree's corners and interpolated between, refined only where the surface
    /// may pass, its root cells sixteen of the coarsest wide.  A reading for a mesher that accepts
    /// the resolution's tolerance, never an interval claim; `None` for a field read in closed
    /// form, or no resolution.  A corner is held within a root cell's reach of zero: a term that
    /// fails reads far past any distance (`region::general`'s gate), which no interpolation can
    /// carry, and a corner farther than its cell's reach settles the cell as clear either way.
    pub(super) fn cached(&self,p: [f64;3],resolution: Resolution) -> Option<(f64,[f64;3])> {
        if !self.searched || !(resolution.finest > 0.) || !(resolution.coarsest >= resolution.finest) { return None; }
        let root = 16.*resolution.coarsest;
        if !root.is_finite() { return None; }
        let reach = 2.*root;
        let mut adfs = self.adfs.lock();
        let key = super::memo::bits([resolution.finest,resolution.coarsest,resolution.tolerance]);
        let adf = adfs.entry(key).or_insert_with(|| Adf::new(root,resolution));
        Some(adf.read(p,&mut |q| {
            let v = self.within(q,-reach,reach);
            if v.is_nan() { v } else { v.clamp(-reach,reach) }
        }))
    }

    pub(super) fn node(&self) -> &Node { &self.node }

    /// How many sweeps deep the field is: none for static material.
    pub(super) fn sweeps(&self) -> usize { self.swept }

    /// The edge that generates the surface `op` names, where its leaf is of a sweep
    /// (`SweptField::generator`).
    pub(super) fn generator(&self,p: [f64;3],op: OperandId,accuracy: f64,first: usize) -> Option<OperandId> {
        match self.find_leaf(p,op.leaf(),first)? {
            (Leaf::Swept(source,first),x,..) => source.generator(x,op,accuracy,first),
            _ => None,
        }
    }

    /// How many leaves the field has, as `reading` numbers them.
    pub fn leaf_count(&self) -> usize { self.leaves }

    /// This node as a leaf, of any kind.
    fn leaf(&self) -> Option<Leaf<'_>> {
        match self.node.as_ref() {
            Node::Revolved(source) => Some(Leaf::Revolved(source)),
            Node::Extruded(source) => Some(Leaf::Extruded(source)),
            Node::Region(source) => Some(Leaf::Region(source)),
            Node::Built(source) => Some(Leaf::Built(source)),
            _ => None,
        }
    }

    /// Leaf `target`, numbered as `reading` numbers them from `first`, with the sign it enters the
    /// field with: the point turned into its frame, and whether it is subtracted. Found by going
    /// down to the operand whose leaves hold the number; `None` when no leaf here has it.
    fn find_leaf(&self,p: [f64;3],target: usize,first: usize) -> Option<(Leaf<'_>,[f64;3],Vec<&MotionBounds>,bool)> {
        if target < first || target >= first+self.leaves { return None; }
        match self.node.as_ref() {
            Node::Revolved(_) | Node::Extruded(_) | Node::Region(_) | Node::Built(_) => Some((self.leaf().unwrap(),p,Vec::new(),false)),
            Node::Swept(source) => Some((Leaf::Swept(source,first),p,Vec::new(),false)),
            Node::Transformed {source,pose} => source.find_leaf(pose.inverse_point_mid(p),target,first)
                .map(|(l,x,mut poses,negated)| { poses.push(pose); (l,x,poses,negated) }),
            Node::Union(a,b) | Node::Intersection(a,b) => if target < first+a.leaves { a.find_leaf(p,target,first) }
                else { b.find_leaf(p,target,first+a.leaves) },
            Node::Difference(a,b) => if target < first+a.leaves { a.find_leaf(p,target,first) }
                else { b.find_leaf(p,target,first+a.leaves).map(|(l,x,poses,negated)| (l,x,poses,!negated)) },
        }
    }

    /// How many pieces leaf `target` has, leaves numbered from `first`; none for no such leaf.
    pub(crate) fn leaf_pieces(&self,target: usize,first: usize) -> usize {
        self.find_leaf([0.;3],target,first).map_or(0,|(l,..)| match l {
            Leaf::Swept(source,first) => source.source().leaf_pieces(target,first),
            _ => l.piece_count(),
        })
    }

    /// `leaf_reading`'s value alone, without the gradient's three further evaluations.
    pub(crate) fn leaf_value(&self,p: [f64;3],op: OperandId,first: usize) -> Option<f64> {
        let (l,x,_,negated) = self.find_leaf(p,op.leaf(),first)?;
        let v = match (l,op.piece()) {
            (Leaf::Swept(source,first),_) => source.operand_value(x,op,first),
            (_,None) => l.value(x),
            (_,Some(piece)) if piece >= l.piece_count() => return None,
            (_,Some(piece)) => l.carrier(x,piece).unwrap_or(f64::NAN),
        };
        Some(if negated { -v } else { v })
    }

    /// The reading of one operand alone at a point — its piece's whole smooth carrier, or for a
    /// whole leaf (`OperandId::whole`) the leaf itself — to `q`'s step, with the transforms above
    /// it and the sign it enters the field with (turned where it is subtracted), leaves numbered
    /// from `first` as `reading` numbers them; `None` when its leaf is not among this field's or
    /// has no such piece.
    pub(crate) fn leaf_reading(&self,p: [f64;3],q: &super::Query,op: OperandId,first: usize)
        -> Option<super::Reading> {
        use super::reading::leaf;
        let target = op.leaf();
        let (l,x,poses,negated) = self.find_leaf(p,target,first)?;
        let r = match (l,op.piece()) {
            (Leaf::Swept(source,first),_) => source.operand(x,op,q,first)?,
            (_,None) => leaf(|y| l.value(y),x,q.step,target,l.value_piece(x).1),
            (_,Some(piece)) if piece >= l.piece_count() => return None,
            (_,Some(piece)) => leaf(|y| l.carrier(y,piece).unwrap_or(f64::NAN),x,q.step,target,piece),
        };
        // the gradient turned back out through each transform, innermost first
        let r = poses.iter().fold(r,|r,pose| super::Reading {gradient:pose.gradient_mid(r.gradient),..r});
        Some(if negated { r.negated() } else { r })
    }

    /// Enclose the field over the complete world-coordinate box. Transform
    /// nodes query their source through the inverse pose, including interval
    /// axis normalization, trigonometry and all coordinate arithmetic.
    pub fn bounds(&self,p: V) -> Result<I,Error> {
        self.bounds_within(p,Options {value_tolerance:1e-6,max_evaluations:1<<14})
    }

    /// `bounds`, a sweep in it (`Node::Swept`) enclosed to what `options` allow the search over its
    /// roll: one that ends early has a wider enclosure, and an enclosure still.
    pub(super) fn bounds_within(&self,p: V,options: Options) -> Result<I,Error> {
        // A tree that shares no node needs no memo: the memo is a hash of the
        // whole box per node, which costs about what a leaf does, and most
        // tools are a handful of leaves under a Boolean or two.
        if self.shares { self.evaluate(p,options,&mut Some(Cache::new())) } else { self.evaluate(p,options,&mut None) }
    }

    /// Whether any node is reached by more than one path.
    fn shares_nodes(&self) -> bool {
        fn walk(f: &SpatialField,seen: &mut Vec<usize>) -> bool {
            let key = Arc::as_ptr(&f.node) as usize;
            if seen.contains(&key) { return true; }
            seen.push(key);
            match f.node.as_ref() {
                Node::Revolved(_) | Node::Extruded(_) | Node::Region(_) | Node::Built(_) | Node::Swept(_) => false,
                Node::Transformed {source,..} => walk(source,seen),
                Node::Union(a,b) | Node::Intersection(a,b) | Node::Difference(a,b) => walk(a,seen) || walk(b,seen),
            }
        }
        walk(self,&mut Vec::new())
    }

    fn evaluate(&self,p: V,options: Options,cache: &mut Option<Cache>) -> Result<I,Error> {
        // Shared Boolean subexpressions must not expand exponentially. Identity
        // is valid for this one query, whose immutable root owns all nodes.
        // The box is part of the key: transforms can query the same source at
        // different coordinates. No cache survives a bounds call or source edit.
        let key = (Arc::as_ptr(&self.node) as usize,super::memo::box_bits(&p));
        if let Some(cache) = cache { if let Some(value) = cache.get(&key) { return Ok(*value); } }
        let value = match self.node.as_ref() {
            Node::Revolved(source) => source.bounds(p),
            Node::Extruded(source) => source.bounds(p),
            Node::Region(source) => source.bounds(p),
            Node::Built(source) => source.bounds(p),
            // no closer than the box is wide, which no search of the roll can narrow, and else past
            // what the sweep it is the tool of is asked to
            Node::Swept(source) => source.evaluator(0).bounds(p,Options {value_tolerance:(0.25*options.value_tolerance)
                .max(p.iter().map(|x| x.bounds()[1]-x.bounds()[0]).fold(0.,f64::max)),..options}).map(|m| m.value).map_err(|e| match e {
                minimum::Error::Oracle(e) => e,
                minimum::Error::InvalidOptions => Error::OutsideDomain,
                minimum::Error::InconsistentBounds => Error::InvalidBounds,
            }),
            Node::Transformed {source,pose} => source.evaluate(pose.inverse_point(p)?,options,cache),
            Node::Union(a,b) => Ok(min(a.evaluate(p,options,cache)?,b.evaluate(p,options,cache)?)),
            Node::Intersection(a,b) => Ok(max(a.evaluate(p,options,cache)?,b.evaluate(p,options,cache)?)),
            Node::Difference(a,b) => Ok(max(a.evaluate(p,options,cache)?,b.evaluate(p,options,cache)?.neg())),
        }?;
        if let Some(cache) = cache { cache.insert(key,value); }
        Ok(value)
    }
}

/// A leaf of any kind, read alike.
#[derive(Clone,Copy)]
enum Leaf<'a> { Revolved(&'a RevolvedField),Extruded(&'a ExtrudedField),Region(&'a RegionField),Built(&'a BuiltField),
    /// A sweep, and the number its first source leaf takes.
    Swept(&'a SweptField,usize) }

impl Leaf<'_> {
    fn value(self,p: [f64;3]) -> f64 {
        match self { Leaf::Revolved(l) => l.value(p),Leaf::Extruded(l) => l.value(p),Leaf::Region(l) => l.value(p),Leaf::Built(l) => l.value(p),Leaf::Swept(l,_) => l.value(p,[0.;2]) }
    }
    fn value_piece(self,p: [f64;3]) -> (f64,usize) {
        match self { Leaf::Revolved(l) => l.value_piece(p),Leaf::Extruded(l) => l.value_piece(p),Leaf::Region(l) => l.value_piece(p),Leaf::Built(l) => l.value_piece(p),Leaf::Swept(l,_) => (l.value(p,[0.;2]),0) }
    }
    fn piece_count(self) -> usize {
        match self { Leaf::Revolved(l) => l.piece_count(),Leaf::Extruded(l) => l.piece_count(),Leaf::Region(l) => l.piece_count(),Leaf::Built(l) => l.piece_count(),Leaf::Swept(..) => 0 }
    }
    fn carrier(self,p: [f64;3],piece: usize) -> Option<f64> {
        match self { Leaf::Revolved(l) => l.carrier(p,piece),Leaf::Extruded(l) => l.carrier(p,piece),Leaf::Region(l) => l.carrier(p,piece),Leaf::Built(l) => l.carrier(p,piece),Leaf::Swept(..) => None }
    }
}
