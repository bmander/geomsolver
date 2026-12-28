//! **A curve defined by the feature that makes it** (#1083): the one kind of curve `geom` does not
//! name. The closed core — lines, circles, ellipses, B-splines and traces, and the kinds not yet
//! moved out — is matched exhaustively, each reader saying what it does with each; a curve only one
//! feature makes is a definition behind `CurveDefinition`, in that feature's module, held by
//! `Curve::Defined`. A reader asks it what it is through the trait and never by its type.
//!
//! **What every definition answers** (the trait's required methods): its kind and whose it is, as a
//! refusal names it; its point and its first two derivatives; an enclosure of its point and its
//! rate over a stretch of its parameter, what the certified searches read; the domain it runs over
//! and its period; where it stops being smooth; a box about it and a bound on its speed; the
//! nearest point's parameter; its images under a rigid motion, a reflection and an affine map; and,
//! through `Same`, whether it is the same curve as another.
//!
//! **What a definition may answer**, each answering none by default — a refusal, never a guess: a
//! foot refined from a hint, the span it is read exactly over, and the plane it lies in. A reader that finds none takes the general
//! way (a foot searched for, a meeting traced, a file's curve fitted) as it took for the kind before
//! it was moved out. The cost is exhaustiveness: a reader that forgets the extension point gets the
//! trait's answer, not a compile error, which is why the answers that default are refusals.
use std::any::Any;
use std::fmt::Debug;
use std::sync::Arc;
use crate::KernelError;
use crate::affine::Affine;
use crate::enclose::Patch;
use super::{Box3,Curve,Frame,Rigid,Surface,V};

/// **Equality across definitions**: the same where `other` is a definition of this one's type and
/// equal to it by its own `PartialEq` — what `Curve`'s derived equality reads, so two curves are
/// one exactly where two variants of the core would be. Every `PartialEq` type has it.
pub trait Same {
    /// It, to be read back as its own type (`Defined::of`).
    fn as_any(&self) -> &dyn Any;
    /// Whether `other` is this definition: of its type and equal to it.
    fn same(&self,other: &dyn Any) -> bool;
    /// It, shared, to be read back as its own type still shared (`DefinedSurface::shared`).
    fn shared(self: Arc<Self>) -> Arc<dyn Any+Send+Sync>;
}

impl<T: PartialEq+Any+Send+Sync> Same for T {
    fn as_any(&self) -> &dyn Any { self }
    fn same(&self,other: &dyn Any) -> bool { other.downcast_ref::<T>().is_some_and(|o| self == o) }
    fn shared(self: Arc<Self>) -> Arc<dyn Any+Send+Sync> { self }
}

/// **What a curve defined outside `geom` answers**: everything a reader of a curve reads, so that
/// none names the type (the module's). It is shared across threads and across a caught panic as
/// every curve of the core is (`Send`, `Sync`, `RefUnwindSafe`): a B-rep holding one is read on the
/// parallel map's workers, and written inside the ABI's `guard`.
pub trait CurveDefinition: Same+Debug+Send+Sync+std::panic::RefUnwindSafe+std::panic::UnwindSafe+'static {
    /// Its kind, as `Curve::kind` names it.
    fn kind(&self) -> &'static str;
    /// Whose curve it is, as a refusal names it ("a point's path's").
    fn whose(&self) -> &'static str;
    /// `C`, `C'`, `C''` at `t`.
    fn d2(&self,t: f64) -> (V,V,V);
    /// `C`, `C'` at `t`.
    fn d1(&self,t: f64) -> (V,V) { let (x,d,_) = self.d2(t); (x,d) }
    /// **Its point at the series `t`** (`jets`): every derivative to the third, each a Taylor model
    /// over the box `t` ranges over (`util::model`), where it is read so; None where it is not.
    fn jet(&self,_t: crate::jets::M) -> Option<crate::jets::M3> { None }
    /// **Its point at the float series `t`**: a point's derivatives to the third, `jet` read at the
    /// point by default; a definition that reads itself in floats answers so, with none of the
    /// models' radii carried.
    fn jet_at(&self,t: crate::jets::S<f64>) -> Option<crate::jets::S3<f64>> { crate::jets::at_point1(self,t) }
    /// Its point at `t`.
    fn point(&self,t: f64) -> V { self.d2(t).0 }
    /// Its point and its rate enclosed over `[t0, t1]` (`enclose::Enclosed`), never smaller.
    fn enclose(&self,t: [f64;2]) -> Patch<1>;
    /// The stretch of its parameter it runs over, least first (`geom::curve_domain`); none where
    /// it runs without end (a parallel of a line).
    fn domain(&self) -> Option<[f64;2]>;
    /// Its span as it was made, its first end first, where it is read exactly in a frame over one
    /// (`Curve::exact_span`: a profile's edge read over it); none by default.
    fn span(&self) -> Option<[f64;2]> { None }
    /// The period of its parameter, where it is closed.
    fn period(&self) -> Option<f64>;
    /// Where, strictly inside `[a, b]` (`a ≤ b`), it stops being smooth.
    fn breaks(&self,ab: [f64;2]) -> Vec<f64>;
    /// **How far it turns about an axis or a centre of its own as its parameter runs one unit on**
    /// (radians, the fastest where it turns about several): what an even step along it may come round
    /// with (`Curve::marks`). None by default: a curve that does not come round.
    fn turning(&self) -> f64 { 0. }
    /// A box about it over `[t0, t1]` (`t0 ≤ t1`), never smaller than it.
    fn bounds(&self,t: [f64;2]) -> Box3;
    /// A bound on its length per unit of parameter over its span.
    fn speed(&self) -> f64;
    /// Its size, what a foot refined on it (`refined`) is near by; none by default, as no foot is
    /// refined.
    fn size(&self) -> f64 { 0. }
    /// The parameter of its point nearest `p`.
    fn inverse(&self,p: V) -> f64;
    /// The parameter of its point nearest `p`, refined from `t`, where it refines a foot from a
    /// hint; none by default, and its surface's foot is then read whole.
    fn refined(&self,_p: V,_t: f64) -> Option<f64> { None }
    /// The parameter of the point nearest `p` over the stretch `t` alone, where it is kept enclosed for
    /// a search of it; none by default, and the stretch is searched as any curve's is
    /// (`topo::nearest_on`).
    #[doc(hidden)]
    fn inverse_over(&self,_t: [f64;2],_p: V) -> Option<f64> { None }
    /// Whether it passes within `reach` of `p` (`Curve::passes`), where that is told for less than its
    /// foot; none by default, and its foot is measured.
    #[doc(hidden)]
    fn passes(&self,_p: V,_reach: f64) -> Option<bool> { None }
    /// The foot of `p` beside the place `t` (`Curve::foot_beside`), where the nearest is searched for; the
    /// nearest by default.
    #[doc(hidden)]
    fn foot_beside(&self,p: V,_t: f64) -> f64 { self.inverse(p) }
    /// The plane it lies in, where it lies in one; none by default, and a meeting that would carry
    /// it in its plane is traced.
    fn flat(&self) -> Option<Frame> { None }
    /// The same curve carried by the rigid motion `m`.
    fn moved(&self,m: &Rigid) -> Curve;
    /// The curve reflected by the improper motion `m`, its parameter its own, or refused.
    fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError>;
    /// Its image under `a` and what its parameter becomes (`Curve::mapped`'s `[α, β]`, `t ↦ α t +
    /// β`), where the image is a curve of its own; none, and the image is wrapped
    /// (`Curve::Affine`). By default it is moved under a rigid motion alone (`rigidly`).
    fn mapped(&self,a: &Affine) -> Option<(Curve,[f64;2])> { rigidly(a,|m| self.moved(m)) }
}

/// **A curve's definition, held**: shared as every curve's data is, equal by `Same`, and shown as
/// the definition shows itself.
#[derive(Clone)]
pub struct Defined(Arc<dyn CurveDefinition>);

impl Defined {
    /// The definition `d`, held.
    pub fn new<D: CurveDefinition>(d: D) -> Defined { Defined(Arc::new(d)) }
    /// The definition read back as its own type, where it is one: what the feature that made it
    /// reads (a profile's trochoid written back as its stroke).
    pub fn of<D: CurveDefinition>(&self) -> Option<&D> { (*self.0).as_any().downcast_ref::<D>() }
}

impl std::ops::Deref for Defined {
    type Target = dyn CurveDefinition;
    fn deref(&self) -> &(dyn CurveDefinition+'static) { &*self.0 }
}

impl PartialEq for Defined {
    fn eq(&self,other: &Defined) -> bool { Arc::ptr_eq(&self.0,&other.0) || (*self.0).same((*other.0).as_any()) }
}

impl Debug for Defined {
    fn fmt(&self,f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { (*self.0).fmt(f) }
}

impl From<Defined> for Curve {
    fn from(d: Defined) -> Curve { Curve::Defined(d) }
}

impl Curve {
    /// The curve's definition read back as its own type, where it is one of that type: what the
    /// feature that made it, or a reader of its closed forms, reads (`Defined::of`).
    pub fn defined<D: CurveDefinition>(&self) -> Option<&D> { match self { Curve::Defined(d) => d.of::<D>(),_ => None } }
}

/// **What a surface defined outside `geom` answers** (#1083): everything a reader of a surface
/// reads, so that none names the type — a swept section's patch (`blend::Blend`), a face family's
/// wall (`family::Sheet`). Shared as a curve's definition is (`CurveDefinition`). A surface
/// defined so is a patch over a domain with an edge (`Surface::bounded`), its foot searched, its
/// side read along the normal at its foot (`Surface::side`), no offset in closed form and no axis.
pub trait SurfaceDefinition: Same+Debug+Send+Sync+std::panic::RefUnwindSafe+std::panic::UnwindSafe+'static {
    /// Its kind, as `Surface::kind` names it.
    fn kind(&self) -> &'static str;
    /// `S`, `S_u`, `S_v` at `uv`.
    fn d1(&self,uv: [f64;2]) -> (V,V,V);
    /// **Its point at the series `(u, v)`** (`jets`): every derivative to the third, each a Taylor
    /// model over the box they range over (`util::model`), where it is read so; None where it is not.
    fn jet(&self,_u: crate::jets::M,_v: crate::jets::M) -> Option<crate::jets::M3> { None }
    /// **Its point at the float series `(u, v)`**: a point's derivatives to the third, `jet` read
    /// at the point by default; a definition that reads itself in floats answers so, with none of the
    /// models' radii carried.
    fn jet_at(&self,u: crate::jets::S<f64>,v: crate::jets::S<f64>) -> Option<crate::jets::S3<f64>> {
        crate::jets::at_point2(self,u,v)
    }
    /// Its point and partials enclosed over `[u, v]` (`enclose::Enclosed`), never smaller.
    fn enclose(&self,over: [[f64;2];2]) -> Patch<2>;
    /// The parameters it runs over (`query::domain`).
    fn domain(&self) -> [[f64;2];2];
    /// The periods of its parameters, where it closes round them.
    fn periods(&self) -> [Option<f64>;2];
    /// Where, strictly inside `span` of parameter `k` (0 for `u`, 1 for `v`), it stops being
    /// smooth.
    fn breaks(&self,k: usize,span: [f64;2]) -> Vec<f64>;
    /// A B-spline representation over this patch's own parameters, and
    /// the measured maximum positional error. A definition may supply
    /// its own fitting method for interchange. None leaves the choice
    /// to the caller. A failed fit must return an error.
    fn spline_net(&self,_tol: f64) -> Option<Result<(crate::nurbs::Net,f64),KernelError>> { None }
    /// Whether every coordinate is affine along `v` (`Surface::ruled`); not by default.
    fn ruled(&self) -> bool { false }
    /// A box about where a face on it may reach beyond its boundary, never smaller, `range` the
    /// parameters its loops reach (`Surface::bounds_over`, asked only of one not `ruled`).
    fn bounds(&self,range: [[f64;2];2]) -> Box3;
    /// The length over which it turns appreciably (`Surface::feature`).
    fn feature(&self) -> f64;
    /// The size a foot found from a hint is judged on it by (`Surface::inverse_near`).
    fn reach(&self) -> f64;
    /// The foot of `p` by Newton from `hint` alone.
    fn newton(&self,p: V,hint: [f64;2]) -> [f64;2];
    /// The parameters of the point nearest `p`.
    fn inverse(&self,p: V) -> [f64;2];
    /// **The signed distance from `p` to the surface carried on past its patch, and its gradient**,
    /// where the definition reads its continuation in closed form (a section carried by its own
    /// carry: an extrusion, a revolution, a helicoid, `blend::Blend::side`); none by default, and
    /// the distance is the patch's own, along the normal at its nearest point — which jumps where
    /// that point passes from one edge of the patch to another (`Surface::implicit`).
    fn side(&self,_p: V) -> Option<(f64,V)> { None }
    /// The foot the side of the surface carried on is read from where `side` reads none
    /// (`Surface::side`): past a patch's edge the one its search settles on, not the patch's nearest.
    fn foot(&self,p: V) -> [f64;2] { self.inverse(p) }
    /// `inverse` read cold: from no foot found before, a function of `p` and the surface alone.
    fn inverse_cold(&self,p: V) -> [f64;2] { self.inverse(p) }
    /// Whether no closed form says where a meeting with it may lie (`Surface::sheet`); not by
    /// default.
    fn sheet(&self) -> bool { false }
    /// The same surface carried by the rigid motion `m`.
    fn moved(&self,m: &Rigid) -> DefinedSurface;
    /// The surface on `f` reflected by the improper motion `m`, and whether its `u` runs the other
    /// way, or refused.
    fn reflected(&self,f: &Frame,m: &Rigid) -> Result<(Surface,bool),KernelError>;
    /// Its image under `a` over its own parameters, where it is one of its own kind; none by
    /// default, and the image is wrapped (`Surface::Affine`) or, under a scaling, refused.
    fn mapped(&self,_a: &Affine) -> Option<DefinedSurface> { None }
    /// What stands `d` off it along its normal, exactly and over its own parameters, on its frame `f`
    /// (`Surface::parallel`, `Surface::normal_moved`), and
    /// whether it has one (`Surface::has_parallel`); none by default.
    fn parallel(&self,_f: &Frame,_d: f64) -> Option<Surface> { None }
    /// Whether `parallel` answers.
    fn has_parallel(&self) -> bool { false }
}

/// **A surface's definition, held**: as a curve's (`Defined`).
#[derive(Clone)]
pub struct DefinedSurface(Arc<dyn SurfaceDefinition>);

impl DefinedSurface {
    /// The definition `d`, held.
    pub fn new<D: SurfaceDefinition>(d: D) -> DefinedSurface { DefinedSurface(Arc::new(d)) }
    /// The definition shared, held: the one a reader that holds it shares (`shared` gives it back).
    pub fn of_shared<D: SurfaceDefinition>(d: Arc<D>) -> DefinedSurface { DefinedSurface(d) }
    /// The definition read back as its own type, where it is one.
    pub fn of<D: SurfaceDefinition>(&self) -> Option<&D> { (*self.0).as_any().downcast_ref::<D>() }
    /// The definition read back as its own type, shared, where it is one.
    pub fn shared<D: SurfaceDefinition>(&self) -> Option<Arc<D>> { self.0.clone().shared().downcast::<D>().ok() }
}

impl std::ops::Deref for DefinedSurface {
    type Target = dyn SurfaceDefinition;
    fn deref(&self) -> &(dyn SurfaceDefinition+'static) { &*self.0 }
}

impl PartialEq for DefinedSurface {
    fn eq(&self,other: &DefinedSurface) -> bool { Arc::ptr_eq(&self.0,&other.0) || (*self.0).same((*other.0).as_any()) }
}

impl Debug for DefinedSurface {
    fn fmt(&self,f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { (*self.0).fmt(f) }
}

impl Surface {
    /// The surface's definition read back as its own type, where it is one of that type
    /// (`DefinedSurface::of`).
    pub fn defined<D: SurfaceDefinition>(&self) -> Option<&D> { match self { Surface::Defined(_,d) => d.of::<D>(),_ => None } }
    /// The surface's definition read back as its own type, shared (`DefinedSurface::shared`).
    pub fn defined_shared<D: SurfaceDefinition>(&self) -> Option<Arc<D>> { match self { Surface::Defined(_,d) => d.shared::<D>(),_ => None } }
}

/// **Newton on `(C − p)·C'` from `v`**, `C` read by `d2`, held to `within` where given: twenty
/// steps at most, each where the distance's second rate is above nought, settled once a step is
/// within 1e-15 — what a curve whose foot is not read in closed form refines one by.
pub(crate) fn newton(d2: &dyn Fn(f64) -> (V,V,V),p: V,mut v: f64,within: Option<[f64;2]>) -> f64 {
    use crate::util::space::{dot,sub};
    for _ in 0..20 {
        let (x,d,dd) = d2(v);
        let e = sub(x,p);
        let h = dot(d,d)+dot(e,dd);
        if !(h > 0.) { break }
        let next = v-dot(e,d)/h;
        let next = match within { Some([a,b]) => next.clamp(a,b),None => next };
        if !next.is_finite() { break }
        if (next-v).abs() <= 1e-15 { v = next; break }
        v = next;
    }
    v
}

/// **An image under `a` that is the curve moved, where `a` is a rigid motion** (`moved` the curve
/// carried by it), its parameter its own; none under any other map, and the image is wrapped: what
/// a definition with no image of its own kind under a shear or a scaling answers
/// (`CurveDefinition::mapped`).
pub fn rigidly(a: &Affine,moved: impl Fn(&Rigid) -> Curve) -> Option<(Curve,[f64;2])> {
    match a.similarity() {
        Some((s,r,true)) if (s-1.).abs() <= 1e-15 => Some((moved(&r),[1.,0.])),
        _ => None,
    }
}
