//! A solid's exact export by this kernel, as every host makes it (phase 5 of
//! docs/rust-kernel-plan.md): the terminal's `solventc` and the browser's worker call the same
//! functions, so a file is one file wherever it is written. A body is built from its CAD recipe,
//! or — with swept cuts of the generating class, admitted — as one sector patterned
//! (`brep::sweep`); its STEP is written and parsed back against it (`step_check`); its STL is meshed
//! within the tolerance's deflection (the measured sag, a bound and not a control), its shells
//! checked, and a swept body's judged against its material field (`agreement`), nothing given back
//! unless it agrees.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::pattern::Built as Patterned;
use super::sweep::Say;
use super::boolean::Op;
use super::topo::Brep;
use super::geom::Frame;
use crate::model::Sketch;
use crate::solid::export::{AtStage,ExportRefusal,Stage,Tolerance};
use crate::solid::{admission,agreement,cad,contracts,MaterialField};

/// The mesh's deflection where a body is held to no tolerance: the gross bar (mm).
pub const GROSS: f64 = 0.01;
/// The mesh's angular control (radians).
pub const ANGULAR: f64 = 0.2;

/// A body built exactly: its B-rep, and, built as one sector, the pattern that meshes it and the
/// turn its field agreement reads each probe in.
#[derive(Clone,Debug)]
pub struct Exact { pub solid: Brep,pub pattern: Option<Patterned>,pub indexed: Option<([f64;3],[f64;3],usize)>,
    /// Whether the body cuts sweeps, so its mesh is held to its material field.
    pub swept: bool,
    /// The tolerance its sheets are held to, and so its mesh where no other is stated; none where it is
    /// built at the gross bars.
    pub held: Option<Tolerance>,
    /// Built with no face, the statement that left it no material, as the document writes it (#617).
    pub emptied: Option<String>,
    /// What its sweeps were cut from, each cut body's blank: what its file is searched for a piece
    /// missing from (`agreement::missing`).  None where the body cuts no sweep.
    pub blanks: Vec<std::sync::Arc<Brep>> }

impl Exact {
    /// The body carried by the rigid motion `m` (mm): its pattern and the turn its agreement folds
    /// by moved with it.
    pub fn moved(&self,m: &super::geom::Rigid) -> Exact {
        Exact {solid:self.solid.moved(m),pattern:self.pattern.as_ref().map(|p| p.moved(m)),
            indexed:self.indexed.map(|(o,a,n)| (m.point(o),m.vector(a),n)),swept:self.swept,held:self.held,
            emptied:self.emptied.clone(),blanks:self.blanks.iter().map(|b| b.moved(m).into()).collect()}
    }
    /// The body where a placement by `m` (mm) puts it: `moved`, or, where `m` reflects, its image,
    /// a B-rep of its own hand whose pattern, one sector's, is not kept; `name` its name.
    fn placed(&self,m: &super::geom::Rigid,name: &str) -> Result<Exact,ExportRefusal> {
        if !m.reflects() { return Ok(self.moved(m)) }
        Ok(Exact {solid:imaged(&self.solid,m,name)?,pattern:None,indexed:None,swept:self.swept,held:self.held,
            emptied:self.emptied.clone(),blanks:self.blanks.iter().map(|b| imaged(b,m,name).map(Into::into)).collect::<Result<_,_>>()?})
    }
}

/// Solid `name`, `solid` placed by `m`, moved or reflected (`Brep::placed`).
fn imaged(solid: &Brep,m: &super::geom::Rigid,name: &str) -> Result<Brep,ExportRefusal> {
    solid.placed(m).map_err(|e| ExportRefusal::at(Stage::Fuse,format!("`{name}`: {e}")))
}

/// **What a file of `body` is held to** (#699): the tolerance stated, and where none is, the
/// fabrication tolerance for a body with swept cuts, whose sheets are fitted and may stand off the
/// surface they are of by their bar. A static body's surfaces are exact, and it is held to none.
pub fn held_to(sk: &Sketch,body: usize,stated: Option<Tolerance>) -> Option<Tolerance> {
    stated.or_else(|| cad::contains_sweep(sk,body).then_some(Tolerance::FABRICATION))
}

/// Solid `body` built to be written to a file: `exact`, held as a file of it is (`held_to`).
pub fn exported(sk: &Sketch,body: usize,admitted: Option<&admission::Admission>,stated: Option<Tolerance>,say: &Say) -> Result<Exact,ExportRefusal> {
    exact(sk,body,admitted,held_to(sk,body,stated),say)
}

/// **Solid `body`, which a sweep cuts, as a file of it has it where no tolerance is stated, kept** (#1974):
/// what its faces are read off.  The file then written is this build, and not another (`build`).
pub(crate) fn made(sk: &Sketch,body: usize) -> Result<Exact,ExportRefusal> {
    let built = exported(sk,body,None,None,&Say {stage:&|_: &str| {},mark:&|_| {}})?;
    let held = held_to(sk,body,None).map(|t| t.millimetres.to_bits());
    sk.caches.swept_exact.put(body,crate::solid::MemoKey::of(sk,body),(held,std::rc::Rc::new(built.clone())));
    Ok(built)
}

/// Solid `body` of the sketch built by this kernel. A body with swept cuts is admitted to the
/// generating-sweep class first (`admission` where the host made it, else here). A body built with
/// no face is refused as empty (`emptied`), however it was built, so no file is written of it.  Nor is
/// one of a tool with no end, or of what is made of one (#1966, `solid::endless`).
#[inline]
pub fn exact(sk: &Sketch,body: usize,admitted: Option<&admission::Admission>,tolerance: Option<Tolerance>,say: &Say) -> Result<Exact,ExportRefusal> {
    if !crate::solid::EVALUATES { return Err(ExportRefusal::at(Stage::Blank,crate::solid::UNEVALUATED)) }
    crate::solid::endless::held(sk,body).at(Stage::Blank)?;
    exact_part(sk,body,admitted,tolerance,say)
}

/// `exact` of a solid as a part of another: a tool with no end, ended by what it cuts.
pub(crate) fn exact_part(sk: &Sketch,body: usize,admitted: Option<&admission::Admission>,tolerance: Option<Tolerance>,say: &Say) -> Result<Exact,ExportRefusal> {
    let _holding = sk.caches.held.open();
    let built = build(sk,body,admitted,tolerance,say)?;
    if built.solid.faces().is_empty() {
        return Err(match &built.emptied { Some(why) => empty(&sk.solid_name(body),why),None => emptied(sk,body) })
    }
    Ok(built)
}

/// Solid `body` built by whichever path its operands take (`exact`).
fn build(sk: &Sketch,body: usize,admitted: Option<&admission::Admission>,tolerance: Option<Tolerance>,say: &Say) -> Result<Exact,ExportRefusal> {
    // a mirrored instance's solid, or one built of one, is the core's exact B-rep, which reads a
    // mirrored solid as it is published, reflected (#578); a sweep reads its tool so (`cad::image`,
    // #1835), and one inside a mirrored instance is not reflected yet
    if let Some(i) = reflected_sweep(sk,body) { return Err(ExportRefusal::at(Stage::Blank,cad::unreflected(&sk.solid_name(i)))) }
    // a body placed by a rigid motion (`x in f`) is the body it places, built once and moved
    // (#619): its volume the body's, its pattern and the turn its agreement folds by moved with it
    if let Some((inner,pose)) = cad::placed_swept(sk,body).at(Stage::Blank)? {
        let m = super::sweep::sector::placed(pose,cad::millimetres(sk));
        let built = exact_part(sk,inner,admitted,tolerance,say)?;
        let name = sk.solid_name(body);
        (say.stage)(&format!("`{name}` is `{}` {}",sk.solid_name(inner),if m.reflects() { "reflected" } else { "moved" }));
        return built.placed(&m,&name)
    }
    // a closed instance's swept body is its binding's representative's build placed (#566): built
    // once for the drawing and the tolerance, and moved where each copy stands, its faces renamed
    // from the representative's instance to the copy's
    let bound = sk.bound_where(body,true);
    let rep = bound.as_ref().map_or(body,|b| b.rep);
    if cad::contains_sweep(sk,body) && sk.shared_where(body,true) && sk.solids[rep].binding.as_ref().is_some_and(|b| b.mirror.is_none()) {
        let key = crate::solid::MemoKey::of(sk,rep);
        let tol = tolerance.map(|t| t.millimetres.to_bits());
        let held = sk.caches.swept_exact.get(rep,&key).filter(|(t,_)| *t == tol).map(|(_,e)| e);
        let built = match held {
            Some(e) => e,
            None => {
                let e = std::rc::Rc::new(own(sk,rep,if rep == body { admitted } else { None },tolerance,say)?);
                sk.caches.swept_exact.put(rep,key,(tol,e.clone()));
                e
            }
        };
        let Some(b) = bound else { return Ok((*built).clone()) };
        let mm = cad::millimetres(sk);
        let mut placed = built.moved(&super::geom::Rigid {r:b.raw.r,t:b.raw.t.map(|k| k*mm)});
        placed.solid.rename_faces(|_,name| {
            if !name.solid.is_empty() { name.solid = b.names.name(&name.solid); } else { name.face = b.names.name(&name.face); }
        });
        (say.stage)(&format!("`{}` is `{}` placed: one build of their binding",sk.solid_name(body),sk.solid_name(rep)));
        return Ok(placed)
    }
    // (one whose faces were read is built already, as its file is)
    if cad::contains_sweep(sk,body) {
        let held = sk.caches.swept_exact.get(body,&crate::solid::MemoKey::of(sk,body));
        if let Some((_,e)) = held.filter(|(t,_)| t.is_some() && *t == tolerance.map(|t| t.millimetres.to_bits())) {
            (say.stage)(&format!("`{}` as its faces were read: one build",sk.solid_name(body)));
            return Ok((*e).clone())
        }
    }
    own(sk,body,admitted,tolerance,say)
}

/// Solid `body` built as its own: from swept material (`compose`), with swept cuts of its own, or
/// as static material (`static_part`).
fn own(sk: &Sketch,body: usize,admitted: Option<&admission::Admission>,tolerance: Option<Tolerance>,say: &Say)
    -> Result<Exact,ExportRefusal> {
    if !cad::swept_operands(sk,body).is_empty() { return compose(sk,body,tolerance,say) }
    if rounds_the_cut(sk,body) { return on_the_cut(sk,body,tolerance,say) }
    // a sweep under a driven joint is its joint's over the law's reach (#684 L), and a cut of a
    // union's sweep a cut of each member's (#684 C): built from the copy of the drawing that writes
    // it so, and held to the drawing's own field as a swept body (where every member's sweep is a
    // ball's tube, the copy's body is static material)
    if let Some(lowered) = crate::solid::lowered(sk,body) {
        (say.stage)(&format!("`{}` cuts a sweep read as the sweeps it is: under a driven joint the joint's over the law's \
            reach, of a union each member's",sk.solid_name(body)));
        return Ok(Exact {swept:true,..own(&lowered,body,admitted,tolerance,say)?})
    }
    let recipe = cad::recipe_static(sk,body).at(Stage::Blank)?;
    if !recipe.sweeps.is_empty() {
        let made;
        let admission = match admitted {
            Some(a) => a,
            None => { made = admission::admit_body(sk,body,&admission::Options::default())?; (say.mark)(Stage::Admission); &made }
        };
        crate::progress::made(crate::progress::Made::Built,|| sk.solids[body].name.clone());
        let (built,blank) = super::sweep::build(sk,body,&recipe,admission,tolerance,say)?;
        let blanks = vec![blank.into()];
        return Ok(match built {
            super::sweep::Built::Sector {sector,pattern} => {
                (say.stage)(&format!("the solid by the Rust kernel: {} sectors, {} faces, {} edges",sector.count,pattern.solid.faces().len(),
                    pattern.solid.edges().len()));
                Exact {solid:pattern.solid.clone(),pattern:Some(pattern),indexed:Some((sector.origin,sector.axis,sector.count)),swept:true,held:tolerance,emptied:None,blanks}
            }
            super::sweep::Built::Whole(solid) => {
                (say.stage)(&format!("the solid by the Rust kernel: {} faces, {} edges",solid.faces().len(),solid.edges().len()));
                Exact {solid,pattern:None,indexed:None,swept:true,held:tolerance,emptied:None,blanks}
            }
        })
    }
    let built = static_part(sk,body,say)?;
    // (a sweep of its own, whole: held as a body's swept cuts are, to the drawing's own field)
    if cad::contains_sweep(sk,body) { return Ok(Exact {swept:true,held:tolerance,..built}) }
    Ok(built)
}

/// Static solid `body`.  One that stands on other bodies as the drawing holds it
/// (`Sketch::exact_solid`), moved to the world's origin: what a claim, a `when` or a round over its
/// faces built already is what is written, and each body it stands on is its own build, made once.
/// One that stands on none from its recipe, where it stands, its numbers the drawing's.  A mirrored
/// one as it is published, whatever it is.
fn static_part(sk: &Sketch,body: usize,say: &Say) -> Result<Exact,ExportRefusal> {
    let started = crate::clock::Instant::now();
    // (a sweep of its own stands on its tool as a body, and is what `Sketch::exact_solid` asks here for)
    let built = !cad::contains_sweep(sk,body) && (on_bodies(sk,body) || mirrored_within(sk,body));
    let solid = if built {
        let x = sk.exact_part(body).at(Stage::Blank)?;
        x.halved(&super::geom::Rigid {t:x.origin.map(|k| k*x.mm),..super::geom::Rigid::identity()})
    } else {
        cad::built(sk,body,cad::RecipeOf {static_only:true,..Default::default()},|recipe| {
            if cad::contains_sweep(sk,body) { super::sweep::closed::alone(sk,body,recipe) } else { super::recipe::build(recipe).at(Stage::Blank) }
        }).at(Stage::Blank)??
    };
    let tol = 1e-9*solid.size().max(1.);
    solid.check(10.*tol).map_err(|e| ExportRefusal::at(Stage::Blank,format!("the built boundary is invalid: {e}")))?;
    if let Some([a,b]) = solid.self_touching(tol).first() {
        let line = format!("the solid touches itself along a line from [{:.4}, {:.4}, {:.4}] to [{:.4}, {:.4}, {:.4}] mm",
            a[0],a[1],a[2],b[0],b[1],b[2]);
        // (a body a file gives untouched has no rounds whose vertex it could be: its faces are not
        // read as a body's rounds read them, which takes minutes on a file's thousand faces)
        let given = given_read(sk,body);
        let mixed = if given.as_ref().is_some_and(|g| g.1) { None } else { mixed_vertex(sk,body,[*a,*b]) };
        return Err(ExportRefusal::at(Stage::Blank,match (mixed,given) {
            (Some(why),_) => format!("{line}: {why}"),
            // a body a file gives (#993 stage 2): no statement made its faces, so no round of one
            // is the cause; the file's own faces meet there, or the document's Booleans over them
            (None,Some((given,true))) => format!("{line} (the faces the file `{given}` gives meet there and nowhere \
                else near, and the document states nothing of them): the body the file gives is no manifold solid, \
                and no manifold file describes it"),
            (None,Some((given,false))) => format!("{line} (two of its pieces meet there and nowhere else near: faces \
                the file `{given}` gives, or where the document's statements over its body leave them): no manifold \
                file describes it"),
            (None,None) => format!("{line} (two of its pieces meet there and nowhere else near, as rounds of separate \
                statements leave them where each reads the body before the other): no manifold file describes it"),
        }))
    }
    if let Some(p) = solid.pinches().first() {
        return Err(ExportRefusal::at(Stage::Blank,format!("the solid pinches to a point at [{:.4}, {:.4}, {:.4}] mm (two of its \
            walls touch there without an edge between them): no manifold file describes it",p[0],p[1],p[2])))
    }
    (say.stage)(&format!("built the solid by the Rust kernel: {:.6} mm³, {} faces, {} edges ({:?})",super::props::volume(&solid),
        solid.faces().len(),solid.edges().len(),started.elapsed()));
    Ok(Exact {solid,pattern:None,indexed:None,swept:false,held:None,emptied:None,blanks:Vec::new()})
}

/// **The body a file gives that `body` reads** (#993 stage 2), by its name, and whether `body` is
/// that body untouched — the file's, or `solid(bracket)` with nothing on, through or bound by it.
/// `None` where it reads none.
fn given_read(sk: &Sketch,body: usize) -> Option<(String,bool)> {
    use crate::model::SolidDef;
    let reached = crate::solid::operands_reached(sk,body).ok()?;
    let given = reached.into_iter().find(|&i| matches!(sk.solids[i].def,SolidDef::Given(..)))?;
    Some((sk.solids[given].name.clone(),sk.given_untouched(body) == Some(given)))
}

/// **Where the solid touches itself at a vertex of edges of both turns** (#962): the line `ends`
/// (millimetres) starting at a vertex of the body's faces as its rounds read them (`faces::cached`)
/// where convex and concave edges meet, said by the faces there in the body's names for them, the
/// edge alone in its turn, and what to write: that edge rounded by a statement of its own, the
/// others on a solid of the body it leaves.  `None` where the line starts at no such vertex.
fn mixed_vertex(sk: &Sketch,body: usize,ends: [[f64;3];2]) -> Option<String> {
    let faces = crate::solid::faces::cached(sk,body).ok()?;
    let mm = faces.brep().1;
    let near = ends.map(|p| p.map(|x| x/mm));
    let size = near.iter().map(|p| crate::space::norm(*p)).fold(1.,f64::max);
    let (at,edges) = faces.mixed_vertex(&near,1e-6*size)?;
    let path = |fi: usize| format!("{}.{}",sk.solid_name(body),faces.paths()[fi].text());
    let name = |fi: usize| format!("`{}`",path(fi));
    let mut all: Vec<usize> = edges.iter().flat_map(|(f,_)| *f).collect();
    all.sort_unstable();
    all.dedup();
    if all.is_empty() {
        return None;
    }
    let listed = crate::vocab::all_of(&all.iter().map(|&f| name(f)).collect::<Vec<_>>());
    let turn = |convex: bool| if convex { "convex" } else { "concave" };
    let said: Vec<String> = edges.iter().map(|([x,y],c)| format!("{} and {} in a {} edge",name(*x),name(*y),turn(*c))).collect();
    let convex = edges.iter().filter(|e| e.1).count();
    let lone = match (convex,edges.len()-convex) { (1,_) => edges.iter().find(|e| e.1),(_,1) => edges.iter().find(|e| !e.1),_ => None };
    let first = lone.map_or("…".to_string(),|([x,y],_)| format!("{} round(r: …) {}",path(*x),path(*y)));
    let whole = sk.solid_name(body);
    // a chamfer's flats are no tangent chain: a second statement over the body the first leaves
    // would chamfer the first one's flat against its own faces again
    let flat = crate::solid::faces::readers_of(sk,body).into_iter().any(|r| match &sk.solids[r].def {
        crate::model::SolidDef::Region {terms,..} =>
            crate::solid::lowering::face_name(sk,terms) == Some("flat"),
        _ => false,
    });
    let write = if flat {
        "A chamfer of every edge at such a vertex is not said by the words yet: chamfer the edges either side of it by \
         statements that leave one of them out (picking the edges by the faces they lie between)".to_string()
    } else {
        format!("Round the edge alone in its turn first, by a statement of its own, named (`inside := {first}`, or every edge among the \
            faces of the step, the pocket or the boss it is an edge of), and every edge on a solid of the body that leaves \
            (`whole := solid({whole})`, then `round(r: …) whole`): each edge's round then goes on round the first one's, \
            tangent")
    };
    Some(format!("at [{:.4}, {:.4}, {:.4}] edges of both turns meet where {listed} do ({}), and a round or a chamfer of \
        each, read off the body as its other terms leave it, takes or fills it before the others: their material touches \
        along that line, and no manifold file describes it. {write}",at[0]*mm,at[1]*mm,at[2]*mm,said.join("; ")))
}

/// Whether solid `body` reaches another body among its operands.
fn on_bodies(sk: &Sketch,body: usize) -> bool {
    sk.solids[body].operands().into_iter().map(|o| o as usize)
        .any(|o| matches!(sk.solids[o].def,crate::model::SolidDef::Body {..}) || on_bodies(sk,o))
}

/// Whether solid `body` is a mirrored instance's, or reaches one among its operands (#578).
fn mirrored_within(sk: &Sketch,body: usize) -> bool { reached_mirrored(sk,body,&|_| true).is_some() }

/// The first mirrored instance's solid `body` is or reaches that a sweep is in: what no build
/// reflects yet.
fn reflected_sweep(sk: &Sketch,body: usize) -> Option<usize> { reached_mirrored(sk,body,&|i| cad::contains_sweep(sk,i)) }

/// The first solid of a mirrored instance that `body` is or reaches among its operands and `asked` takes.
fn reached_mirrored(sk: &Sketch,body: usize,asked: &dyn Fn(usize) -> bool) -> Option<usize> {
    let mut pending = vec![body];
    let mut seen = std::collections::BTreeSet::new();
    while let Some(i) = pending.pop() {
        if !seen.insert(i) { continue }
        if sk.solids[i].binding.as_ref().is_some_and(|b| b.mirror.is_some()) && asked(i) { return Some(i) }
        pending.extend(sk.solids[i].operands().into_iter().map(|o| o as usize));
    }
    None
}

/// A body built from swept material (`cad::swept_operands`): each operand built exactly — a body with
/// swept cuts by its own construction, the rest by its recipe — and combined by the body rule
/// (`combine`).
fn compose(sk: &Sketch,body: usize,tolerance: Option<Tolerance>,say: &Say) -> Result<Exact,ExportRefusal> {
    let started = crate::clock::Instant::now();
    let mut blanks = Vec::new();
    let (built,emptied) = combine(sk,body,&mut |o,over| if cad::contains_sweep(sk,o) {
        let x = exact_part(sk,o,None,tolerance,say)?;
        blanks.extend(x.blanks);
        Ok(x.solid)
    } else { built_static(sk,body,o,over) })?;
    (say.stage)(&format!("`{}` built from its swept material by this kernel: {:.6} mm³, {} faces ({:?})",sk.solid_name(body),
        super::props::volume(&built),built.faces().len(),started.elapsed()));
    (say.mark)(Stage::Fuse);
    Ok(Exact {solid:built,pattern:None,indexed:None,swept:true,held:tolerance,emptied,blanks})
}

/// A static solid built from its recipe by this kernel: a late term of a body, `over` it as its other
/// terms make it.  One a mirrored instance made, which body `by` is no part of, is its image.
fn built_static(sk: &Sketch,by: usize,o: usize,over: Option<cad::Over>) -> Result<Brep,ExportRefusal> {
    if sk.reads_reflected(o,by) { return cad::image(sk,o).at(Stage::Blank).map(|b| (*b).clone()) }
    match over {
        Some(over) => super::recipe::build(&cad::recipe_over(sk,o,over).at(Stage::Blank)?).at(Stage::Blank),
        None => cad::built(sk,o,cad::RecipeOf {static_only:true,..Default::default()},|r| super::recipe::build(r))
            .at(Stage::Blank)?.at(Stage::Blank),
    }
}

/// The body rule over operands `part` builds (millimetres): the stock, plus what is put on it, minus
/// what cuts it, within what bounds it, by this kernel's Booleans. A sweep cut from it directly is
/// refused: the swept material is named apart, as `fluted` is from `drill`.  A body left with no
/// material is built empty, with why (#617): no later statement puts material back, and an export
/// refuses it where a drawing reads it, its volume 0 (#618).  What reads the body's own faces, a
/// round of its edges, acts on the body the rest make, after them, fills then cuts (`faces::stratum`),
/// and a region that holds nowhere is no operand, as in a static body's recipe (#904 C9): a chamfer's
/// fill beside its convex edge, which was built and refused.
fn combine(sk: &Sketch,body: usize,part: &mut dyn FnMut(usize,Option<cad::Over>) -> Result<Brep,ExportRefusal>)
    -> Result<(Brep,Option<String>),ExportRefusal> {
    no_swept_cut(sk,body)?;
    let solid = &sk.solids[body];
    let crate::model::SolidDef::Body {stock,on,through,bound} = &solid.def else { unreachable!("a composed solid is a body") };
    let mut built = part(*stock as usize,None)?;
    if built.faces().is_empty() {
        return Ok((built,Some(format!("its stock `{}` holds no material",sk.solid_name(*stock as usize)))))
    }
    let nowhere = |o: &u32| crate::solid::region::nowhere(sk,*o as usize);
    let held = |all: &[u32]| all.iter().copied().filter(|o| !nowhere(o)).collect::<Vec<u32>>();
    if let Some(o) = bound.iter().find(|&o| nowhere(o)) {
        return Ok((Brep::default(),Some(format!("`{}` holds nowhere",sk.solid_said(*o as usize)))))
    }
    let [on,cut,on_late,cut_late] = crate::solid::faces::stratum(sk,body,held(on),held(through));
    for (operands,op,word) in [(&on,Op::Union,"union"),(&cut,Op::Cut,"cut"),(bound,Op::Common,"common")] {
        for &o in operands {
            let operand = part(o as usize,None)?;
            if let Some(why) = applied(sk,body,&mut built,(o,&operand),op,word)? { return Ok((built,Some(why))) }
        }
    }
    late(sk,body,built,[on_late,cut_late],part)
}

/// **Body `body`'s late terms on what its other terms made**, `built` (`combine`, `on_the_cut`): what
/// reads the body's faces, fills then cuts, each built against `built` — a rolled round's ball or flat
/// along its edges — and the runs of one statement as one, as a static body's recipe has them (#904): a
/// crease round a tooth space chamfered whole is one flat, not one a face.
fn late(sk: &Sketch,body: usize,mut built: Brep,sets: [Vec<u32>;2],part: &mut dyn FnMut(usize,Option<cad::Over>) -> Result<Brep,ExportRefusal>)
    -> Result<(Brep,Option<String>),ExportRefusal> {
    let sets = sets.map(|v| cad::lumped(sk,body,v));
    if sets.iter().all(Vec::is_empty) { return Ok((built,None)) }
    let made = std::sync::Arc::new(built.clone());
    for (operands,(op,word)) in sets.iter().zip([(Op::Union,"union"),(Op::Cut,"cut")]) {
        for (o,members) in operands {
            let operand = part(*o as usize,Some(cad::Over {of:body,made:&made,members}))?;
            if let Some(why) = applied(sk,body,&mut built,(*o,&operand),op,word)? { return Ok((built,Some(why))) }
        }
    }
    Ok((built,None))
}

/// Operand `o`, built, put to `built` by `op` (`word` in a refusal); the statement that left nothing,
/// where one did, named as the document writes it (#617).
fn applied(sk: &Sketch,body: usize,built: &mut Brep,(o,operand): (u32,&Brep),op: Op,word: &str) -> Result<Option<String>,ExportRefusal> {
    let name = sk.solid_name(o as usize);
    // an end all but flush with a face of the body is on it, as the recipe's body has it (#836)
    *built = super::boolean::combined_written(built,None,operand,op,0.).map(|(b,_)| b)
        .map_err(|e| ExportRefusal::at(Stage::Fuse,format!("`{}`: {word} `{name}`: {e}",sk.solid_name(body))))?;
    Ok(built.faces().is_empty().then(|| format!("`{name} {word} {}` leaves no material",sk.solid_name(body))))
}

/// **Whether a round or a chamfer of body `body` reads a face a sweep cut in it makes** (#1979): that
/// edge is none of the blank's, so the term acts on the body the sweeps have cut (`on_the_cut`).  Built
/// with the blank, it was a run along an edge the blank has not, cut down to nothing, and nothing said so.
/// A term over the blank's own faces is the blank's, cut with it.
fn rounds_the_cut(sk: &Sketch,body: usize) -> bool {
    let crate::model::SolidDef::Body {on,through,..} = &sk.solids[body].def else { return false };
    let steps = crate::solid::faces::sweep_steps(sk,body);
    if steps.is_empty() { return false }
    let [_,_,on,cut] = crate::solid::faces::stratum(sk,body,on.iter().copied(),through.iter().copied());
    on.iter().chain(&cut).any(|&o| crate::solid::faces::reads_operand(sk,o as usize,body,&steps))
}

/// **Body `body` cut by its sweeps, then rounded** (#1979, `rounds_the_cut`): the body as the terms that
/// do not read its faces make it, built as any swept body is, and its late terms on that, as a body
/// standing on it has them (`combine`, #904 C9).
fn on_the_cut(sk: &Sketch,body: usize,tolerance: Option<Tolerance>,say: &Say) -> Result<Exact,ExportRefusal> {
    let crate::model::SolidDef::Body {on,through,..} = &sk.solids[body].def else { unreachable!("a body cut by a sweep") };
    let cut = crate::solid::faces::BodyFaces::stratum_of(sk,body,|from| Ok(exact(from,body,None,tolerance,say))).at(Stage::Blank)??;
    let held = |all: &[u32]| all.iter().copied().filter(|&o| !crate::solid::region::nowhere(sk,o as usize)).collect::<Vec<u32>>();
    let [_,_,on_late,cut_late] = crate::solid::faces::stratum(sk,body,held(on),held(through));
    let (solid,emptied) = late(sk,body,cut.solid,[on_late,cut_late],&mut |o,over| built_static(sk,body,o,over))?;
    (say.stage)(&format!("`{}` rounded where its sweeps cut it: {:.6} mm³, {} faces",sk.solid_name(body),super::props::volume(&solid),
        solid.faces().len()));
    (say.mark)(Stage::Fuse);
    Ok(Exact {solid,pattern:None,indexed:None,swept:true,held:tolerance,emptied,blanks:cut.blanks})
}

/// Body `body` of swept material refused where a sweep is cut from it directly (`combine`).
fn no_swept_cut(sk: &Sketch,body: usize) -> Result<(),ExportRefusal> {
    let solid = &sk.solids[body];
    let crate::model::SolidDef::Body {through,..} = &solid.def else { unreachable!("a composed solid is a body") };
    match through.iter().find(|&&c| cad::contains_sweep(sk,c as usize) && !cad::swept_body(sk,c as usize)) {
        Some(&c) => Err(ExportRefusal::at(Stage::Blank,format!("`{}` cuts the sweep `{}` from swept material: name the body the sweep is \
            cut from, and build `{}` from it",sk.solid_name(body),sk.solid_name(c as usize),
            sk.solid_name(body)))),
        None => Ok(()),
    }
}

/// **An empty body refused as a fact of the document** (#617): a Boolean that leaves no material
/// is what was drawn, not a limit of the encoding, so its export says which solid is empty and
/// why — never a float32 rounding read off the empty solid's infinite bounds, nor a file of no
/// faces.
fn empty(name: &str,why: &str) -> ExportRefusal {
    ExportRefusal::at(Stage::Fuse,format!("`{name}` is empty: {why}, so there is nothing to write"))
}

/// Why solid `body`, built empty, holds nothing. A body built from swept material was told so by
/// `combine`; a static one has its operands combined again one statement at a time until one
/// leaves no material — only once the whole is known empty, so a solid that builds pays nothing.
fn emptied(sk: &Sketch,body: usize) -> ExportRefusal {
    match emptied_by(sk,body) {
        Ok(why) => empty(&sk.solid_name(body),&why),
        Err(e) => e,
    }
}

/// The statement that left solid `body`, known empty, no material, in the document's words.
fn emptied_by(sk: &Sketch,body: usize) -> Result<String,ExportRefusal> {
    if matches!(sk.solids[body].def,crate::model::SolidDef::Body {..}) && !cad::contains_sweep(sk,body) {
        if let Some(why) = combine(sk,body,&mut |o,over| built_static(sk,body,o,over))?.1 {
            return Ok(why)
        }
    }
    Ok("it leaves no material".to_string())
}

/// **An empty solid said of a picture of it** (#1056): solid `body`, evaluated with no material, in
/// the words its export is refused in — which solid, and which statement emptied it — since there
/// is as little to draw as to write.
pub fn empty_drawn(sk: &Sketch,body: usize) -> String {
    let why = emptied_by(sk,body).unwrap_or_else(|_| "it leaves no material".to_string());
    format!("`{}` is empty: {why}, so there is nothing to draw",sk.solid_name(body))
}

/// **What building every solid came to** (`all_built`, #1056).
#[derive(Clone,Debug,Default)]
pub struct AllBuilt {
    /// The solids built, objects first.
    pub solids: Vec<usize>,
    /// Those that hold no material, each with the statement that left it none.
    pub empty: Vec<(usize,String)>,
    /// The objects that do not evaluate, each with why.
    pub refused: Vec<(usize,String)>,
    /// The objects no exact build is made of, read from a field or a facet term instead.
    pub drawn: Vec<(usize,crate::solid::Unbuilt)>,
}

impl AllBuilt {
    /// Whether every one is built and holds material.
    pub fn sound(&self) -> bool { self.empty.is_empty() && self.refused.is_empty() && self.drawn.is_empty() }
}

/// **Every body built, for what a check does not ask** (#1056): `objects`, and each body they are
/// made of, evaluated as a picture evaluates them, and the empty ones found, since a check builds no
/// solid and an empty one is met first by its export. A body another is made of is read for its
/// emptiness alone — a cutter with no material cuts nothing, and the part it is of is wrong and says
/// nothing — and what refuses it is its reader's to say. A swept one is not asked: its reader builds
/// it whole, and its own evaluation may be a field's. A region they are made of is read so too, by
/// `empty_pieces`. An object the exact kernel refuses is said not built as it refuses it, and its
/// field is not meshed (`Sketch::field_meshed_ahead`, #961).
pub fn all_built(sk: &Sketch,objects: &[usize]) -> AllBuilt {
    if !crate::solid::EVALUATES {
        let refused = objects.iter().map(|&i| (i,crate::solid::UNEVALUATED.to_string())).collect();
        return AllBuilt {refused,..AllBuilt::default()}
    }
    let _holding = sk.caches.held.open();
    let asked: std::collections::BTreeSet<usize> = objects.iter().copied().collect();
    let within = made_of(sk,objects).into_iter().filter(|o| !asked.contains(o)
        && matches!(sk.solids[*o].def,crate::model::SolidDef::Body {..}) && !cad::contains_sweep(sk,*o));
    let solids: Vec<usize> = objects.iter().copied().chain(within).collect();
    supply_exact_where(sk,&|i| asked.contains(&i));
    let mut out = AllBuilt::default();
    for &i in &solids {
        // (one its field alone is left to is not built, and why is known now: its mesh would add
        // nothing to say but the minute it takes, and its own refusal in the reason's place)
        if let Some(u) = sk.field_meshed_ahead(i).filter(|_| asked.contains(&i)) { out.drawn.push((i,u)); continue }
        match sk.evaluated_solid(i,crate::solid::ApproximationPolicy::Mesh) {
            Ok(x) if x.mesh().positions.is_empty() => {
                out.empty.push((i,emptied_by(sk,i).unwrap_or_else(|_| "it leaves no material".to_string())));
            }
            Ok(x) => if let Some(u) = x.unbuilt().filter(|_| asked.contains(&i)) { out.drawn.push((i,u.clone())) },
            Err(why) if asked.contains(&i) => out.refused.push((i,why)),
            Err(_) => {}
        }
    }
    out.solids = solids;
    for (i,why) in empty_pieces(sk,objects) {
        if !asked.contains(&i) {
            out.solids.push(i);
            out.empty.push((i,why));
        }
    }
    out
}

/// Every solid `objects` are made of, themselves only where one is made of another.
fn made_of(sk: &Sketch,objects: &[usize]) -> std::collections::BTreeSet<usize> {
    let (mut within,mut pending) = (std::collections::BTreeSet::new(),objects.to_vec());
    while let Some(i) = pending.pop() {
        for o in sk.solids[i].operands().into_iter().map(|o| o as usize) {
            if within.insert(o) { pending.push(o); }
        }
    }
    within
}

/// **The regions `objects` are made of that hold no point** (#993), each with why. `{ p | … }` put on
/// a body or cut from it says which material changes, and one whose bounds have no point in common
/// changes none: the body is built as though the statement were not there. Asked of the regions built
/// as the common of their terms (`region::Route::Bounded`), whose bounds are the document's own
/// words; a round's pieces, read off a body's edges by the lowering table, are not, for a corner an
/// edge has none of is no fault.
pub fn empty_pieces(sk: &Sketch,objects: &[usize]) -> Vec<(usize,String)> {
    use crate::solid::region::{route,Route};
    let _holding = sk.caches.held.open();
    made_of(sk,objects).into_iter()
        .filter(|&i| matches!(sk.solids[i].def,crate::model::SolidDef::Region {..})
            && matches!(route(sk,i),Ok(Route::Bounded(Ok(_))))
            && sk.exact_solid(i).is_ok_and(|x| x.brep.faces().is_empty()))
        .map(|i| (i,"its bounds have no point in common".to_string()))
        .collect()
}

/// `empty_pieces` of solid `body`, each as a host says it beside a file or a picture of the body: a
/// warning, for the body is what was drawn.
pub fn empty_pieces_said(sk: &Sketch,body: usize) -> Vec<String> {
    empty_pieces(sk,&[body]).into_iter()
        .map(|(i,why)| format!("`{}` is empty: {why}, so it adds nothing to `{}` and takes nothing away",
            sk.solid_name(i),sk.solid_name(body)))
        .collect()
}

/// **What a STEP file is written to** (#961): the uncertainty it states and how near its fitted
/// curves stand to the exact ones (`step::Fit`). A tolerance stated (`--tolerance`) gives the file
/// a tenth of the share the STL's sag does not use, and its curves half of that, each face's trims
/// within it of the exact meeting on that face: the file is the smaller for the licence. No
/// tolerance stated is no licence, whatever its solid is held to (`held_to`): the file states the gross 1e-4 mm a reader may take two points
/// to be one within, and its curves are held `Fit::Exact`, as near as the kernel's own fits.
pub fn step_accuracy(tolerance: Option<Tolerance>) -> (f64,super::step::Fit) {
    match tolerance {
        Some(t) => { let uncertainty = t.deflection()*0.1; (uncertainty,super::step::Fit::stated(uncertainty)) }
        None => (1e-4,super::step::Fit::Exact),
    }
}

/// The STEP file of a built solid, parsed back and held to it (every reference, the topology's
/// counts, units, and each face's surface and its numbers), with what the check counted; and read
/// by the kernel's own reader (`step_read::read`), so no file is given back that the reader
/// refuses — a body a file gives is read again from what the document writes of it (#993 stage
/// 2), and a file `step_check` passes that the reader refuses was a hole in the gate (#3DBenchy's,
/// a pcurve leaping across a spline sheet's fold, refused at its second reading).
pub fn step(exact: &Exact,name: &str,tolerance: Option<Tolerance>,say: &Say) -> Result<String,ExportRefusal> {
    step_marked(exact,&[],name,None,tolerance,say)
}

/// The marks of solid `i` as a STEP file has them (`on_face::marks`), in millimetres where the
/// world has them.
pub fn marks(sk: &Sketch,i: usize) -> Result<Vec<super::step::Mark>,ExportRefusal> {
    Ok(crate::solid::on_face::marks(sk,i,cad::millimetres(sk)).at(Stage::Step)?.into_iter()
        .map(|(name,curve,span)| super::step::Mark {name,curve,span}).collect())
}

/// **The marks no file of the solids `objects` carries, said** (#1394): each a curve stated to lie
/// on a face of a solid one of them is built from — a stock cut into the part, a body placed — and
/// that is not among them itself, nor one of them uncut (`Sketch::marks_on`). The part has the face or what is left of it; the statement is of
/// the other solid, so it is said, and to be written of the part's own face.
pub fn unmarked(sk: &Sketch,objects: &[usize]) -> Vec<String> {
    let mut pending = objects.to_vec();
    let mut within: std::collections::BTreeMap<usize,usize> = Default::default();
    let mut of = std::collections::BTreeMap::new();
    for &i in objects { of.insert(i,i); }
    while let Some(j) = pending.pop() {
        for o in crate::solid::evaluation_operands(sk,j).unwrap_or_default() {
            let o = o as usize;
            if of.contains_key(&o) { continue }
            of.insert(o,of[&j]);
            within.insert(o,of[&j]);
            pending.push(o);
        }
    }
    let carried: Vec<*const _> = objects.iter().flat_map(|&i| sk.marks_on(i)).map(std::ptr::from_ref).collect();
    sk.on_faces.iter().filter(|m| !m.claim && !carried.contains(&std::ptr::from_ref(*m))).filter_map(|m| within.get(&(m.face.solid as usize)).map(|&i| {
        let (solid,part) = (sk.solid_name(m.face.solid as usize),sk.solid_name(i));
        format!("`{}` is not written: it lies on `{}`, and `{solid}` is what `{part}` is made of; state it on the face of `{part}`",m.name,m.face_said(sk))
    })).collect()
}

/// `step`, with the curves `marks` carried beside the solid, checked in the file as it is, and **in
/// the colour the drawing states for the part** (#668): `colour` its sRGB components in 0..=1, read
/// back from the file; with none the file states no colour, for one part has no other to be told
/// from and a palette's would be a colour nobody chose.
pub fn step_marked(exact: &Exact,marks: &[super::step::Mark],name: &str,colour: Option<[f64;3]>,tolerance: Option<Tolerance>,say: &Say) -> Result<String,ExportRefusal> {
    let started = crate::clock::Instant::now();
    let (uncertainty,fit) = step_accuracy(tolerance);
    let (text,stated,lumps) = super::step::write_marked(&exact.solid,marks,name,colour,uncertainty,fit).at(Stage::Step)?;
    let verified = super::step_check::verify(&text,&super::step_check::Solid::of_lumps(&exact.solid,&lumps))
        .map_err(|e| ExportRefusal::at(Stage::Step,format!("the STEP file does not describe the solid: {e}")))?;
    super::step_check::verify_marks(&text,&super::step_check::Marked::of(marks))
        .map_err(|e| ExportRefusal::at(Stage::Step,format!("the STEP file does not describe the solid's marks: {e}")))?;
    let read = super::step_check::colours(&text).at(Stage::Step)?;
    if read.iter().map(|(_,c)| *c).collect::<Vec<_>>() != Vec::from_iter(colour) {
        return Err(ExportRefusal::at(Stage::Step,format!("the STEP file states the colours {read:?}, the part's is {colour:?}")))
    }
    super::step_read::read(&text)
        .map_err(|r| ExportRefusal::at(Stage::Step,format!("the STEP file does not read back: the kernel's reader refuses it: {r}")))?;
    // (a file states what its fits and the solid's own edges hold where that is past what was asked)
    let held = if stated > uncertainty { format!("; it states an uncertainty of {stated:e} mm, what its geometry holds, past the {uncertainty:e} asked") }
        else { String::new() };
    (say.stage)(&format!("the STEP output: {} entities; {} faces, {} edges and {} vertices, each the solid's{held} ({:?})",
        verified.entities,verified.faces,verified.edges,verified.vertices,started.elapsed()));
    (say.mark)(Stage::Step);
    Ok(text)
}

/// An assembly part, in world coordinates. Only a static recipe completely describes the
/// construction here. A swept cut may also read the admission and tolerance, and a reflection
/// reads another instance. Rebuild those by their usual routes. Colour, grouping, placement,
/// sliver checks, STEP fitting and verification are always the current export's.
fn part(sk: &Sketch, i: usize, tolerance: Option<Tolerance>, say: &Say)
    -> Result<Exact, ExportRefusal> {
    if !crate::solid::EVALUATES { return Err(ExportRefusal::at(Stage::Blank,crate::solid::UNEVALUATED)) }
    use crate::progress::{made, Made};
    let name = || sk.solid_name(i);
    if let Some(cache) = sk.caches.incremental.as_ref()
        .filter(|_| !mirrored_within(sk, i) && !cad::contains_sweep(sk, i)) {
        let r = cad::recipe_static(sk, i).at(Stage::Blank)?.recipe;
        let Some(&id) = super::recipe::identities(&r).get(&r.root) else {
            made(Made::Rebuilt, name);
            return exported(sk, i, None, tolerance, say);
        };
        if let Some((_, x)) = cache.parts.borrow().get(&i).filter(|(old, _)| *old == id) {
            made(Made::Reused, name);
            return Ok(x.clone());
        }
        if let Some(x) = cache.read_part(id) {
            made(Made::Reused, name);
            cache.parts.borrow_mut().insert(i, (id, x.clone()));
            return Ok(x);
        }
        made(Made::Rebuilt, name);
        let x = static_part(sk, i, say)?;
        if x.solid.faces().is_empty() { return Err(emptied(sk, i)) }
        cache.save_part(id, &x);
        cache.parts.borrow_mut().insert(i, (id, x.clone()));
        return Ok(x);
    }
    made(Made::Rebuilt, name);
    exported(sk, i, None, tolerance, say)
}

/// Materialize a portable static definition when saving a solved module. A body
/// outside the static kernel's domain stays a live build for the requesting export.
pub fn prebuild(sk: &Sketch, i: usize) {
    if !mirrored_within(sk, i) && !cad::contains_sweep(sk, i) {
        let _ = part(sk, i, None, &Say { stage: &|_| {}, mark: &|_| {} });
    }
}

/// **The objects `objects` of the sketch as an assembly** (`step::Assembly`), `name` its root
/// product's: a part of each object, a sub-assembly of each step of their names as a reader writes
/// them (`wheel.hub` is `hub` in `wheel`, placed where the root's axes are; `p[0].body` a ring's
/// copy's), and the objects of one binding one part, built once — its representative's
/// (`Sketch::bound`), named for the first object it is — and used where each instance stands. A
/// solid a closed instance made is written in its instance's frame (`Sketch::binding_pose`) and
/// used placed by that frame; an object that is another solid carried by a motion (`x at(under: m) τ`,
/// #1056) is that solid's part, used where the motion stands it; a mirrored one is its own part, its
/// reflection in its solid and its placement proper; any other is written where it stands, and used at
/// the root's axes. A part has its objects' marks (`marks`), and objects of one part marked otherwise
/// are parts apart. Each part
/// built is given to `built`, as the world has it, and coloured `colour` of the first object it is
/// built for (by its solid's index); a gear that only says another (`Sketch::copied`) and is coloured
/// apart from it is a part of its own, the one build written in each. A refusal says which solid's
/// build refused.
pub fn assembly(sk: &Sketch,objects: &[usize],name: &str,tolerance: Option<Tolerance>,colour: &dyn Fn(usize) -> Option<[f64;3]>,
    say: &Say,built: &mut dyn FnMut(usize,&Exact)) -> Result<super::step::Assembly,(usize,ExportRefusal)> {
    use super::step::{Assembly,Mark,Product,Usage};
    use crate::space::{dot,norm};
    let mm = cad::millimetres(sk);
    // the frame a solid's instance stands in (millimetres), where it has one a placement can say:
    // `u` and `v` unit and square, so `u × v` is too
    let frame = |i: usize| sk.solids[i].binding.as_ref().and(sk.binding_pose(i))
        .filter(|b| (norm(b.u)-1.).abs() <= 1e-9 && (norm(b.v)-1.).abs() <= 1e-9 && dot(b.u,b.v).abs() <= 1e-9)
        .map(|b| Frame {o:b.o.map(|x| x*mm),x:b.u,y:b.v,z:b.normal()});
    // each object as the solid it is and the motion carrying that (millimetres): itself, or what a
    // chain of placements ends in, which every copy of it shares; a swept one the solid it is a
    // copy of however far down it is said (`Sketch::copied`, #668), as the page's one job is
    let carried: Vec<(usize,Option<super::geom::Rigid>)> = objects.iter().map(|&i| match sk.copied(i) {
        Some(b) if b.mirror.is_none() && cad::contains_sweep(sk,i) && sk.solids[b.rep].binding.as_ref().is_none_or(|b| b.mirror.is_none()) =>
            (b.rep,Some(super::geom::Rigid {r:b.raw.r,t:b.raw.t.map(|x| x*mm)})),
        _ => cad::placed(sk,i).ok().flatten().map_or((i,None),|(inner,pose)| (inner,Some(super::sweep::sector::placed(pose,mm)))),
    }).collect();
    // each object's part — the solid it is built as: an unmirrored object of a binding its
    // representative's, whose build as the world has it is the binding's own evaluation unless
    // the representative is mirrored; then the first such object's
    let reps: Vec<Option<usize>> = carried.iter().map(|&(i,_)| sk.bound(i)
        .filter(|b| b.mirror.is_none() && b.rep != i && frame(i).is_some() && frame(b.rep).is_some()).map(|b| b.rep)).collect();
    let unmirrored = |j: usize| sk.solids[j].binding.as_ref().is_none_or(|b| b.mirror.is_none());
    let source = |k: usize| match reps[k] {
        Some(r) if unmirrored(r) => r,
        Some(r) => carried[reps.iter().position(|&x| x == Some(r)).unwrap_or(k)].0,
        None => carried[k].0,
    };
    // the colour each object is written in: that of the first object which is the same part to a
    // drawing — a placement or an unmirrored instance of one binding, and not a gear that only
    // says another (`Sketch::copied`), which a drawing may colour apart
    let stated: Vec<(usize,bool)> = objects.iter().map(|&i| {
        let i = cad::placed(sk,i).ok().flatten().map_or(i,|(inner,_)| inner);
        sk.bound_where(i,true).map_or((i,false),|b| (b.rep,b.mirror.is_some()))
    }).collect();
    let colour_of = |k: usize| colour(objects[stated.iter().position(|s| *s == stated[k]).unwrap_or(k)]);
    // what the source calls each solid, as a reader writes it (`p[0].body`, a ring's copy)
    let named = |i: usize| sk.solid_name(i);
    let mut products = vec![Product {name:name.to_string(),solid:None,colour:None,marks:Vec::new()}];
    let mut uses = Vec::new();
    // the sub-assemblies first, each step of a name after the one it is in
    let mut groups: Vec<String> = Vec::new();
    let group = |groups: &[String],path: &str| groups.iter().position(|g| g == path).map_or(0,|g| g+1);
    for &i in objects {
        let name = named(i);
        let steps: Vec<&str> = name.split('.').collect();
        for k in 1..steps.len() {
            let path = steps[..k].join(".");
            if groups.contains(&path) { continue }
            let parent = group(&groups,&steps[..k-1].join("."));
            groups.push(path.clone());
            uses.push(Usage {parent,child:products.len(),name:path.clone(),placement:Frame::WORLD});
            products.push(Product {name:path,solid:None,colour:None,marks:Vec::new()});
        }
    }
    // where each object uses its part: its instance's frame, or that of the solid it carries as the
    // motion stands it; none where the part is written as it stands
    let used = |k: usize| {
        let (inner,moved) = &carried[k];
        let stands = frame(*inner);
        match moved { Some(m) => Some(stands.unwrap_or(Frame::WORLD).moved(m)),None => stands }
    };
    // each object's marks, where its part has them, and as a part's are compared: named from
    // the instance (`score` for `p.score`), to a nanometre
    let marked = |k: usize| -> Result<Vec<Mark>,(usize,ExportRefusal)> {
        let i = objects[k];
        let marks = marks(sk,i).map_err(|e| (i,e))?;
        let Some(f) = used(k) else { return Ok(marks) };
        let back = f.unplacing();
        Ok(marks.into_iter().map(|m| Mark {curve:m.curve.moved(&back),..m}).collect())
    };
    let same = |a: &[Mark],i: usize,b: &[Mark],j: usize| {
        let own = |m: &Mark,i: usize| {
            let at = sk.solids[i].binding.as_ref().map_or_else(String::new,|b| crate::vocab::public_path(&b.at));
            m.name.strip_prefix(&at).unwrap_or(&m.name).to_string()
        };
        let near = |a: &[f64],b: &[f64]| a.len() == b.len() && a.iter().zip(b).all(|(a,b)| (a-b).abs() <= 1e-6);
        let (x,y) = (super::step_check::Marked::of(a),super::step_check::Marked::of(b));
        a.len() == b.len() && a.iter().zip(b).all(|(p,q)| own(p,i) == own(q,j) && near(&p.span,&q.span))
            && x.iter().zip(&y).all(|(p,q)| p.trims.is_some() == q.trims.is_some() && near(&p.numbers,&q.numbers))
    };
    // then the parts, each built once, and each object a use of its part in its group: one binding's
    // objects are one part where they are marked and coloured alike, and a part for each marking and
    // colour where not (its solid, its colour, the first object it is, and its product)
    let mut parts: Vec<(usize,Option<[u64;3]>,usize,usize)> = Vec::new();
    for (k,&i) in objects.iter().enumerate() {
        let source = source(k);
        let marks = marked(k)?;
        let colour = colour_of(k);
        let bits = colour.map(|c| c.map(f64::to_bits));
        let alike = parts.iter().filter(|p| (p.0,p.1) == (source,bits))
            .find(|p| same(&products[p.3].marks,p.2,&marks,i)).map(|p| p.3);
        let part = match alike {
            Some(p) => p,
            None => {
                let made = parts.iter().find(|p| p.0 == source).and_then(|p| products[p.3].solid.clone());
                let solid = match made {
                    Some(solid) => solid,
                    None => {
                        let x = part(sk,source,tolerance,say).map_err(|e| (source,e))?;
                        built(source,&x);
                        // about its instance's frame where it has one, and named for the first
                        // object it is, which the file holds where the source may not
                        match frame(source) { Some(f) => x.solid.moved(&f.unplacing()),None => x.solid }
                    }
                };
                products.push(Product {name:named(i),solid:Some(solid),colour,marks});
                parts.push((source,bits,i,products.len()-1));
                products.len()-1
            }
        };
        let name = named(i);
        let parent = name.rsplit_once('.').map_or(0,|(g,_)| group(&groups,g));
        uses.push(Usage {parent,child:part,name,placement:used(k).unwrap_or(Frame::WORLD)});
    }
    (say.stage)(&format!("the assembly: {} parts, {} sub-assemblies, {} objects placed",parts.len(),groups.len(),objects.len()));
    Ok(Assembly {products,uses})
}

/// The STEP file of an assembly, parsed back and held to it as `step` holds a solid's: each part's
/// solid, and every use of a product where the assembly places it (`step_check::verify_assembly`).
pub fn assembly_step(a: &super::step::Assembly,name: &str,tolerance: Option<Tolerance>,say: &Say) -> Result<String,ExportRefusal> {
    let started = crate::clock::Instant::now();
    let (uncertainty,fit) = step_accuracy(tolerance);
    let text = super::step::write_assembly(a,name,uncertainty,fit).at(Stage::Step)?;
    let verified = super::step_check::verify_assembly(&text,&super::step_check::Structure::of(a))
        .map_err(|e| ExportRefusal::at(Stage::Step,format!("the STEP file does not describe the assembly: {e}")))?;
    (say.stage)(&format!("the STEP output: {} entities; {} products and {} uses, each the assembly's; {} faces, {} edges and {} vertices, \
        each a part's ({:?})",verified.entities,a.products.len(),a.uses.len(),verified.faces,verified.edges,verified.vertices,started.elapsed()));
    (say.mark)(Stage::Step);
    Ok(text)
}

/// The binary STL of a built solid: meshed within the deflection of the tolerance stated, or else of
/// what the solid was built to (`Exact::held`), or else the gross bar's (a sector's mesh
/// turned into its copies), no triangle turned against its surface, its shells closed — and a
/// swept body's held to its material field, refused where they disagree.
pub fn stl(sk: &Sketch,body: usize,exact: &Exact,tolerance: Option<Tolerance>,say: &Say) -> Result<Vec<u8>,ExportRefusal> {
    let started = crate::clock::Instant::now();
    let tolerance = tolerance.or(exact.held);
    let bar = tolerance.map_or(GROSS,|t| t.deflection());
    // meshed within what float32 coordinates leave of the bar (never finer than an eighth of it),
    // so the written file is within it; refused at once where the encoding alone passes it
    let (lo,hi) = exact.solid.bounds();
    let rounding = crate::mesh::f32_rounding_within(lo,hi);
    if rounding >= bar {
        return Err(ExportRefusal::at(Stage::Stl,format!("float32 STL coordinates may move the surface {:.3} µm at this position, \
            which passes {:.3} µm; move the solid nearer the origin or ask a coarser tolerance",rounding*1e3,bar*1e3)))
    }
    let sag = (bar-rounding).max(bar/8.);
    let m = match &exact.pattern { Some(p) => p.mesh(sag,ANGULAR),None => super::mesh::mesh(&exact.solid,sag,ANGULAR) }.at(Stage::Mesh)?;
    if m.turned > 0 { return Err(ExportRefusal::at(Stage::Mesh,format!("the mesh has {} triangles facing against their surfaces",m.turned))) }
    if m.sag > bar { return Err(ExportRefusal::at(Stage::Mesh,format!("the mesh sags {:.3} µm against {:.3} µm",m.sag*1e3,bar*1e3))) }
    let bytes = crate::mesh::stl_of(&m.triangles(),&sk.solid_name(body));
    let rounding = written_within(&bytes,m.sag,bar)?;
    // a refused shell whose triangles float32 flattened is said by the faces they are of (#821)
    if let Err(e) = crate::mesh::stl_shells(&bytes) {
        let flat = crate::mesh::flat_triangles(&bytes).at(Stage::Stl)?;
        if flat.is_empty() { return Err(ExportRefusal::at(Stage::Stl,e)) }
        let faces = exact.pattern.as_ref().map_or(exact.solid.faces(),|p| p.sector().faces());
        return Err(flattened(&m,faces,&flat,&sk.solid_name(body),&Rounds::of(sk,body),bar,cad::millimetres(sk)))
    }
    (say.stage)(&format!("the STL output: {} triangles, sagging {:.3} µm at most and moved {:.3} µm at most by float32, against \
        {:.3} µm, its shells checked ({:?})",m.tris.len(),m.sag*1e3,rounding*1e3,bar*1e3,started.elapsed()));
    (say.mark)(Stage::Stl);
    if exact.swept {
        field_agreement(sk,body,&bytes,tolerance,exact.indexed,say)?;
        nothing_missing(sk,body,exact,&m,tolerance,say)?;
    }
    Ok(bytes)
}

/// How far float32 encoding may have moved the written STL (`mesh::stl_rounding`), refused where
/// that and the mesh's `sag` together pass the STL's share of the tolerance (`bar`): the bar is
/// about the written surface, and binary STL cannot place a vertex far from the origin finely.
pub fn written_within(bytes: &[u8],sag: f64,bar: f64) -> Result<f64,ExportRefusal> {
    let rounding = crate::mesh::stl_rounding(bytes).at(Stage::Stl)?;
    if sag+rounding > bar {
        return Err(ExportRefusal::at(Stage::Stl,format!("float32 STL coordinates may move the surface {:.3} µm at this \
            position, which with the mesh's sag of {:.3} µm passes {:.3} µm; move the solid nearer the origin or ask a coarser \
            tolerance",rounding*1e3,sag*1e3,bar*1e3)))
    }
    Ok(rounding)
}

/// **The triangles binary STL wrote with no area, said where** (#821): `flat`, the places in the
/// file of the triangles of mesh `m` it refused (`mesh::flat_triangles`; `stl_of` writes them in the
/// mesh's order), said of solid `solid` by the faces of the meshed B-rep they are of (`faces`: a
/// pattern's sector's), and the first by the faces beside it, a point near it (mm, and as the witness
/// in model units, `scale` millimetres a unit), how long and how thick it is and whether the mesh
/// made it flat or float32 did. A triangle thinner than the export's `bar` is most often a sliver the
/// B-rep holds — one cut ending all but flush with another's face, or where a round ends (`rounds`,
/// #1874) — and the refusal says so, and what to change: the model mends it, not the mesh, which
/// drops nothing, since a triangle dropped opens the shell. (A nonfinite coordinate never reaches
/// here: `written_within` refuses it first.)
fn flattened(m: &super::mesh::Mesh,faces: &[super::topo::Face],flat: &[usize],solid: &str,rounds: &Rounds,bar: f64,scale: f64)
    -> ExportRefusal {
    use crate::space::{altitude,distance};
    use crate::vocab::all_of;
    let first = flat[0];
    let name = |f: u32| face_name(faces,f);
    // the faces the flat triangles are of, the most first
    let mut count: std::collections::BTreeMap<u32,usize> = Default::default();
    for &i in flat { *count.entry(m.of[i]).or_default() += 1; }
    let mut on: Vec<(u32,usize)> = count.into_iter().collect();
    on.sort_by_key(|&(_,n)| std::cmp::Reverse(n));
    let on = match on.len() {
        1 => format!("all on {}",name(on[0].0)),
        n if n <= 3 => format!("on {}",all_of(&on.iter().map(|f| name(f.0)).collect::<Vec<_>>())),
        n => format!("on {}, {} and {} faces more",name(on[0].0),name(on[1].0),n-2),
    };
    // the first, where it is and what it stands between
    let of = m.of[first];
    let tri = m.tris[first];
    let mut beside: Vec<u32> = Vec::new();
    for (j,t) in m.tris.iter().enumerate() {
        if j == first || m.of[j] == of || beside.contains(&m.of[j]) { continue }
        if t.iter().filter(|v| tri.contains(v)).count() >= 2 { beside.push(m.of[j]); }
    }
    let round = rounds.leaving(faces,&[of as usize],&beside.iter().map(|&f| f as usize).collect::<Vec<_>>());
    let beside = if beside.is_empty() { String::new() } else { all_of(&beside.iter().map(|&f| name(f)).collect::<Vec<_>>()) };
    let c = tri.map(|v| m.pts[v as usize]);
    let at = crate::mesh::centroid(&c);
    let long = distance(c[0],c[1]).max(distance(c[1],c[2])).max(distance(c[2],c[0]));
    let thick = altitude(c[0],c[1],c[2]);
    let how = if crate::mesh::degenerate(c[0],c[1],c[2]) { "no area as the mesh made it" } else { "no area once float32 rounds its corners" };
    let sliver = if thick < bar {
        let between = if beside.is_empty() { String::new() } else { format!(" (here {} against {beside})",name(of)) };
        let bar = length_text(bar);
        match round {
            Some(word) => format!(". A triangle that thin, under the export's {bar}, is most often a sliver the B-rep \
                holds{between}. {}",left_by(&word)),
            None => format!(". A triangle that thin, under the export's {bar}, is most often a sliver the B-rep holds where one \
                cut ends all but flush with another's face{between}: move that end onto the face or clear of it"),
        }
    } else { String::new() };
    let beside = if beside.is_empty() { beside } else { format!(", beside {beside}") };
    ExportRefusal {stage:Stage::Stl,condition:None,witness:Some(at.map(|x| x/scale)),
        message:format!("`{solid}`: {} of {} STL triangles have no area as written, {on}; the first ({how}, {} long and {} thick) \
            is near ({:.4}, {:.4}, {:.4}) mm on {}{beside}{sliver}",flat.len(),m.tris.len(),length_text(long),length_text(thick),
            at[0],at[1],at[2],name(of))}
}

/// **A sliver the built solid holds, said** (#836): what `slivers` finds, as a host says it
/// beside the file it wrote — a warning, not a refusal: the B-rep is exact, and what it holds is
/// what was drawn.
#[derive(Clone,Debug)]
pub struct Sliver {
    pub message: String,
    /// A point of the first sliver, in model units (`flattened`'s witness).
    pub witness: [f64;3],
}

/// **The slivers solid `body`'s exact build holds**, said by face name and with a point (#836): a
/// face thinner than the export's tolerance (`brep::sliver::slivers`, the fabrication tolerance where
/// none is named) or an edge shorter than it, wherever the solid stands — the STEP, a written STL and
/// a picture each say it, where once only an STL that float32 flattened did (`flattened`). An end
/// all but flush with a face whose walls let it move is moved onto it by the body's Booleans
/// (`brep::flush`), so what is said here is a step the drawing holds: one end standing off the
/// other's face by less than can be made. `None` where the solid holds none.
pub fn slivers(sk: &Sketch,body: usize,exact: &Exact,tolerance: Option<Tolerance>) -> Option<Sliver> {
    said_slivers(sk,body,&exact.solid,[0.;3],tolerance)
}

/// `slivers` of solid `i` as the drawing holds its exact B-rep (`Sketch::exact_solid`; a swept
/// one's as an export or a picture supplied it): what a picture of it says beside it. `None` where
/// it holds none, or the drawing holds no exact build of it.
pub fn slivers_drawn(sk: &Sketch,i: usize,tolerance: Option<Tolerance>) -> Option<Sliver> {
    let x = sk.exact_solid(i).ok()?;
    said_slivers(sk,i,&x.brep,x.origin.map(|k| k*x.mm),tolerance)
}

/// **The rounds and chamfers of a body**, by the key their faces are named under in its build, each
/// with its word (#1874): the regions over a body's faces the lowering table recognises.
struct Rounds(std::collections::BTreeMap<String,&'static str>);

impl Rounds {
    fn of(sk: &Sketch,body: usize) -> Rounds {
        use crate::model::SolidDef;
        Rounds(crate::solid::document::operand_primitives(sk,body).into_iter().filter_map(|(key,(_,i))| {
            let SolidDef::Region {terms,..} = &sk.solids[i as usize].def else { return None };
            if !crate::solid::faces::terms_read_faces(terms) { return None }
            let word = match crate::solid::lowering::face_name(sk,terms)? { "flat" => "chamfer",_ => "round" };
            Some((key,word))
        }).collect())
    }

    /// The words that made face `f`: its solid's, or, of one its construction named by no solid
    /// (the pieces of several regions built as one), each of the body's. Empty where none did.
    fn made(&self,f: &super::topo::Face) -> std::collections::BTreeSet<&'static str> {
        if f.name.solid.is_empty() { return self.0.values().copied().collect() }
        self.0.get(&f.name.solid).copied().into_iter().collect()
    }

    /// What leaves a sliver on faces `of` standing between faces `beside`, where a round does: the
    /// thin face its own, or every face it is thin between (a strip of a rib's side left between a
    /// round's two pieces). `None` where some other face has a part in it.
    fn leaving(&self,faces: &[super::topo::Face],of: &[usize],beside: &[usize]) -> Option<String> {
        [of,beside].into_iter().find_map(|fs| {
            let made: Vec<_> = fs.iter().map(|&f| self.made(&faces[f])).collect();
            (!made.is_empty() && made.iter().all(|m| !m.is_empty())).then(|| {
                let words: std::collections::BTreeSet<_> = made.into_iter().flatten().collect();
                words.into_iter().rev().collect::<Vec<_>>().join(" or ")
            })
        })
    }
}

/// What a sliver a round leaves is said as (#1874): the drawing has no cut's end there to move, and
/// none is offered; nor another radius, which may leave one as thin (a foot across a shaft's cylinder
/// onto its cone does at 1, 2 and 3 mm).
fn left_by(word: &str) -> String {
    format!("The {word} leaves it, where it ends all but on another face or another {word}'s end: it is the {word}'s \
        own, and the drawing has no cut's end there to move")
}

/// `slivers` of `b`, a build of solid `body` standing `at` (mm) from where its B-rep is drawn.
fn said_slivers(sk: &Sketch,body: usize,b: &Brep,at: [f64;3],tolerance: Option<Tolerance>) -> Option<Sliver> {
    use super::sliver::Thin;
    use crate::vocab::all_of;
    let bar = tolerance.unwrap_or(Tolerance::FABRICATION).millimetres;
    let found = super::sliver::slivers(b,bar);
    let first = found.first()?;
    let name = |f: usize| face_name(b.faces(),f as u32);
    // (each name once: the faces of a body a file gives are all said alike, by the body)
    let names = |of: &[usize]| {
        let mut said: Vec<String> = Vec::new();
        for &f in of { let n = name(f); if !said.contains(&n) { said.push(n) } }
        all_of(&said)
    };
    let solid = sk.solid_name(body);
    let faces = found.iter().filter(|s| matches!(s.thin,Thin::Face(_))).count();
    let edges = found.len()-faces;
    let count = |n: usize,one: &str| if n == 1 { crate::model::article(one) } else { format!("{n} {one}s") };
    let against = format!("the export's {}",length_text(bar));
    let counted = match (faces,edges) {
        (0,e) => format!("{} shorter than {against}",count(e,"edge")),
        (f,0) => format!("{} thinner than {against}",count(f,"face")),
        (f,e) => format!("{} thinner than {against} and {} shorter than it",count(f,"face"),count(e,"edge")),
    };
    let what = match first.thin {
        Thin::Face(f) => format!("{}, {} across",name(f),length_text(first.size)),
        Thin::Edge(_) => format!("an edge of {}, {} long",names(&first.of),length_text(first.size)),
    };
    let beside = if first.beside.is_empty() { String::new() } else { format!(", beside {}",names(&first.beside)) };
    let at = crate::space::add(first.at,at);
    let scale = cad::millimetres(sk);
    // a body a file gives untouched (#993 stage 2): no cut of the document's ends there, so there
    // is no end to move; the sliver is the file's, and is written as the file gives it
    let advice = match given_read(sk,body) {
        Some((given,true)) => format!("The file `{given}` gives it so, and the document states nothing of it: it is \
            written as it is given"),
        _ if let Some(word) = Rounds::of(sk,body).leaving(b.faces(),&match first.thin {
            Thin::Face(f) => vec![f],
            Thin::Edge(_) => first.of.clone(),
        },&first.beside) => left_by(&word),
        _ => "A sliver that thin is most often where one cut ends all but flush with another's face: move that end onto \
            the face or clear of it".to_string(),
    };
    Some(Sliver {witness:at.map(|x| x/scale),
        message:format!("`{solid}` holds {counted}: the first, {what}{beside}, near ({:.4}, {:.4}, {:.4}) mm. {advice}",
            at[0],at[1],at[2])})
}

/// A face of a built solid as a reader writes it (`face 3` where it has no name; a face of a body
/// a file gives, which no written path reaches, as a face of that body: `vocab::face_quoted`).
fn face_name(faces: &[super::topo::Face],f: u32) -> String {
    faces.get(f as usize).map(|x| crate::solid::exact::joined(&x.name))
        .filter(|n| !crate::vocab::public_path(n).is_empty())
        .map_or_else(|| format!("face {f}"),|n| crate::vocab::face_quoted(&n))
}

/// A length in millimetres, written in the unit that suits it.
fn length_text(mm: f64) -> String {
    // read after rounding to three places, so a micrometre is never `1000.000 nm`
    if mm >= 0.9995 { format!("{mm:.3} mm") } else if mm >= 0.9995e-3 { format!("{:.3} µm",mm*1e3) } else { format!("{:.3} nm",mm*1e6) }
}

/// A swept body's STL held to its material field: no cluster of microscopic triangles, and every
/// probe a little off each side of the mesh read on the side the mesh says (an indexed body's turned
/// into one sector and read by the cuts that reach it).
pub fn field_agreement(sk: &Sketch,body: usize,stl: &[u8],tolerance: Option<Tolerance>,indexed: Option<([f64;3],[f64;3],usize)>,say: &Say)
    -> Result<(),ExportRefusal> {
    let mesh = |message: String| ExportRefusal::at(Stage::Mesh,message);
    let refused = |message: String| ExportRefusal::at(Stage::Agreement,message);
    let scale = cad::millimetres(sk);
    let started = crate::clock::Instant::now();
    let (vertices,triangles) = agreement::stl_triangles(stl,scale).map_err(mesh)?;
    let under = tolerance.map_or(contracts::TINY_AREA,|t| (t.deflection()/10.).dpowi(2));
    let tiny = contracts::tiny_triangles_under(&vertices,&triangles,scale,under);
    (say.stage)(&format!("mesh: {} of {} triangles under {:.1e} mm², at most {} in a millimetre cube",tiny.count,tiny.total,
        tiny.under,tiny.densest));
    tiny.clustered().map_err(mesh)?;
    (say.mark)(Stage::Mesh);
    let field = MaterialField::published(sk,body,cad::AXIS_TOLERANCE).map_err(refused)?;
    let [offset,confirm,value_tolerance] = tolerance.map_or([0.1,0.025,0.02],|t| t.probe());
    let options = agreement::Options {offset:offset/scale,confirm:confirm/scale,
        mesh:tolerance.map_or(GROSS,|t| t.deflection())/scale,value_tolerance:value_tolerance/scale,..Default::default()};
    let (report,how) = match indexed {
        Some((origin,axis,count)) => {
            let at = agreement::Indexed {origin:origin.map(|x| x/scale),axis,count};
            let (report,folding) = agreement::of_triangles_indexed(&vertices,&triangles,&field,at,cad::POSE_CACHE,&options).map_err(refused)?;
            (report,if folding.alike {
                format!(", each turned into one sector and read there by {} of its {} cuts (the rest proved clear of {} boxes about it; \
                    {} probes outside them read where they stand)",folding.kept,folding.operands,folding.cells,folding.whole)
            } else { ", each where it stands (the field did not read alike turned by a pitch)".into() })
        }
        None => (agreement::of_triangles_parallel(&vertices,&triangles,&field,cad::POSE_CACHE,&options).map_err(refused)?,String::new()),
    };
    let off = if tolerance.is_some() { format!("{:.4}",options.offset*scale) } else { format!("{:.2}",options.offset*scale) };
    (say.stage)(&format!("field agreement: {} places on {} of {} triangles probed {off} mm off each side{how}, {} probes unresolved, \
        {} withdrawn beside another face, {} disagree ({:?})",report.places,report.probed_triangles,report.triangles,
        report.unresolved,report.withdrawn,report.disagreements.len(),started.elapsed()));
    if report.agrees() { (say.mark)(Stage::Agreement); return Ok(()) }
    Err(ExportRefusal {stage:Stage::Agreement,condition:None,witness:report.disagreements.first().map(|d| d.point),
        message:format!("`{}`: the exported surface disagrees with the material field at {} of {} probes; nothing was written",
        sk.solid_name(body),report.disagreements.len(),report.probes)})
}

/// **No piece the drawing leaves is missing from a swept body** (#699): `field_agreement` probes off
/// the faces the body has, so a piece left out whole, with its faces, was seen by no probe of it. Its
/// blanks are probed for one instead (`agreement::missing`), read against its `mesh`, as it is
/// written. A backstop, sampled: what is smaller than the spacing it says may still be missed. A
/// swept body that brings no blank is not probed, which is said.
pub fn nothing_missing(sk: &Sketch,body: usize,exact: &Exact,mesh: &super::mesh::Mesh,tolerance: Option<Tolerance>,say: &Say)
    -> Result<(),ExportRefusal> {
    let refused = |message: String| ExportRefusal::at(Stage::Agreement,message);
    let name = sk.solid_name(body);
    if exact.blanks.is_empty() {
        (say.stage)(&format!("missing pieces: `{name}` not probed, its build having no blank to probe"));
        return Ok(())
    }
    let started = crate::clock::Instant::now();
    let scale = cad::millimetres(sk);
    let field = MaterialField::published(sk,body,cad::AXIS_TOLERANCE).map_err(refused)?;
    let [offset,confirm,value_tolerance] = tolerance.map_or([0.1,0.025,0.02],|t| t.probe());
    let options = agreement::Options {offset,confirm,value_tolerance,..Default::default()};
    let located = super::query::Located::owned(exact.solid.clone(),1e-7);
    let blanks: Vec<&Brep> = exact.blanks.iter().map(|b| &**b).collect();
    let found = agreement::missing(&blanks,&located,mesh,&field,scale,&options).map_err(refused)?;
    (say.stage)(&format!("missing pieces: {} probes in the blank, {offset:.4} mm in from its faces no more than {:.3} mm apart and \
        through its box {:.3} mm apart; {} in material the solid has not, {} undecided ({:?})",found.probes,found.spacing[0],
        found.spacing[1],found.absent.len(),found.unresolved,started.elapsed()));
    let Some((at,depth)) = found.absent.iter().copied().max_by(|a,b| a.1.total_cmp(&b.1)) else { return Ok(()) };
    Err(ExportRefusal {stage:Stage::Agreement,condition:None,witness:Some(at.map(|x| x/scale)),
        message:format!("`{name}`: the exported solid is missing material the drawing leaves, {} inside it at \
            [{:.4}, {:.4}, {:.4}] mm; nothing was written",length_text(depth),at[0],at[1],at[2])})
}

/// **An object's exact surface as the page draws it** (#670): its B-rep (a pattern's patterned, a
/// swept body's whole, a static body's as its recipe builds it) meshed at the solid's own mesh
/// unit, in model units and world coordinates; what the mesh says of itself (`faces`: each
/// triangle's B-rep face — the sector's for a pattern, so every copy of a face is one face —
/// whether each face is curved, each face's name as `solid::exact::named` writes it, the B-rep's
/// edges as polylines through the vertices and the solid's exact volume, model units cubed); and
/// what the solid read when it was built (`solid::reads`), which a sketch it is supplied to holds
/// it current against (`Sketch::supply_object`).
#[derive(Clone,Debug,Default)]
pub struct Display { pub vertices: Vec<[f64;3]>,pub triangles: Vec<[u32;3]>,pub faces: crate::solid::ExactFaces,pub reads: Vec<f64> }

/// What `Display::bytes` writes first: the format's number, which `Display::read` holds a buffer to.
const DISPLAY_FORMAT: f64 = 3.;
/// How many doubles head the buffer.
const DISPLAY_HEAD: usize = 9;

impl Display {
    /// **The surface as one buffer** (little-endian), the form it crosses between cores and is kept
    /// in by a host: nine doubles — the format, the vertices, triangles, faces and edges counted,
    /// the volume, the names' bytes, the edges' words and the numbers read — then three doubles a
    /// vertex, each face's exact area and the numbers read; then 32-bit words: three a triangle, a face a triangle, 0 or 1
    /// a face (curved), and each edge as its points counted, its two faces, 0 or 1 (smooth) and
    /// its points; then the faces' names in UTF-8, one a line.
    pub fn bytes(&self) -> Vec<u8> {
        let f = &self.faces;
        let names = f.names.join("\n");
        let words: usize = f.edges.iter().map(|e| 4+e.points.len()).sum();
        let mut out = Vec::with_capacity(8*(DISPLAY_HEAD+3*self.vertices.len()+f.areas.len()+self.reads.len())
            +4*(4*self.triangles.len()+f.smooth.len()+words)+names.len());
        let head = [DISPLAY_FORMAT,self.vertices.len() as f64,self.triangles.len() as f64,f.smooth.len() as f64,
            f.edges.len() as f64,f.volume,names.len() as f64,words as f64,self.reads.len() as f64];
        for x in head.iter().chain(self.vertices.iter().flatten()).chain(&f.areas).chain(&self.reads) { out.extend(x.to_le_bytes()); }
        let mut word = |w: u32| out.extend(w.to_le_bytes());
        for &i in self.triangles.iter().flatten() { word(i) }
        for &k in &f.of { word(k) }
        for &m in &f.smooth { word(m as u32) }
        for e in &f.edges {
            word(e.points.len() as u32); word(e.faces[0]); word(e.faces[1]); word(e.smooth as u32);
            for &p in &e.points { word(p) }
        }
        out.extend(names.as_bytes());
        out
    }

    /// The surface `bytes` wrote, or why `b` is none: a buffer crosses from another core or a
    /// host's store, so every count and index is held to what is there.
    pub fn read(b: &[u8]) -> Result<Display,String> {
        let bad = |what: &str| format!("an exact surface's buffer {what}");
        let double = |k: usize| -> Option<f64> { Some(f64::from_le_bytes(b.get(8*k..8*k+8)?.try_into().ok()?)) };
        let count = |k: usize| double(k).filter(|x| *x >= 0. && x.fract() == 0. && *x <= u32::MAX as f64).map(|x| x as usize);
        if double(0) != Some(DISPLAY_FORMAT) { return Err(bad("is of another format")) }
        let [nv,nt,nf,ne,nn,nw,nr] = [1,2,3,4,6,7,8].map(count);
        let (Some(nv),Some(nt),Some(nf),Some(ne),Some(nn),Some(nw),Some(nr)) = (nv,nt,nf,ne,nn,nw,nr) else {
            return Err(bad("counts what is no count")) };
        let volume = double(5).filter(|v| v.is_finite()).ok_or_else(|| bad("holds a volume that is no number"))?;
        let words = 3*nt+nt+nf+nw;
        let at = 8*(DISPLAY_HEAD+3*nv+nf+nr);
        if b.len() != at+4*words+nn { return Err(bad("is not as long as it says")) }
        let vertices: Vec<[f64;3]> = (0..nv).map(|v| std::array::from_fn(|k| double(DISPLAY_HEAD+3*v+k).unwrap_or(f64::NAN))).collect();
        if vertices.iter().flatten().any(|x| !x.is_finite()) { return Err(bad("places a vertex nowhere")) }
        let areas: Vec<f64> = (0..nf).map(|k| double(DISPLAY_HEAD+3*nv+k).unwrap_or(f64::NAN)).collect();
        let reads: Vec<f64> = (0..nr).map(|k| double(DISPLAY_HEAD+3*nv+nf+k).unwrap_or(f64::NAN)).collect();
        let w: Vec<u32> = b[at..at+4*words].chunks_exact(4).map(|c| u32::from_le_bytes([c[0],c[1],c[2],c[3]])).collect();
        let triangles: Vec<[u32;3]> = w[..3*nt].chunks_exact(3).map(|c| [c[0],c[1],c[2]]).collect();
        let of = w[3*nt..4*nt].to_vec();
        let smooth = w[4*nt..4*nt+nf].iter().map(|&m| m != 0).collect();
        let mut edges = Vec::with_capacity(ne);
        let mut k = 4*nt+nf;
        for _ in 0..ne {
            let n = *w.get(k).ok_or_else(|| bad("ends inside an edge"))? as usize;
            let e = w.get(k+1..k+4+n).ok_or_else(|| bad("ends inside an edge"))?;
            edges.push(crate::solid::ExactEdge {points:e[3..].to_vec(),faces:[e[0],e[1]],smooth:e[2] != 0});
            k += 4+n;
        }
        if k != words { return Err(bad("holds more edge words than its edges")) }
        let names = std::str::from_utf8(&b[at+4*words..]).map_err(|_| bad("names a face in what is no text"))?;
        let names: Vec<String> = if names.is_empty() && nf != 1 { Vec::new() } else { names.split('\n').map(str::to_string).collect() };
        let faces = crate::solid::ExactFaces {of,smooth,volume,areas,names,edges};
        crate::solid::field_mesh::exact_checked(&vertices,&triangles,&faces).map_err(|e| bad(&e))?;
        Ok(Display {vertices,triangles,faces,reads})
    }

    /// The surface as a sketch is given it (`Sketch::supply_field`): finished, exact.
    pub fn surface(&self) -> crate::solid::FieldSurface { self.clone().into_surface().0 }

    /// `surface`, and what the solid read, moved out rather than copied.
    pub fn into_surface(self) -> (crate::solid::FieldSurface,Vec<f64>) {
        (crate::solid::FieldSurface {vertices:self.vertices,triangles:self.triangles,provisional:false,exact:Some(self.faces)},self.reads)
    }
}

/// Where a body's exact build stands, a stage at a time (`Builder::step`).
enum State {
    /// A body with no sweep: built from its recipe as the export builds it (`exact`), at once.
    Static,
    Admit,
    Prepare(admission::Admission),
    Sheets(super::sweep::Prepared,Vec<super::sweep::sheet::Fitted>),
    Plan(super::sweep::Prepared,Vec<super::sweep::sheet::Fitted>),
    Cut(super::sweep::Prepared,Vec<super::sweep::sheet::Fitted>,super::sweep::Plan),
    Finish(super::sweep::Cut),
    /// A body built from swept material: its operands that hold sweeps built in turn, each by a
    /// build of its own (`Build::parts`), then combined with the rest by the body rule.
    Parts,
    Compose,
    Mesh(super::sweep::Built),
    /// An operand's build finished, its B-rep moved where it stands, for the body built from it.
    Built(Brep),
    Done(Display),
    Failed,
}

/// **An object's exact surface, built a stage at a time** (#670) — a swept body admitted, its
/// blank, each sweep's sheet, its sector's premises, the cut, the pattern, the mesh; a static body
/// built from its recipe and meshed — so a host that cannot hear from a call while it runs (a
/// page's worker: the core's module has no imports) can say between stages what it is doing, and
/// stop between them for a newer drawing. Every object is built by it, one builder whatever the
/// body: the stages are `export::exact`'s, a static body's that one call, without a file written
/// or the field's agreement asked — what it builds is for looking at — and a refusal is the
/// export's, its stage and its words, never a field meshed in its place. A placement of a binding
/// is its representative's build moved: a host asks one build a binding (`Sketch::object_jobs`).
pub struct Builder { sk: Sketch,build: Build,lines: std::sync::Mutex<Vec<String>> }

/// One body's stages (`Builder`): the object's, or, where a body is built from swept material,
/// each of its operands that hold sweeps, as `compose` builds them — a compound of two shaped
/// gears, a body made of one made of a shaped blank — each to its B-rep, to any depth.
struct Build {
    /// The solid this build was asked for: the object, or an operand of the body built from it.
    asked: usize,
    /// The body its stages build: `asked`, or the swept body it places (`x in f`, #619).
    body: usize,
    recipe: cad::StaticRecipe,
    state: State,
    /// The stages this build has run itself, its parts' aside.
    done: usize,
    /// Where `asked` places the body built (mm), where it is a placement.
    moved: Option<super::geom::Rigid>,
    /// Whether its sweeps were all planar or subtractions, built within their envelopes: no
    /// sheet, plan or cut stage is run, nor counted.
    enveloped: bool,
    /// The builds of the operands of `body` that hold swept material, where it is built from it.
    parts: Vec<Build>,
    /// Whether the build ends at its B-rep (`State::Built`), for the body built from it, unmeshed.
    part: bool,
    /// What the solid asked for read (`solid::reads`), which its display carries.
    reads: Vec<f64>,
    /// The copy of the drawing its stages read where `body` cuts a union's sweep, the cut written
    /// as each member's (`solid::distributed`, #684 C); the builder's own drawing otherwise.
    lowered: Option<Sketch>,
}

impl Builder {
    /// The build of solid `body` of `sk` (a copy of the sketch is kept), or why it has none.
    pub fn new(sk: &Sketch,body: usize) -> Result<Builder,ExportRefusal> {
        if !crate::solid::EVALUATES { return Err(ExportRefusal::at(Stage::Blank,crate::solid::UNEVALUATED)) }
        if body >= sk.solids.len() { return Err(ExportRefusal::at(Stage::Blank,"no such solid in this drawing")) }
        let mut build = Build::new(sk,body,false)?;
        build.reads = crate::solid::reads(sk,body,0.);
        Ok(Builder {sk:sk.clone(),build,lines:Default::default()})
    }
    /// The build of solid `body` without the rounds and chamfers refused in it
    /// (`solid::without::refused`, #961): what a page draws beside the refusal.  `None` where nothing
    /// was refused that can be left out.
    pub fn without_refused(sk: &Sketch,body: usize) -> Option<Builder> {
        if !crate::solid::EVALUATES || body >= sk.solids.len() { return None }
        let (without,_) = crate::solid::without::refused(sk,body)?;
        let mut build = Build::new(&without,body,false).ok()?;
        // (against what the drawing's own solid reads, so it is drawn while that is refused)
        build.reads = crate::solid::reads(sk,body,0.);
        Some(Builder {sk:without,build,lines:Default::default()})
    }
    /// Run the next stage: `Ok(true)` once the surface is built, or the refusal that stopped it.
    pub fn step(&mut self) -> Result<bool,ExportRefusal> {
        let lines = &self.lines;
        let say = Say {stage:&|line: &str| lines.lock().unwrap_or_else(|e| e.into_inner()).push(line.to_string()),mark:&|_| {}};
        self.build.step(&self.sk,&say)?;
        Ok(matches!(self.build.state,State::Done(_)))
    }
    /// What the next stage does, in a page's words.
    pub fn doing(&self) -> String { self.build.doing(&self.sk) }
    /// The stages run, and their number in all: admission, the blank, a sheet a distinct sweep, the
    /// plan, the cut, the pattern and the mesh — a body whose sweeps are built within their
    /// envelopes runs no sheet, plan or cut, and counts none once that is known; a static body's
    /// build and its mesh; a body built from swept material, each of its swept operands' stages
    /// but the mesh, its combining and its mesh.
    pub fn stages(&self) -> (usize,usize) { self.build.stages() }
    /// The last thing a stage said (its own words: what it built, and in what time).
    pub fn said(&self) -> Option<String> { self.lines.lock().unwrap_or_else(|e| e.into_inner()).last().cloned() }
    /// The surface, once built.
    pub fn display(&self) -> Option<&Display> { match &self.build.state { State::Done(d) => Some(d),_ => None } }
}

impl Build {
    /// The build of solid `asked`: an object's (meshed), or a `part`'s (its B-rep).
    fn new(sk: &Sketch,asked: usize,part: bool) -> Result<Build,ExportRefusal> {
        let build = |body,state,recipe,moved,parts| Build {asked,body,recipe,state,done:0,moved,enveloped:false,parts,part,reads:Vec::new(),
            lowered:None};
        let none = cad::StaticRecipe::default;
        // a body no sweep reaches is built as the export builds it, a stage, then meshed
        if !cad::contains_sweep(sk,asked) { return Ok(build(asked,State::Static,none(),None,Vec::new())) }
        // (a mirrored instance's own is built where its preimage stands; read from outside it, it
        // would be cut unreflected)
        if let Some(i) = reached_mirrored(sk,asked,&|i| sk.reads_reflected(i,asked) && cad::contains_sweep(sk,i)) {
            return Err(ExportRefusal::at(Stage::Blank,cad::unreflected(&sk.solid_name(i))))
        }
        // a placement of a swept body (`x in f`): the body it places, built and moved (#619)
        let (body,moved) = cad::placed_swept(sk,asked).at(Stage::Blank)?
            .map_or((asked,None),|(inner,pose)| (inner,Some(super::sweep::sector::placed(pose,cad::millimetres(sk)))));
        // a body built from swept material: each of its operands holding sweeps built, then combined
        let swept = cad::swept_operands(sk,body);
        if !swept.is_empty() {
            no_swept_cut(sk,body)?;
            let parts = swept.into_iter().map(|o| Build::new(sk,o,true)).collect::<Result<Vec<_>,_>>()?;
            return Ok(build(body,State::Parts,none(),moved,parts))
        }
        // one rounded where its sweeps cut it: its rounds are on no blank, and it is built whole (#1979)
        if rounds_the_cut(sk,body) { return Ok(build(asked,State::Static,none(),None,Vec::new())) }
        // a sweep under a driven joint is its joint's over the law's range (#684 L), and a cut of a
        // union's sweep a cut of each member's (#684 C): the stages read the copy of the drawing
        // that writes it so, and where every member's sweep is a ball's tube the body is static
        // material there, built as the export builds it
        let lowered = crate::solid::lowered(sk,body);
        let own = matches!(sk.solids[body].def,crate::model::SolidDef::Swept {..});
        let state = match &lowered { _ if own => State::Static,Some(l) if !cad::contains_sweep(l,body) => State::Static,_ => State::Admit };
        let recipe = match state {
            State::Static => none(),
            _ => cad::recipe_static(lowered.as_ref().unwrap_or(sk),body).at(Stage::Blank)?,
        };
        if matches!(state,State::Admit) && recipe.sweeps.is_empty() {
            return Err(ExportRefusal::at(Stage::Blank,format!("`{}` cuts no sweep",sk.solid_name(body))))
        }
        // a static copy builds the solid asked, its placement as the export reads it
        let (body,moved) = if matches!(state,State::Static) { (asked,None) } else { (body,moved) };
        Ok(Build {lowered,..build(body,state,recipe,moved,Vec::new())})
    }
    /// Whether the build has come to its end: its display, or a part's B-rep.
    fn finished(&self) -> bool { matches!(self.state,State::Done(_) | State::Built(_)) }
    /// Run the next stage: a part's, where its parts are still being built.
    fn step(&mut self,sk: &Sketch,say: &Say) -> Result<(),ExportRefusal> {
        if let State::Parts = self.state {
            let part = self.parts.iter_mut().find(|p| !p.finished()).expect("a part left to build");
            part.step(sk,say)?;
            if self.parts.iter().all(Build::finished) { self.state = State::Compose; }
            return Ok(())
        }
        let state = std::mem::replace(&mut self.state,State::Failed);
        let was_prepare = matches!(state,State::Prepare(_));
        let lowered = self.lowered.take();
        let next = self.advance(lowered.as_ref().unwrap_or(sk),state,say);
        self.lowered = lowered;
        let next = next?;
        self.enveloped |= was_prepare && matches!(next,State::Finish(_));
        self.done += 1;
        self.state = next;
        Ok(())
    }
    /// The state after `state`'s stage.
    fn advance(&mut self,sk: &Sketch,state: State,say: &Say) -> Result<State,ExportRefusal> {
        let (body,recipe) = (self.body,&self.recipe);
        Ok(match state {
            State::Static => {
                let solid = exact(sk,body,None,None,say)?.solid;
                // (a mirrored instance's is handed over where its preimage stands, as a swept one is
                // built: the sketch it is supplied to reflects it, `Sketch::bound`, #1835)
                let solid = match cad::reflection(sk,body) {
                    Some(m) => solid.reflected(&m).map_err(|e| ExportRefusal::at(Stage::Blank,format!("`{}` mirrored: {e}",sk.solid_name(body))))?,
                    None => solid,
                };
                // (a part is static only where a union it cuts is distributed into balls' tubes)
                if self.part { State::Built(solid) } else { State::Mesh(super::sweep::Built::Whole(solid)) }
            }
            State::Admit => State::Prepare(admission::admit_body(sk,body,&DISPLAY_ADMISSION)?),
            State::Prepare(admitted) => {
                let prepared = super::sweep::prepare(sk,body,recipe,&admitted,say)?;
                // a body whose sweeps cut the blank themselves is built whole: no sheet, no sector
                match super::sweep::whole(sk,body,recipe,&prepared,None,say) {
                    Some(solid) => State::Finish(super::sweep::Cut::Whole(solid?)),
                    None => State::Sheets(prepared,Vec::new()),
                }
            }
            State::Sheets(prepared,mut sheets) => {
                sheets.push(super::sweep::sheet(&prepared,sheets.len(),None,say)?);
                if sheets.len() == prepared.sweeps() { State::Plan(prepared,sheets) } else { State::Sheets(prepared,sheets) }
            }
            State::Plan(prepared,sheets) => { let plan = super::sweep::plan(sk,body,recipe,&prepared,&sheets,say); State::Cut(prepared,sheets,plan) }
            State::Cut(prepared,sheets,plan) => State::Finish(super::sweep::cut(sk,body,recipe,&prepared,&sheets,plan,None,say)?),
            State::Finish(cut) => {
                let mut built = super::sweep::finish(cut,say)?;
                match &self.moved {
                    Some(m) if m.reflects() => built = super::sweep::Built::Whole(imaged(&built.into_solid(),m,&sk.solid_name(self.asked))?),
                    Some(m) => built = built.moved(m),
                    None => {}
                }
                if !self.part { State::Mesh(built) } else {
                    let solid = built.into_solid();
                    if solid.faces().is_empty() { return Err(emptied(sk,body)) }
                    State::Built(solid)
                }
            }
            State::Compose => {
                let mut parts: Vec<(usize,Option<Brep>)> = self.parts.iter_mut().map(|p| (p.asked,p.take())).collect();
                let (solid,emptied) = combine(sk,body,&mut |o,over| match parts.iter_mut().find(|(k,b)| *k == o && b.is_some()) {
                    Some((_,b)) => Ok(b.take().expect("a part's build")),
                    None if cad::contains_sweep(sk,o) => Err(ExportRefusal::at(Stage::Fuse,"the swept body is used twice")),
                    None => built_static(sk,body,o,over),
                })?;
                if let Some(why) = emptied { return Err(empty(&sk.solid_name(body),&why)) }
                (say.stage)(&format!("`{}` combined from its swept material",sk.solid_name(body)));
                let solid = match &self.moved { Some(m) => imaged(&solid,m,&sk.solid_name(self.asked))?,None => solid };
                if self.part { State::Built(solid) } else { State::Mesh(super::sweep::Built::Whole(solid)) }
            }
            State::Mesh(built) => State::Done(display(sk,&built,self.reads.clone())?),
            State::Parts => unreachable!("a body's parts are stepped by `step`"),
            done @ (State::Done(_) | State::Built(_)) => done,
            State::Failed => return Err(ExportRefusal::at(Stage::Blank,"the build has failed already")),
        })
    }
    /// A finished part's B-rep, taken for the body built from it.
    fn take(&mut self) -> Option<Brep> {
        match std::mem::replace(&mut self.state,State::Failed) { State::Built(solid) => Some(solid),other => { self.state = other; None } }
    }
    /// What the next stage does, in a page's words.
    fn doing(&self,sk: &Sketch) -> String {
        let own = self.lowered.as_ref().unwrap_or(sk);
        let name = |k: usize,p: &super::sweep::Prepared| format!("fitting the sheet of `{}` ({} of {})",p.sweep_name(own,k),k+1,p.sweeps());
        match &self.state {
            State::Static => "building the solid from its recipe".into(),
            State::Admit => "admitting its sweeps to the generating class".into(),
            State::Prepare(_) => "building the blank".into(),
            State::Sheets(p,sheets) => name(sheets.len(),p),
            State::Plan(..) => "laying out the sector".into(),
            State::Cut(_,_,super::sweep::Plan::Sector(_)) => "cutting the sector by its sheets".into(),
            State::Cut(_,_,super::sweep::Plan::Whole(_)) => "cutting the blank by its sheets".into(),
            State::Finish(_) => "turning the sector round".into(),
            State::Parts => self.parts.iter().find(|p| !p.finished()).map_or_else(|| "adding the rest of the body".into(),|p| p.doing(sk)),
            State::Compose => "adding the rest of the body".into(),
            State::Mesh(_) => "meshing the exact surface".into(),
            State::Done(_) | State::Built(_) => "built".into(),
            State::Failed => "failed".into(),
        }
    }
    /// The stages run, and their number in all (`Builder::stages`).
    fn stages(&self) -> (usize,usize) {
        let mesh = usize::from(!self.part);
        if !self.parts.is_empty() {
            let (done,total) = self.parts.iter().map(Build::stages).fold((0,0),|(a,b),(c,d)| (a+c,b+d));
            return (self.done+done,total+1+mesh)
        }
        // (a static body's recipe lists no sweep: a swept one's always does)
        if self.recipe.sweeps.is_empty() { return (self.done,1+mesh) }
        if self.enveloped { return (self.done,3+mesh) }
        let mut sweeps: Vec<usize> = self.recipe.sweeps.iter().map(|s| s.swept).collect();
        sweeps.sort(); sweeps.dedup();
        (self.done,5+sweeps.len()+mesh)
    }
}

/// Every swept object of `sk` given its exact B-rep where this kernel builds one (`exact`, at the
/// gross bars), so that what reads the object's surface — a drawing's views and sections, its
/// silhouettes traced on the surfaces — reads the B-rep, as it reads a static solid's; a field is
/// meshed only for an object whose build is refused.
pub fn supply_exact(sk: &Sketch) { supply_each(sk,sk.field_jobs().into_iter().map(|j| j.solid)) }

/// Give the drawing `body`'s exact B-rep as an export `built` it, where it holds none yet: what a
/// host reads of the body after, a picture, then reads that build rather than building it again
/// or meshing its field (#592).  A swept body's is about the world's origin, as `supply_exact`
/// gives it; a static one's about its own (`solid::exact::about_origin`), and none is given for a
/// solid of a binding, which its representative's build places, or one reaching a mirrored solid.
/// The B-rep is the export's: the same solid as the drawing's own build, its faces named by its
/// recipe, so a host gives it to what only looks at the solid.
pub fn supply(sk: &Sketch,body: usize,built: &Exact) {
    if sk.supplied_exact_solid(body).is_some() { return }
    if built.swept {
        let mm = cad::millimetres(sk);
        sk.supply_exact_solid(body,crate::solid::exact::named(built.solid.clone(),mm,[0.;3],Default::default()));
    } else if sk.solids[body].binding.is_none() && !mirrored_within(sk,body) {
        sk.supply_exact_solid(body,crate::solid::exact::about_origin(sk,body,&built.solid));
    }
}

/// `supply_exact` for the swept solids `wanted` takes (by solid index), objects or not: a report
/// asked of one solid builds no other, and one asked of a body other solids are made from builds
/// it too — the wheel a frame stands (`x in f`) as well as the wheel standing, so the two read one
/// B-rep, moved, and neither a field (#619).
pub fn supply_exact_where(sk: &Sketch,wanted: &dyn Fn(usize) -> bool) {
    // what is wanted asked first: whether a solid is swept validates it, and a body rounded all
    // over is a region for each edge and corner, each lowered and gated to say so (#994)
    let _holding = sk.caches.held.open();
    supply_each(sk,(0..sk.solids.len()).filter(|&i| wanted(i) && sk.is_swept(i)))
}

/// Swept solid `i` given its exact B-rep where this kernel builds one and it holds none yet: what a
/// claim about it measures (#615), as a drawing reads it. A solid with no sweep reads its own build
/// already, and a refused build leaves its field to be meshed.
pub fn supply_exact_of(sk: &Sketch,i: usize) {
    supply_each(sk,std::iter::once(i).filter(|&i| i < sk.solids.len() && sk.is_swept(i)))
}

/// Each of the swept `solids` given its exact B-rep where this kernel builds one and it holds none.
/// One built with no face is given too: what the drawing reads of it is a body with no material,
/// its volume 0 (#618), where only a file of it is refused as empty (`exact`, #617).
fn supply_each(sk: &Sketch,solids: impl Iterator<Item=usize>) {
    // a sketch that leaves meshing to its host has its surfaces supplied by it
    if !crate::solid::EVALUATES || sk.field_meshing.get() != crate::solid::FieldMeshing::Now { return }
    for i in solids { supply_one(sk,i) }
}

/// Swept solid `i` given its exact B-rep where it holds none (`supply_each`).
fn supply_one(sk: &Sketch,i: usize) {
    if sk.supplied_exact_solid(i).is_some() { return }
    let mm = cad::millimetres(sk);
    // a body placed by a rigid motion is the body it places, supplied once and moved (#619): a
    // claim along a roll places a wheel at each pose, and each is that one build, not its own.
    // A supplied B-rep stands where it was built, about no origin, so the pose moves it whole
    if let Ok(Some((inner,pose))) = cad::placed_swept(sk,i) {
        if sk.is_swept(inner) { supply_one(sk,inner) }
        if let Some(x) = sk.supplied_exact_solid(inner) {
            let Ok(brep) = x.brep.placed(&super::sweep::sector::placed(pose,mm)) else { return };
            sk.supply_exact_solid(i,crate::solid::Exact {brep,mm,origin:[0.;3],leading:x.leading.clone(),named:x.named.clone()});
            return
        }
    }
    // admitted as a display is, which is looked at and not made
    let say = Say {stage:&|_: &str| {},mark:&|_| {}};
    let admitted = cad::swept_operands(sk,i).is_empty().then(|| admission::admit_body(sk,i,&DISPLAY_ADMISSION).ok()).flatten();
    let Ok(built) = build(sk,i,admitted.as_ref(),None,&say) else { return };
    sk.supply_exact_solid(i,crate::solid::exact::named(built.solid,mm,[0.;3],Default::default()));
}

/// The admission a display asks: a quarter of the export's samples each way, on both its grids. A
/// display is looked at, not made: a design the export's sampling would refuse is still refused
/// there, and the build's own stages refuse what they cannot construct. On a gear member it is a
/// second in the browser's core where the export's took six.
const DISPLAY_ADMISSION: admission::Options = admission::Options {rows:25,columns:100,coarse_rows:6,coarse_columns:360,
    axis_tolerance:cad::AXIS_TOLERANCE,margin:1e-6,root_tolerance:1e-9,least_factor:1e-3};

/// How far a display's mesh may sag, as a fraction of the solid's diagonal (a gear's 0.2 mm), and
/// how far its chords and facets may turn (radians): a gear's half-millimetre fillets are what an
/// export's 0.2 radians cut finest, and what a screen shows least. A gear member is then 17–26
/// thousand triangles, as many as its field's preview: at 0.05 mm and 0.5 rad it was 39–63
/// thousand, and a page panning and zooming the pair could not keep up.
const DISPLAY_SAG: f64 = 2e-3;
const DISPLAY_ANGULAR: f64 = 0.8;

/// How far two faces' normals may turn across an edge for the edge to be drawn as smooth
/// (radians): a round's tangent edge meets its faces within a kernel's rounding of each other, and
/// a crease worth seeing turns a degree and more.
const SMOOTH_EDGE: f64 = 1e-2;

/// A built body meshed for display, within `DISPLAY_SAG` of its size: its faces named as
/// `solid::exact::named` names them, and its edges read off the mesh (`display_edges`).
fn display(sk: &Sketch,built: &super::sweep::Built,reads: Vec<f64>) -> Result<Display,ExportRefusal> {
    let mm = cad::millimetres(sk);
    let size = match built { super::sweep::Built::Sector {pattern,..} => pattern.solid.size(),super::sweep::Built::Whole(solid) => solid.size() };
    let bar = DISPLAY_SAG*size;
    // (a pattern's volume is its sector's times its copies, which are turns of it: measured whole,
    // a gear's 291 faces took seconds where its sector's 11 take a few hundredths)
    let (m,faces,volume) = match built {
        super::sweep::Built::Sector {sector,pattern} => (pattern.mesh(bar,DISPLAY_ANGULAR).at(Stage::Mesh)?,pattern.sector().faces(),
            super::props::volume(&sector.piece)*sector.count as f64),
        super::sweep::Built::Whole(solid) => (super::mesh::mesh(solid,bar,DISPLAY_ANGULAR).at(Stage::Mesh)?,solid.faces(),
            super::props::volume(solid)),
    };
    // each face's exact area, a pattern's copies of it together, as the triangles name them
    let (of,count) = match built {
        super::sweep::Built::Sector {sector,pattern} => (pattern.sector(),sector.count as f64),
        super::sweep::Built::Whole(solid) => (solid,1.),
    };
    let areas = crate::par::indices(faces.len(),|f| super::props::area(of,&faces[f])*count/(mm*mm));
    // where a face's normal points at `p` (mm) on the copy triangle `t` is of: a pattern's turned
    // back into its sector, read there, and turned out again
    let copies = match built { super::sweep::Built::Sector {sector,pattern} => Some((pattern,m.tris.len()/sector.count.max(1))),_ => None };
    let normal = |f: u32,t: usize,p: [f64;3]| -> Option<[f64;3]> {
        let face = faces.get(f as usize)?;
        let angle = copies.map(|(pattern,per)| pattern.step*(t/per.max(1)) as f64);
        let turn = |by: f64| copies.map(|(pattern,_)| pattern.turn(by));
        let q = match angle.and_then(|by| turn(-by)) { Some(back) => back.point(p),None => p };
        let n = face.outward(q)?;
        Some(match angle.and_then(turn) { Some(out) => out.vector(n),None => n })
    };
    let edges = display_edges(&m.pts,&m.tris,&m.of,&normal);
    Ok(Display {
        vertices: m.pts.iter().map(|p| p.map(|x| x/mm)).collect(),
        faces: crate::solid::ExactFaces {
            smooth: faces.iter().map(|f| !matches!(f.surface,super::geom::Surface::Plane(_))).collect(),
            volume: volume/(mm*mm*mm),
            areas,
            names: faces.iter().map(|f| crate::solid::exact::joined(&f.name)).collect(),
            edges,
            of: m.of,
        },
        triangles: m.tris,
        reads,
    })
}

/// `b`'s edges as its mesh `m` draws them (`display_edges`).
pub(crate) fn edges_of(b: &Brep,m: &super::mesh::Mesh) -> Vec<crate::solid::ExactEdge> {
    display_edges(&m.pts,&m.tris,&m.of,&|f,_,p| b.faces().get(f as usize)?.outward(p))
}

/// **The B-rep's edges, read off its mesh** (#670): the mesh shares each edge's samples between
/// the faces it bounds, so a side of the mesh between triangles of two faces is a stretch of an
/// edge, and the stretches of one pair of faces chained end to end are its polylines — within the
/// mesh's bars, as the faces are. Each is smooth where the faces' own normals (`normal`, of a face
/// as triangle `t` has it, at a point in mm) meet within `SMOOTH_EDGE` at its middle, sharp where
/// they turn more or either is not read.
fn display_edges(pts: &[[f64;3]],tris: &[[u32;3]],of: &[u32],normal: &dyn Fn(u32,usize,[f64;3]) -> Option<[f64;3]>)
    -> Vec<crate::solid::ExactEdge> {
    use std::collections::{BTreeMap,BTreeSet};
    let key = |a: u32,b: u32| (a.min(b),a.max(b));
    // each side of the mesh beside the triangle it is of, sorted so a side's triangles are together
    let mut sides: Vec<((u32,u32),usize)> = tris.iter().enumerate()
        .flat_map(|(t,tri)| (0..3).map(move |k| (key(tri[k],tri[(k+1)%3]),t))).collect();
    sides.sort_unstable();
    // the stretches between two faces, by the pair of faces, each with a triangle of either face
    let mut pairs: BTreeMap<(u32,u32),BTreeMap<(u32,u32),[usize;2]>> = BTreeMap::new();
    for run in sides.chunk_by(|x,y| x.0 == y.0) {
        let &[(side,s),(_,t)] = run else { continue };
        if of[s] == of[t] { continue }
        let (a,b) = if of[s] < of[t] { (s,t) } else { (t,s) };
        pairs.entry((of[a],of[b])).or_default().insert(side,[a,b]);
    }
    let mut out = Vec::new();
    for ((fa,fb),stretches) in pairs {
        let mut next: BTreeMap<u32,Vec<u32>> = BTreeMap::new();
        for &(a,b) in stretches.keys() { next.entry(a).or_default().push(b); next.entry(b).or_default().push(a); }
        let mut used: BTreeSet<(u32,u32)> = BTreeSet::new();
        // a chain starts where it ends (a point not two stretches meet at), then what is left is loops
        let starts: Vec<u32> = next.iter().filter(|(_,n)| n.len() != 2).map(|(&v,_)| v).chain(next.keys().copied()).collect();
        for start in starts {
            for &first in &next[&start] {
                if used.contains(&key(start,first)) { continue }
                let mut line = vec![start];
                let (mut at,mut to) = (start,first);
                loop {
                    used.insert(key(at,to));
                    line.push(to);
                    if next[&to].len() != 2 { break }
                    let Some(&w) = next[&to].iter().find(|&&w| !used.contains(&key(to,w))) else { break };
                    (at,to) = (to,w);
                }
                // smooth where both faces' normals agree at its middle stretch
                let k = (line.len()-1)/2;
                let [ta,tb] = stretches[&key(line[k],line[k+1])];
                let p = std::array::from_fn(|c| 0.5*(pts[line[k] as usize][c]+pts[line[k+1] as usize][c]));
                let smooth = match (normal(fa,ta,p),normal(fb,tb,p)) {
                    (Some(na),Some(nb)) => crate::space::dot(na,nb) >= SMOOTH_EDGE.dcos(),
                    _ => false,
                };
                out.push(crate::solid::ExactEdge {points:line,faces:[fa,fb],smooth});
            }
        }
    }
    out
}
