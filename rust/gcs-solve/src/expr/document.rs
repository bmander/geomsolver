//! Evaluate the document's expressions and maintain the free variables they read.

use super::{eval, literal, parse_in, to_arg_units, to_user_units, Aff, Ast, Expr, Free, Parsed};
use crate::constraints::{Arg, Constraint, SpecKind};
use crate::model::{Declared, EntRef, Sketch};
use crate::units::Dim;
use std::borrow::Cow;
use std::collections::BTreeMap;

/// Why an expression could not be used — sorted by what it means for the document, since the
/// three are not one kind of thing and were reported as one (#43.11).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The number is not what its slot takes — `distance(45deg)`.  An error the spec names
    /// (§3.3: an angle is never coerced to a length or back), and the one place the checker
    /// used to degrade to a warning while every `param` got the error.
    Dimension,
    /// A claim's dimension names a free variable (§9.7).  A claim compiles to no rows, so the
    /// unknown would sit in no equation; warned and zeroed, the claim came back *refuted* by
    /// the number the warning had made up.
    ClaimFree,
    /// It would not compute — a non-number, two unknowns in one dimension — and the last
    /// number stands, so the solver always has a constant.
    Uncomputable,
    /// It measures the solved drawing (`length(l)`), and a constraint's number is needed
    /// before the solve it would read: E107, the stratum refusal every such context shares.
    Measure,
    /// It reads a name that is a place contacts share along a curve (`t == s`, §9.2): one name is
    /// one unknown, and a dimension cannot be written in a place.
    Place,
}

/// An expression's fault and the words for it.
#[derive(Clone, Debug, PartialEq)]
pub struct ExprError {
    pub fault: Fault,
    pub message: String,
}

impl ExprError {
    pub(crate) fn new(fault: Fault, message: impl Into<String>) -> ExprError {
        ExprError { fault, message: message.into() }
    }

    /// A number that is not what its slot, or the arithmetic around it, takes (§3.3, #116).
    pub(crate) fn dimension(message: impl Into<String>) -> ExprError {
        ExprError::new(Fault::Dimension, message)
    }

    /// A measurement read where nothing has been solved for it to read (E107).
    pub(crate) fn measure(call: &str) -> ExprError {
        ExprError::new(Fault::Measure, super::measure_refusal(call))
    }
}

/// A bare message is the ordinary fault: it would not compute.
impl From<String> for ExprError {
    fn from(message: String) -> ExprError {
        ExprError::new(Fault::Uncomputable, message)
    }
}

/// Where only the words are wanted — a caller with nowhere to put the fault.
impl From<ExprError> for String {
    fn from(e: ExprError) -> String {
        e.message
    }
}

/// Read as its message where only the words matter, so `error.as_deref()` is the text.
impl std::ops::Deref for ExprError {
    type Target = str;
    fn deref(&self) -> &str {
        &self.message
    }
}

impl std::fmt::Display for ExprError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

/// One expression in the document, after evaluation.
#[derive(Clone, Debug, PartialEq)]
pub struct ExprItem {
    /// The constraint it is an argument of, and which argument.
    pub id: u32,
    pub attr: &'static str,
    pub text: String,
    /// Its value in the units a person reads (degrees for an angle) — the number it last
    /// evaluated to, when `error` is set.
    pub value: f64,
    /// The names it reads.
    pub deps: Vec<String>,
    /// The free names among them — the unknowns the solver moves rather than numbers.  At most one,
    /// since a dimension can only follow one; a list because that is what a reader wants to be
    /// handed, and because the deps beside it are one.
    pub free: Vec<String>,
    pub error: Option<ExprError>,
}

struct Node {
    ci: usize,
    ai: usize,
    kind: SpecKind,
    parsed: Result<Parsed, String>,
}

/// Each declared unknown `ast` reads that `bound` says its scope does not bind, as a free name of
/// the dimension it was declared: how a text written over one (`(-1 * m + 0.2mm)`, `of_vals`) is
/// read wherever it is read, the flattener's scopes (`value_read`, read before them) and the
/// sketch's (`with_declared`) alike.
pub fn declared_reads(
    ast: &Ast,
    bound: impl Fn(&str) -> bool,
    declared: &BTreeMap<String, Declared>,
) -> BTreeMap<String, Aff> {
    if declared.is_empty() {
        return BTreeMap::new();
    }
    ast.deps().into_iter()
        .filter_map(|name| Some((declared.get(&name)?.dim, name)))
        .filter(|(_, name)| !bound(name))
        .map(|(dim, name)| (name.clone(), Aff::free(name, dim)))
        .collect()
}

/// `env` with `declared_reads` added: `env` itself where the text reads none.
pub(crate) fn with_declared<'e>(
    ast: &Ast,
    env: &'e BTreeMap<String, Aff>,
    declared: &BTreeMap<String, Declared>,
) -> Cow<'e, BTreeMap<String, Aff>> {
    let read = declared_reads(ast, |name| env.contains_key(name), declared);
    if read.is_empty() {
        return Cow::Borrowed(env);
    }
    let mut env = env.clone();
    env.extend(read);
    Cow::Owned(env)
}

/// A text worked out over no scope but the drawing's declared unknowns (`with_declared`).
pub fn eval_declared(ast: &Ast, declared: &BTreeMap<String, Declared>) -> Result<Aff, ExprError> {
    eval(ast, &with_declared(ast, &BTreeMap::new(), declared))
}

/// Evaluate every expression in the document, in document order.  A name an expression reads
/// is an **unknown** (a free variable): nothing in an expression defines a name (the source
/// defines numbers, and writes them in before a text reaches here), so what a name is worth is
/// the solver's business.  Uncomputable expressions keep their previous values and return
/// diagnostics.
pub fn evaluate(sk: &mut Sketch) -> Vec<ExprItem> {
    let units = sk.units;
    let mut nodes: Vec<Node> = Vec::new();
    sk.varied.clear();
    // Every binding to a free variable is worked out again from here, so a text that has stopped
    // reading one — or stopped parsing, or stopped being text at all — cannot leave a column
    // behind naming an unknown it no longer has anything to say about.  Clearing all of them and
    // not just the ones still carrying an expression is the point: the constraint that lost its
    // expression is exactly the one whose binding has to go.
    for (ci, c) in sk.constraints.iter_mut().enumerate() {
        c.free = None;
        for ai in 0..c.kind.spec().len() {
            if let Arg::Expr(e) = &c.args[ai] {
                nodes.push(Node { ci, ai, kind: c.arg_kind(ai), parsed: parse_in(&e.text, units) });
            }
        }
    }
    // the free names actually bound this time round, and what one unit of each is worth in world
    // length — the largest any of its readers makes it, since that is the motion a step buys
    let mut bound: BTreeMap<String, f64> = BTreeMap::new();
    // and those that are places along a curve, which the contacts pinned to them read
    let places: BTreeMap<String, EntRef> =
        sk.places().into_iter().map(|(n, e)| (n.to_string(), e)).collect();
    // what each free name turned out to *be*, and the slot that first said so.  A name read by
    // a `Length` dimension and an `Angle` one is an error naming both — the one genuinely new
    // piece of analysis units bring, and the only place a dimension is deduced rather than read.
    let mut free_dim: BTreeMap<String, (Dim, &'static str)> = BTreeMap::new();
    // what states no row last, so a bound reads an unknown the rows have bound this time round
    let (rows, rest): (Vec<usize>, Vec<usize>) =
        (0..nodes.len()).partition(|&k| sk.constraints[nodes[k].ci].states_rows());
    let mut items: Vec<Option<ExprItem>> = (0..nodes.len()).map(|_| None).collect();
    // a face family's running number is a number wherever it is read, at the station the sketch
    // holds it at (#243 L1): no unknown, and any arithmetic over it is arithmetic — and a number of
    // the geometry a station reads, read where that geometry stands now
    sk.refresh_held();
    let held = sk.held_numbers();
    place_held(sk, &held);
    let n_rows = rows.len();
    for (n, k) in rows.into_iter().chain(rest).enumerate() {
        // a number a `least` settles is an unknown whether or not a row reads it, and a bound may
        // read it then as it reads one a row binds (§9.13, #74)
        if n == n_rows {
            bind_least(sk, &mut bound, &mut free_dim);
        }
        let nd = &nodes[k];
        let mut value = to_user_units(nd.kind, sk.constraints[nd.ci].args[nd.ai].num());
        let mut free = Vec::new();
        let mut deps = Vec::new();
        let error = match &nd.parsed {
            Err(e) => Some(ExprError::from(e.clone())),
            Ok(p) => {
                deps = p.body.deps().into_iter().collect();
                match p.body.measures().first() {
                    Some((m, args)) => Some(ExprError::measure(&m.text(args))),
                    // work it out, check what it came to against its slot, write it: three
                    // steps that fail the same way, so they are one chain and one error arm
                    None => match (|| -> Result<(f64, Aff), ExprError> {
                        // an unknown the source declared is what it was declared
                        let mut a = eval(&p.body, &with_declared(&p.body, &held, &sk.declared))?;
                        // a coefficient read off a station's held numbers may come to nothing
                        // there — a corner on its frame's axis (#243 L8): the dimension is the
                        // number it comes to, and says nothing of the unknown
                        if a.m == 0.0 && a.free.is_some()
                            && p.body.deps().iter().any(|d| held.contains_key(d)) {
                            a.free = None;
                        }
                        check_dim(sk, nd, &a, &mut free_dim)?;
                        varied(sk, nd, &a)?;
                        Ok((write_value(sk, nd, &a, &mut bound, &places)?, a))
                    })() {
                        Ok((v, a)) => {
                            value = v;
                            free = a.free.iter().cloned().collect();
                            None
                        }
                        Err(e) => Some(e),
                    },
                }
            }
        };
        let c = &sk.constraints[nd.ci];
        items[k] = Some(ExprItem {
            id: c.id,
            attr: c.spec()[nd.ai].0,
            text: match &c.args[nd.ai] {
                Arg::Expr(e) => super::limits::unlimited(&e.text),
                _ => String::new(),
            },
            value,
            deps,
            free,
            error,
        });
    }
    bind_least(sk, &mut bound, &mut free_dim); // where no bound stood to ask it above
    // a set's number an envelope's contacts read as a column (#283) is bound whether or not a row
    // of the drawing reads it, starting where the set's text stood
    // — an envelope's contacts, or a meshing's whose flank it is or whose flank the set is
    use crate::model::{Flank, Held};
    let meshed = |f: &dyn Fn(&Flank) -> bool| sk.constraints.iter().any(|c| {
        c.meshing_of().is_some_and(|m| sk.meshings[m.i()].flanks.iter().any(f))
    });
    let envelopes = sk.envelopes.iter().enumerate().filter_map(|(i, e)| {
        let Held::Set { shape: Some(s), .. } = &e.held else { return None };
        let read = sk.constraints.iter().any(|c| c.envelope_of().is_some_and(|x| x.i() == i))
            || meshed(&|f| *f == Flank::Envelope(i as u32));
        s.unknown(&sk.declared).filter(|_| read)
    });
    let flanks = sk.meshings.iter().flat_map(|m| m.flanks.iter()).filter_map(|f| {
        let Flank::Formed(Held::Set { shape: Some(s), .. }) = f else { return None };
        s.unknown(&sk.declared).filter(|_| meshed(&|g| g == f))
    });
    // and a meshing's ease's curvatures (#345), where a contact holds to it
    let eased = sk.meshings.iter().enumerate().filter(|(i, _)| {
        sk.constraints.iter().any(|c| c.meshing_of().is_some_and(|m| m.i() == *i))
    }).flat_map(|(_, m)| m.ease.iter().flat_map(|e| e.unknowns(&sk.declared)));
    // and every unknown the sections of a frame a deflection, a mass or a volume is driven over
    // are read over (#510 S1), from its seed
    let sized: Vec<(String, f64)> = sk.constraints.iter()
        .filter(|c| c.kind.interior() && c.states_rows())
        .filter_map(|c| c.frame_unknowns(sk).ok())
        .flatten()
        .filter_map(|n| sk.declared.get(&n).and_then(|d| d.seed).map(|s| (n, s)))
        .collect();
    let held: Vec<(String, f64)> = envelopes.chain(flanks).chain(eased).chain(sized).collect();
    for (name, seed) in held {
        if !bound.contains_key(&name) {
            free_param(sk, &name, seed);
            if let Some(d) = sk.declared.get(&name) {
                free_dim.insert(name.clone(), (d.dim, ""));
            }
            bound.insert(name, 1.0);
        }
    }
    retire_free(sk, &bound, &places);
    sk.free_dimensions = free_dim
        .into_iter()
        .filter(|(name, _)| bound.contains_key(name))
        .map(|(name, (dim, _))| (name, dim))
        .collect();
    items.into_iter().flatten().collect()
}

/// How the dimension `nd` varies with the numbers with limits it reads (#1898), kept beside its
/// constraint (`Sketch::varied`): what a claim is judged over, and nothing the solve sees.  A
/// dimension claimed over limits is refused: whether the measurement lies within them for every
/// part is a claim of its own, and not judged yet.
fn varied(sk: &mut Sketch, nd: &Node, a: &Aff) -> Result<(), ExprError> {
    let Some(v) = a.varies() else { return Ok(()) };
    let con = &sk.constraints[nd.ci];
    if con.claim {
        return Err(ExprError::new(Fault::ClaimFree, format!(
            "a claimed dimension reads {}, which has limits, and is not judged over them yet: claim \
             what is measured, `claim distance(a, b, along: std.front.u) <= 5.1mm`",
            v.names(sk.units))));
    }
    let key = (con.id, nd.ai as u32);
    sk.varied.insert(key, v.clone());
    Ok(())
}

/// **The instant a solid drawn in a valued frame is placed at** (#391 S3): `n := x in f`, `f`'s
/// value `text` worked out over the numbers `held` where the drawing stands and the unknowns it
/// `declared`, in degrees — at elaboration (`program::motions::value_now`) and wherever the drawing
/// is stood again (`place_held`), one reading.
pub fn placement_value(
    text: &str,
    held: &BTreeMap<String, Aff>,
    declared: &BTreeMap<String, Declared>,
    units: crate::units::Units,
) -> Result<f64, String> {
    placed_at(&parse_in(text.trim(), units)?.body, text, held, declared)
}

/// `placement_value` of the value `text`, parsed as `body`.
fn placed_at(
    body: &Ast,
    text: &str,
    held: &BTreeMap<String, Aff>,
    declared: &BTreeMap<String, Declared>,
) -> Result<f64, String> {
    let a = eval(body, &with_declared(body, held, declared))?;
    a.dim.require(Dim::ANGLE, crate::constraints::JOINT_VALUE)?;
    // placed where it is stated, whatever its limits: a solid is judged as drawn
    match a.stated() {
        Some(v) if v.is_finite() => Ok(v),
        Some(_) => Err(format!("`{}` comes to no number", text.trim())),
        None => Err(format!("`{}` reads an unknown, and a solid is placed once", text.trim())),
    }
}

/// **Every solid placed at a value that reads a held number placed where it now puts it** (#697):
/// `n := x in f`, `f`'s value written over a declared parameter or a face family's running number,
/// placed at `placement_value` over `held`.  So a drawing stood at an instant, sent home or settled
/// at a station shows what is drawn in a valued frame where its rows stand.  A value that does not
/// work out there leaves the last one standing, as an expression of a row does.
fn place_held(sk: &mut Sketch, held: &BTreeMap<String, Aff>) {
    let (units, declared) = (sk.units, &sk.declared);
    for s in &mut sk.solids {
        let crate::model::SolidDef::Placed { at, .. } = &mut s.def else { continue };
        let Ok(p) = parse_in(&at.text, units) else { continue };
        if !p.body.deps().iter().any(|d| held.contains_key(d)) {
            continue;
        }
        if let Ok(v) = placed_at(&p.body, &at.text, held, declared) {
            at.value = v.to_radians();
        }
    }
}

/// Check expression dimensions against the argument slot and infer a consistent
/// dimension for each free variable.
fn check_dim(
    sk: &Sketch,
    nd: &Node,
    a: &Aff,
    free_dim: &mut BTreeMap<String, (Dim, &'static str)>,
) -> Result<(), ExprError> {
    let want = nd.kind.dim();
    let attr = sk.constraints[nd.ci].spec()[nd.ai].0;
    let Some(name) = a.free.clone() else {
        return a.dim.require(want, attr).map_err(ExprError::dimension);
    };
    // a declared unknown is read as declared, so the dimension it would have to be is what the
    // slot wants over what the text came to, times what it is
    let d = match sk.declared.get(&name) {
        Some(decl) => want.div(a.dim).mul(decl.dim),
        None => want.div(a.dim),
    };
    if d != Dim::SCALAR && d != Dim::LENGTH && d != Dim::ANGLE {
        return Err(ExprError::dimension(format!(
            "`{name}` would have to be {} here, which is not a length, an angle or a plain number",
            d.name()
        )));
    }
    // an unknown the source declared is what it was declared, wherever it is read
    if let Some(decl) = sk.declared.get(&name).filter(|decl| decl.dim != d) {
        return Err(ExprError::dimension(format!(
            "`{name}` is declared {}, and `{attr}` reads it as {}",
            decl.dim.name(),
            d.name()
        )));
    }
    match free_dim.get(&name) {
        Some(&(was, first)) if was != d => Err(ExprError::dimension(format!(
            "`{name}` is {} in `{first}` and {} in `{attr}` — one free name, one dimension",
            was.name(),
            d.name()
        ))),
        _ => {
            free_dim.insert(name, (d, attr));
            Ok(())
        }
    }
}

/// Store a constant or affine result in argument units and return its user-unit
/// value. Allocate or reuse the solver parameter when the expression is free.
fn write_value(
    sk: &mut Sketch,
    nd: &Node,
    a: &Aff,
    bound: &mut BTreeMap<String, f64>,
    places: &BTreeMap<String, EntRef>,
) -> Result<f64, ExprError> {
    let (ci, ai, kind) = (nd.ci, nd.ai, nd.kind);
    let text = match &sk.constraints[ci].args[ai] {
        Arg::Expr(e) => e.text.clone(),
        _ => unreachable!("a node is an expression argument"),
    };
    let Some(name) = a.free.clone() else {
        if !a.c.is_finite() {
            return Err("does not evaluate to a number".to_string().into());
        }
        sk.constraints[ci].args[ai] = Arg::Expr(Expr::new(text, to_arg_units(kind, a.c)));
        return Ok(a.c);
    };
    if !a.m.is_finite() || !a.c.is_finite() {
        return Err("does not evaluate to a number".to_string().into());
    }
    // only a stated number can become an unknown, and only where there is a kernel to read it as
    // a column.  The two go together — `every_dimension_can_be_written_free` — so this is the
    // belt to that braces: an expression somewhere it was never meant to be says so rather than
    // selecting a kernel that does not exist.
    let k = sk.constraints[ci].kind;
    if !kind.is_dimension() || (k.free_kernel().is_none() && !k.built()) {
        return Err(format!("`{name}` is free, and this is not a dimension it can be").into());
    }
    // a claim and a bound compile to no rows, so an unknown read here would sit in no equation
    // at all — a degree of freedom minted by a statement that promised to add nothing.  A bound
    // may read one the drawing's rows bind already (a cone's half, its side chosen, §9.6): it
    // reads it as solved, and mints nothing — `evaluate` asks the bounds last for that — and so
    // may a bound claimed, which asks it of the drawing as solved (#1669)
    let con = &sk.constraints[ci];
    let reader = !con.states_rows();
    if reader {
        let read = sk.free_vars.contains_key(&name) && bound.contains_key(&name);
        let claim = con.claim && con.bound.is_none();
        if claim || !read {
            let what = if con.claim { "a claim" } else { "a bound" };
            return Err(ExprError::new(
                Fault::ClaimFree,
                format!("`{name}` is free, and {what} may not bind an unknown"),
            ));
        }
    }
    // one name is one unknown: a place contacts share along a curve (`t == s`) is a number a
    // dimension reads like any other, where the two are one kind of number
    if let Some(&along) = places.get(&name) {
        crate::constraints::place_reads(sk, &name, along)
            .map_err(|said| ExprError::new(Fault::Place, said))?;
    }
    // a form that does not actually move with the variable states nothing about it, and there
    // would be no way back from the dimension to a value for it
    if a.m == 0.0 {
        return Err(format!("`{name}` does not affect this dimension").into());
    }
    let stated = sk.constraints[ci].args[ai].num();
    // an unknown declared with a seed starts there (`param beta: Angle hint(30deg)`), and the
    // walk below, which guesses one from the pose, is for an unknown nobody seeded
    let declared = sk.declared.get(&name).and_then(|decl| decl.seed);
    let seed = declared.unwrap_or((to_user_units(kind, stated) - a.c) / a.m);
    let (param, fresh) = free_param(sk, &name, seed);
    let (m, c) = (to_arg_units(kind, a.m), to_arg_units(kind, a.c));
    // one unit of the variable is worth this much world length through this dimension: an angle
    // in degrees moves the drawing by the arm it turns, everything else is a length already
    let reach = m.abs() * if kind == SpecKind::Angle { sk.extent().max(1.0) } else { 1.0 };
    let free = Free { param, m, c };
    // a bound reads the unknown the rows bound: it neither scales nor seeds it
    if reader {
        let value = a.at(sk.params[param as usize].value);
        sk.constraints[ci].free = Some(free);
        sk.constraints[ci].args[ai] = Arg::Expr(Expr::new(text, to_arg_units(kind, value)));
        return Ok(value);
    }
    let was = bound.entry(name).or_insert(0.0);
    *was = was.max(reach);
    if fresh && stated == 0.0 && declared.is_none() {
        // the bound copy is what `settle` measures through: the columns and the constants it
        // asks for are the ones this constraint selects once the binding is in
        let mut bound_copy = sk.constraints[ci].clone();
        bound_copy.free = Some(free);
        settle(sk, &bound_copy, param, reach);
    }
    let value = a.at(sk.params[param as usize].value);
    sk.constraints[ci].free = Some(free);
    sk.constraints[ci].args[ai] = Arg::Expr(Expr::new(text, to_arg_units(kind, value)));
    Ok(value)
}

/// Seed a new free variable from its first dimension at the current pose.
/// If the Newton step is nonfinite, kick by one sketch extent in variable units.
fn settle(sk: &mut Sketch, c: &Constraint, param: u32, reach: f64) {
    let kn = c.kernel_in(sk);
    if kn.n_res != 1 {
        return;
    }
    let ps = c.params(sk);
    let col = ps.len() - 1; // the free column comes last — see `Constraint::params_on`
    let consts = c.consts(sk);
    let kick = sk.extent().max(1.0) / if reach.is_finite() && reach > 0.0 { reach } else { 1.0 };
    let err = |sk: &Sketch| {
        let v: Vec<f64> = ps.iter().map(|&p| sk.params[p as usize].value).collect();
        let (r, j) = crate::kernels::eval_with(&kn, &v, &consts);
        (r[0], j[col])
    };
    let start = sk.params[param as usize].value;
    let start_err = err(sk).0.abs();
    for _ in 0..24 {
        let (r, dr) = err(sk);
        let here = sk.params[param as usize].value;
        let step = r / dr;
        sk.params[param as usize].value = if step.is_finite() { here - step } else { here + kick };
        if step.is_finite() && step.abs() <= 1e-12 * (1.0 + here.abs()) {
            break;
        }
    }
    // a seed is only a starting point, so a walk that ended worse than it began is discarded
    if !(err(sk).0.abs() < start_err) {
        sk.params[param as usize].value = start;
    }
}

/// Every number a `least` statement settles, bound if no row has bound it.
fn bind_least(sk: &mut Sketch, bound: &mut BTreeMap<String, f64>,
              dims: &mut BTreeMap<String, (Dim, &'static str)>) {
    let names: Vec<String> = sk.constraints.iter()
        .filter(|c| c.kind == crate::constraints::CKind::Least)
        .filter_map(|c| match c.args.first() {
            Some(Arg::Str(name)) if !bound.contains_key(name) => Some(name.clone()),
            _ => None,
        }).collect();
    for name in names {
        let Some(d) = sk.declared.get(&name) else { continue };
        let (dim, seed) = (d.dim, d.seed.unwrap_or(0.0));
        dims.entry(name.clone()).or_insert((dim, "least"));
        free_param(sk, &name, seed);
        bound.insert(name, 1.0);
    }
}

/// The unknown `name`, bound now — made at `seed` if it is new or was retired — where a reader
/// that is no expression of a row needs its column before `evaluate` runs: a set's number an
/// envelope's contacts read (#283).
pub fn bind_free(sk: &mut Sketch, name: &str, seed: f64) -> u32 {
    free_param(sk, name, seed).0
}

/// Return the unknown `name` and whether it needs seeding (new or retired), whoever reads it: a
/// dimension, or a contact pinned to it (`Sketch::add`).
/// Active parameters retain their solver values across reevaluation.
pub(crate) fn free_param(sk: &mut Sketch, name: &str, seed: f64) -> (u32, bool) {
    if let Some(&p) = sk.free_vars.get(name) {
        let retired = sk.params[p as usize].fixed;
        sk.params[p as usize].fixed = false;
        if retired {
            sk.params[p as usize].value = seed;
        }
        return (p, retired);
    }
    let p = sk.param(seed, false, &format!("${name}")) as u32;
    sk.free_vars.insert(name.to_string(), p);
    (p, true)
}

/// Fix the named unknowns nothing reads — no dimension `bound` one and no contact is pinned to it
/// (`places`) — and update scales for the numbers read. Keep retired names and slots for reuse;
/// only a rebuild reclaims their indices.
fn retire_free(sk: &mut Sketch, bound: &BTreeMap<String, f64>,
               places: &BTreeMap<String, EntRef>) {
    let gone: Vec<u32> = sk.free_vars.iter()
        .filter(|(n, _)| !bound.contains_key(*n) && !places.contains_key(*n))
        .map(|(_, &p)| p)
        .collect();
    for p in gone {
        sk.params[p as usize].fixed = true;
    }
    // a place keeps the scale its curve gave it (`Sketch::add`)
    for (name, &reach) in bound.iter().filter(|(n, _)| !places.contains_key(*n)) {
        if let Some(&p) = sk.free_vars.get(name) {
            sk.params[p as usize].scale =
                if reach.is_finite() && reach > 0.0 { reach } else { 1.0 };
        }
    }
}

/// Bring every dimension written in terms of a free variable up to the number that variable now
/// stands at.  The binding is what the kernels read, so a solve needs nothing from this; the
/// *text* of a dimension does, and so does anyone asking what it says without a sketch in hand.
///
/// The seam every raw write of the parameter vector ends at, so it is also where a ring's turned
/// copies are brought up to their representative (`Sketch::settle_turns`).
pub fn sync_free(sk: &mut Sketch) {
    sk.settle_turns();
    if sk.free_vars.is_empty() {
        return; // a document with no free variable in it pays nothing
    }
    unsigned_angles(sk);
    let Sketch { constraints, params, .. } = sk;
    for c in constraints {
        let Some(f) = c.free else { continue };
        let v = f.m * params[f.param as usize].value + f.c;
        // a constraint carrying a binding has exactly one dimension, and it is written as text —
        // that is what having one means
        if let Some(Arg::Expr(e)) = c.args.iter_mut().find(|a| matches!(a, Arg::Expr(_))) {
            e.value = v;
        }
    }
}

/// An angle unknown every row reads as an unsigned angle, through its cosine (`Angle3`, all alike
/// in it), solves as well a whole turn on or mirrored: it is brought into the half turn the
/// reading spans, so the drawing shows, a seed is written back and a region's cone is read at the
/// angle meant (`30deg`, not `750deg`).  One already there keeps its bits.
fn unsigned_angles(sk: &mut Sketch) {
    use std::f64::consts::{PI, TAU};
    // each unknown's one reading, where every row binding it is an unsigned angle read alike
    let mut readers: BTreeMap<u32, Option<(f64, f64)>> = BTreeMap::new();
    for c in &sk.constraints {
        let Some(f) = c.free else { continue };
        let mine = (c.kind == crate::constraints::CKind::Angle3).then_some((f.m, f.c));
        readers.entry(f.param).and_modify(|r| if *r != mine { *r = None }).or_insert(mine);
    }
    for (p, read) in readers {
        let Some((m, c)) = read.filter(|(m, _)| *m != 0.0) else { continue };
        let y = m * sk.params[p as usize].value + c;
        let a = y.rem_euclid(TAU);
        let folded = if a > PI { TAU - a } else { a };
        if folded != y {
            sk.params[p as usize].value = (folded - c) / m;
        }
    }
}

/// Write a dimension from text: a bare number becomes a constant (in the argument's units), and
/// anything else an expression, evaluated along with the rest of the document.  `Err` when the
/// text does not parse or names no dimension, and nothing is changed; `Ok(Some(why))` when it
/// was stored but could not be computed (an unknown read in a way it cannot be), so a caller can
/// say so.
pub fn set_dimension(
    sk: &mut Sketch,
    id: u32,
    attr: &str,
    text: &str,
) -> Result<Option<String>, String> {
    let (i, kind, value) = {
        let c = sk.constraint(id).ok_or_else(|| format!("no constraint {id}"))?;
        let i = c.arg_index(attr).ok_or_else(|| format!("`{attr}` is not an argument"))?;
        let kind = c.spec()[i].1;
        if !kind.is_dimension() {
            return Err(format!("`{attr}` is not a dimension"));
        }
        (i, kind, c.args[i].num()) // the last number, until the expression is computed
    };
    let text = text.trim();
    // what is typed now is what the statement says: a spelling it was written with before is gone
    sk.constraint_mut(id).unwrap().written = None;
    if let Some(v) = literal(text) {
        if v < 0.0 && sk.constraint(id).is_some_and(|c| c.kind.magnitude()) {
            return Err(format!(
                "{} is a magnitude and cannot be negative",
                crate::model::article(&crate::vocab::snake(sk.constraint(id).unwrap().kind.name()))
            ));
        }
        sk.constraint_mut(id).unwrap().args[i] = Arg::Num(to_arg_units(kind, v));
        evaluate(sk); // retire the unknown the text read, if nothing else reads it
        return Ok(None);
    }
    // the document's units, so typing `6"` into the dimbox works with no change in the app —
    // `set_dimension` is the one write path for a dimension's text
    parse_in(text, sk.units)?;
    sk.constraint_mut(id).unwrap().args[i] = Arg::Expr(Expr::new(text, value));
    let mine = evaluate(sk).into_iter().find(|it| it.id == id && it.attr == attr);
    Ok(mine.and_then(|it| it.error).map(|e| e.message))
}
/// Whether a constraint carries any expression — what decides if adding it needs an evaluation.
pub fn has_expr(args: &[Arg]) -> bool {
    args.iter().any(|a| matches!(a, Arg::Expr(_)))
}
