//! **A followed drawing a relation holds to** (#398 A): `trace(m over t)` as a curve the solve
//! works through.
//!
//! A point of the drawing followed along a declared parameter (`follow.rs`) is drawn from the
//! march.  To hold a relation to it — a point on it at an instant, a line tangent to it, a circle
//! osculating it — the solve needs the point at any instant `τ`, its derivatives in `τ`, and its
//! sensitivities to the drawing's own unknowns, as columns.  All three are what a curve traced
//! from a drawn component already gives (`locus.rs`): its point solved from the component's rows at
//! the place, its derivatives in the place by the implicit function theorem on those rows (to the
//! third order, off their Taylor forms, nothing differenced), its sensitivities to the numbers the
//! instance left unknown the same theorem's other columns.  So a followed point is **lowered to a
//! locus**, its block the drawing itself:
//!
//! - *its rows* are the drawing's relations that move with the parameter: those reading it
//!   (`follow::readers`) and every row joined to them through an unknown of the drawing, a row held
//!   to a followed point aside — a design that is solved through the trace, and not the trace —
//!   and with it whatever those rows leave undetermined, which only the held row places (`placed`);
//!   of these, the ones the point is worked out from, and none that only hang on it (`upstream`);
//! - *its inner unknowns* (`q`) are those rows' unknowns, the coordinates and radii the march
//!   moves, each an entity's own scalar, so the drawing's pose there is the locus's pose;
//! - *its columns* (`θ`) are the drawing's free values those rows read (`leg.h`, an unbound formal
//!   of an instance or a declared unknown): numbers that do not run, the same at every instant,
//!   which a relation held to the trace may solve; a row that reads one does not join it to the
//!   rest, since it holds the number rather than moving it;
//! - *its values* are the fixed numbers those rows read (a fixed point's coordinates, a held
//!   number), as they stand;
//! - *its place* is the parameter: a row that reads it (`ground angle(t) crank`) is its kind's
//!   free twin over a tape of its text (`w`), as a component trace's dimension over its formal is.
//!
//! **One solve** (the issue's order problem): the drawing stands at the instant the parameter is
//! held at, and the locus is anchored there (`Sketch::curve_home`), its pose the drawing's own,
//! read off the sheet at every compile and refresh.  So a solve holding a relation to the trace
//! solves the drawing where it stands and the trace from where it stands together: the trace at `τ`
//! is a march from the pose to `τ`, remembered per contact and resumed (`locus::eval_at`), its
//! sensitivities columns of the contact's row, and none of the drawing's `q`.  A march of the
//! drawing (`follow::follow`) solves the held relation at each station as a row like any other,
//! anchored at that station — the same trace, read from where the drawing stands there.
//!
//! **In space** (#398 F) the same block is lowered to a traced body (`traced::Body::posed`), a point
//! no plane holds being a curve in space's: its contacts are those every curve traced in space has.
//!
//! What is lowered once is the structure; every number the rows read but the parameter's is the
//! sketch's at the moment (the pose, the columns), and a fixed number's is baked: the drawing is
//! elaborated again when its text changes.

use std::collections::{BTreeMap, BTreeSet};

use crate::constraints::{Arg, Constraint};
use crate::kernels::KernelKey;
use crate::model::{CurveBody, CurveDef, EntKind, EntRef, Sketch};

/// The place-holder column a row reading the parameter is lowered over before its tape has a slot.
const PLACE: u32 = u32::MAX;

/// Whether constraint `c` holds to a point followed along a parameter, or to a profile one cuts.
fn holds_followed(sk: &Sketch, c: &Constraint) -> bool {
    c.args.iter().any(|a| match a {
        Arg::Ent(e) => {
            e.kind == EntKind::Curve && e.i() < sk.curves.len() && sk.curve_through_followed(e.i())
                || e.kind == EntKind::Traced && sk.traced[e.i()].followed().is_some()
        }
        _ => false,
    })
}

/// **What the moving rows place**: of the rows `block` and the numbers `moved` they reach, those
/// left once what they do not determine is set aside, and how many numbers they left free.  A
/// point held to the trace and tied to the mechanism besides (`swung := line(d, y)`, `y` on the
/// trace) is reached through the pin they share, and only the held relation places it: it is the
/// design solved through the trace, not the trace.  The parting is the under-determined block of
/// the Dulmage–Mendelsohn decomposition, so no row kept reads a number set aside.
fn placed(
    sk: &Sketch, block: &[usize], rows: &[usize], cols: &[Vec<u32>], moved: BTreeSet<u32>,
) -> (Vec<usize>, BTreeSet<u32>, usize) {
    let of: BTreeMap<u32, usize> = moved.iter().enumerate().map(|(k, &p)| (p, k)).collect();
    let mut adj: Vec<Vec<usize>> = Vec::new();
    let mut row_of: Vec<usize> = Vec::new();
    for &r in block {
        let reads: Vec<usize> = cols[r].iter().filter_map(|p| of.get(p).copied()).collect();
        for _ in 0..sk.constraints[rows[r]].rows_in(sk) {
            adj.push(reads.clone());
            row_of.push(r);
        }
    }
    let dm = crate::graph::dulmage_mendelsohn(&adj, moved.len());
    let short = dm.mate_col.iter().filter(|&&r| r < 0).count();
    let aside: BTreeSet<usize> = dm.under_rows.iter().map(|&k| row_of[k]).collect();
    let free: BTreeSet<usize> = dm.under_cols.iter().copied().collect();
    let block = block.iter().copied().filter(|r| !aside.contains(r)).collect();
    let moved = moved.into_iter().enumerate().filter(|(k, _)| !free.contains(k)).map(|(_, p)| p);
    (block, moved.collect(), short)
}

/// **What the traced point stands on**: of the rows `block` that place the numbers `moved`, those
/// `own` is worked out from, and the numbers they place.  A drawing hangs more on a moving point
/// than holds it there — a frame on the coupler, a roller drawn about its middle — and what hangs
/// on it says nothing of where it goes: carried, it is numbers read and solved for nothing, and a
/// thing it says twice leaves the body no square system.  Each number is given an equation of its
/// own, the first written first, and the rows followed back from `own` through what they read: a
/// row left over is dropped where it reads a number outside them, and kept, so the body is
/// refused, where it says again what they say.
///
/// `many` says how many equations a row is.
fn upstream(
    many: impl Fn(usize) -> usize, block: &[usize], cols: &[Vec<u32>], moved: &BTreeSet<u32>,
    own: &[u32],
) -> (Vec<usize>, BTreeSet<u32>) {
    let of: BTreeMap<u32, usize> = moved.iter().enumerate().map(|(k, &p)| (p, k)).collect();
    let reads: Vec<Vec<usize>> = block.iter()
        .map(|&r| cols[r].iter().filter_map(|p| of.get(p).copied()).collect()).collect();
    // an equation's row, and each number's equation; a row once given a number keeps one
    fn give(e: usize, row_of: &[usize], reads: &[Vec<usize>], seen: &mut [bool],
            mate: &mut [Option<usize>]) -> bool {
        for &c in &reads[row_of[e]] {
            if !std::mem::replace(&mut seen[c], true)
                && (mate[c].is_none()
                    || give(mate[c].expect("checked"), row_of, reads, seen, mate)) {
                mate[c] = Some(e);
                return true;
            }
        }
        false
    }
    let row_of: Vec<usize> = block.iter().enumerate()
        .flat_map(|(k, &r)| std::iter::repeat_n(k, many(r))).collect();
    let mut mate: Vec<Option<usize>> = vec![None; moved.len()];
    let mut over = vec![false; block.len()];
    for e in 0..row_of.len() {
        if !give(e, &row_of, &reads, &mut vec![false; moved.len()], &mut mate) {
            over[row_of[e]] = true;
        }
    }
    let mut taken = vec![false; block.len()];
    let mut wanted = vec![false; moved.len()];
    let mut queue: Vec<usize> = own.iter().filter_map(|p| of.get(p).copied()).collect();
    while let Some(c) = queue.pop() {
        if std::mem::replace(&mut wanted[c], true) {
            continue;
        }
        let Some(r) = mate[c].map(|e| row_of[e]) else { continue };
        if !std::mem::replace(&mut taken[r], true) {
            queue.extend(&reads[r]);
        }
    }
    let kept = |k: &usize| taken[*k] || over[*k] && reads[*k].iter().all(|&c| wanted[c]);
    ((0..block.len()).filter(kept).map(|k| block[k]).collect(),
     moved.iter().enumerate().filter(|(k, _)| wanted[*k]).map(|(_, &p)| p).collect())
}

/// The rows joined to the rows `start` through the numbers that move, each row's in `cols`, and the
/// numbers they reach.
fn joined(cols: &[Vec<u32>], start: Vec<usize>, moves: impl Fn(u32) -> bool)
    -> (Vec<usize>, BTreeSet<u32>) {
    let mut by_param: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (r, ps) in cols.iter().enumerate() {
        for &p in ps.iter().filter(|&&p| moves(p)) {
            by_param.entry(p).or_default().push(r);
        }
    }
    let mut taken = vec![false; cols.len()];
    let mut queue = start;
    for &r in &queue {
        taken[r] = true;
    }
    let mut moved: BTreeSet<u32> = BTreeSet::new();
    while let Some(r) = queue.pop() {
        for &p in cols[r].iter().filter(|&&p| moves(p)) {
            if moved.insert(p) {
                for &s in &by_param[&p] {
                    if !taken[s] {
                        taken[s] = true;
                        queue.push(s);
                    }
                }
            }
        }
    }
    ((0..cols.len()).filter(|&r| taken[r]).collect(), moved)
}

/// **What the declared parameter `name` moves**, of `sets` of the drawing's numbers: whether some
/// number of each is worked out from a row reading it, through the drawing's rows and what is
/// worked out from them (a turned copy's numbers) — read off which row reads what, once the rows
/// are stated and before anything is solved.  A number something moving is only held to, a seat a
/// crank pin runs along, is worked out from none of it and stands still.
pub fn moves(sk: &Sketch, name: &str, sets: &[Vec<u32>]) -> Vec<bool> {
    let none = || vec![false; sets.len()];
    let readers: BTreeSet<u32> = crate::follow::readers(sk, name).into_iter().collect();
    let Some(clock) = sk.held.get(name).map(|h| h.param).filter(|_| !readers.is_empty()) else {
        return none();
    };
    let free: BTreeSet<u32> = sk.free_numbers().map(|(_, p)| p).collect();
    let rows: Vec<&Constraint> = sk.constraints.iter()
        .filter(|c| c.states_rows() && !c.soft && !c.round_unplaced(sk) && c.rows_in(sk) > 0)
        .collect();
    let reading = |r: usize| rows.get(r).is_some_and(|c| readers.contains(&c.id));
    let start = (0..rows.len()).filter(|&r| reading(r)).collect();
    let cols: Vec<Vec<u32>> = rows.iter().map(|c| read_by(sk, c))
        .chain(sk.derived().iter().map(|d| {
            std::iter::once(d.param).chain(d.terms.iter().map(|t| t.0)).collect()
        })).collect();
    let many = |r: usize| rows.get(r).map_or(1, |c| c.rows_in(sk));
    let (block, moved) = joined(&cols, start, |p| {
        !sk.params[p as usize].fixed && !free.contains(&p) && p != clock
    });
    sets.iter().map(|own| {
        own.iter().any(|p| moved.contains(p))
            && upstream(many, &block, &cols, &moved, own).0.into_iter().any(reading)
    }).collect()
}

/// **Lower curve `i`, a point followed along its parameter, to the locus a relation holds to**
/// (`CurveBody::Followed(Some(_))`), or in space to the traced body one does (`space`, and the
/// body's index returned): its own definition, and the curve's columns (the free values
/// its rows read, `CurveE::unknowns`), values and pose (each inner unknown's entity and scalar).
/// Why it cannot be, where it cannot: the curve is then left as drawn, held to by nothing.
///
/// `held`: the point is one a moving frame holds (`Sketch::draw_held`), traced where it stands in
/// space, its three numbers in the frame columns after the free values'.
pub fn lower(sk: &mut Sketch, i: usize, held: bool) -> Result<Option<usize>, String> {
    let cv = &sk.curves[i];
    let Some(&point) = cv.args.first().filter(|e| e.kind == EntKind::Point) else {
        return Err("a followed curve traces a point".into());
    };
    let in_space = sk.plane_of(point.i()).is_none();
    let name = sk.curve_defs[cv.def as usize].param.clone();
    let clock = sk.held.get(&name).map(|h| h.param)
        .ok_or_else(|| format!("`{name}` is no parameter the drawing holds"))?;
    // a face family's side runs over its station's number and a place along the edge there (#1576)
    let across = sk.followed_across(i).map(str::to_string);
    let runs: Vec<String> = std::iter::once(name.clone()).chain(across.clone()).collect();
    let nf = runs.len();
    let mut clocks = vec![clock];
    if let Some(n) = &across {
        clocks.push(sk.held.get(n).map(|h| h.param)
            .ok_or_else(|| format!("`{n}` is no number the drawing holds"))?);
    }
    let readers: BTreeSet<u32> =
        runs.iter().flat_map(|n| crate::follow::readers(sk, n)).collect();
    if readers.is_empty() {
        return Err(format!("nothing the drawing states reads `{name}`"));
    }
    let free: BTreeMap<u32, &String> = sk.free_numbers().map(|(n, p)| (p, n)).collect();
    let derived: BTreeSet<u32> = sk.derived().iter().map(|d| d.param).collect();
    // what the frame holds still of the point it carries
    let within: Vec<u32> = if held { sk.own_params(point) } else { Vec::new() };
    // what moves: an unknown of the drawing that is no free value, nor the parameter itself
    let moves = |p: u32| {
        let q = &sk.params[p as usize];
        !q.fixed && !free.contains_key(&p) && !clocks.contains(&p) && !within.contains(&p)
    };
    // the rows the drawing solves, but those held to a followed point and the soft ones a drag adds
    let rows: Vec<usize> = (0..sk.constraints.len()).filter(|&k| {
        let c = &sk.constraints[k];
        c.states_rows() && !c.soft && !c.round_unplaced(sk) && c.rows_in(sk) > 0
            && !holds_followed(sk, c)
    }).collect();
    let cols: Vec<Vec<u32>> = rows.iter().map(|&k| read_by(sk, &sk.constraints[k])).collect();
    // the rows joined to the readers through what moves: a march's whole block
    let start = (0..rows.len()).filter(|&r| readers.contains(&sk.constraints[rows[r]].id));
    let (block, moved) = joined(&cols, start.collect(), moves);
    // what those rows leave free is no part of the motion: a point only the held relation places
    let (block, moved, short) = placed(sk, &block, &rows, &cols, moved);
    // the traced point is placed by what moves, or it is no curve: a coordinate left free is the
    // drawing's to solve through the trace as a free value, which no coordinate is
    let own = match sk.lift_of(point.i()).filter(|_| held) {
        Some(k) => sk.lifts[k].x.to_vec(),
        None => sk.own_params(point),
    };
    if short > 0 && own.iter().any(|p| !moved.contains(p) && moves(*p)) {
        let them = if short == 1 { "it" } else { "each" };
        return Err(format!("the rows that move with `{name}` leave {short} of the numbers they \
                            place free: a number solved through the trace is a free value — declare \
                            {them} (`param l: Length`), or leave {them} an instance's unbound \
                            number"));
    }
    // and of the rest, what it is worked out from
    let many = |r: usize| sk.constraints[rows[r]].rows_in(sk);
    let (block, moved) = upstream(many, &block, &cols, &moved, &own);
    if !own.iter().all(|p| moved.contains(p))
        || !block.iter().any(|&r| readers.contains(&sk.constraints[rows[r]].id)) {
        return Err(format!("the point it traces does not move with `{name}`"));
    }
    // the traced point's own first, so they are side by side, then every other in the drawing's
    // order: the pose, read off the sheet
    let pose: Vec<u32> = own.iter().copied()
        .chain(moved.iter().copied().filter(|p| !own.contains(p))).collect();
    let slot: BTreeMap<u32, usize> = pose.iter().enumerate().map(|(k, &p)| (p, k)).collect();
    // the columns, the free values the block reads, by name; and the values, the fixed numbers
    let mut columns: BTreeSet<&String> = BTreeSet::new();
    let mut values: BTreeSet<u32> = BTreeSet::new();
    for &r in &block {
        for &p in &cols[r] {
            if derived.contains(&p) {
                return Err("it reads a turned copy's number, which a curve held to cannot carry \
                            yet".into());
            }
            if let Some(n) = free.get(&p) {
                columns.insert(n);
            } else if !moved.contains(&p) && !within.contains(&p) && !clocks.contains(&p) {
                values.insert(p);
            }
        }
    }
    let columns: Vec<String> = columns.into_iter().cloned().collect();
    let value_names: Vec<String> = values.iter().map(|p| format!("#value{p}")).collect();
    let n_theta = columns.len() + within.len();
    let vars: Vec<String> = runs.iter().cloned().chain(columns.iter().cloned())
        .chain(within.iter().map(|p| format!("#held{p}")))
        .chain(value_names.iter().cloned()).collect();
    if !in_space && vars.len() > crate::tape::MAX_VARS {
        return Err(format!("its rows read {} numbers that do not move with `{name}`, and a curve \
                            held to reads at most {}", vars.len() - 1, crate::tape::MAX_VARS - 1));
    }
    let n_outer = vars.len();
    let n_q = pose.len();
    // (a contact pinned at the parameter reads it as a column of its own, the body's formal)
    let outer: BTreeMap<u32, usize> = clocks.iter().enumerate().map(|(k, &p)| (p, k))
        .chain(columns.iter().enumerate()
        .map(|(k, n)| (sk.free_vars[n], nf + k)))
        .chain(within.iter().enumerate().map(|(k, &p)| (p, nf + columns.len() + k)))
        .chain(values.iter().enumerate().map(|(k, &p)| (p, nf + n_theta + k)))
        .collect();
    let at = |p: u32| outer.get(&p).copied().or_else(|| slot.get(&p).map(|s| n_outer + s));
    let mut w: Vec<crate::tape::Tape> = Vec::new();
    let mut lowered: Vec<crate::locus::Row> = Vec::with_capacity(block.len());
    for &r in &block {
        let c = &sk.constraints[rows[r]];
        // a contact with a spline is stated over the whole of it: the march runs past the span the
        // drawing stands on (#1576)
        if let Some((kind, params, consts)) = c.whole_spline(sk) {
            let cols = params.into_iter().map(|p| at(p).map(|s| s as u32))
                .collect::<Option<Vec<u32>>>().ok_or("lowering lost a column")?;
            lowered.push(crate::locus::Row { kind, cols, consts });
            continue;
        }
        let over = if in_space { &vars[..nf + columns.len()] } else { &vars[..] };
        // a point a motion carries, its roll the text's tape in degrees, as a component trace's is
        if let Some(([lead, motion], consts, slot)) = c.carried_along(sk).filter(|_| in_space) {
            let Arg::Expr(e) = &c.args[slot] else { unreachable!("a stated roll is a text") };
            let ast = crate::expr::parse_in(&e.text, sk.units)?;
            let tape = crate::tape::Tape::compile(&ast.body, over)
                .map_err(|m| format!("`{}`: {m}", e.text))?;
            let read = |ps: Vec<u32>| ps.into_iter().map(|p| at(p).map(|s| s as u32))
                .collect::<Option<Vec<u32>>>().ok_or("lowering lost a column");
            let roll = (n_outer + n_q + w.len()) as u32;
            let cols = [read(lead)?, vec![roll], read(motion)?].concat();
            w.push(tape);
            lowered.push(crate::locus::Row { kind: crate::traced::RowKind::Carried, cols, consts });
            continue;
        }
        if c.on_a_span(sk) || !matches!(c.kernel_key(sk), KernelKey::Static(_)) || c.along.is_some() {
            return Err(format!("it holds {}, which a curve held to cannot carry yet",
                               crate::model::article(&crate::vocab::snake(c.kind.name()))));
        }
        // a row reading the parameter is its kind's free twin over its text's tape, the text in
        // the units a person writes and `(m, c)` the conversion, as a component trace's is
        let read = runs.iter().find_map(|n| crate::follow::reading_slot(sk, c, n));
        let (c, tape) = match read {
            Some(slot) => {
                if c.kind.dimension_slot() != Some(slot) || c.kind.free_kernel().is_none() {
                    let what = crate::model::article(&crate::vocab::snake(c.kind.name()));
                    return Err(format!("{what} reads `{name}` where no number of it runs"));
                }
                let Arg::Expr(e) = &c.args[slot] else { unreachable!("`reads` finds a text") };
                let ast = crate::expr::parse_in(&e.text, sk.units)?;
                let tape = crate::tape::Tape::compile(&ast.body, over)
                    .map_err(|m| format!("`{}`: {m}", e.text))?;
                let mut twin = c.clone();
                let m = crate::expr::to_arg_units(c.arg_kind(slot), 1.0);
                twin.free = Some(crate::expr::Free { param: PLACE, m, c: 0.0 });
                (twin, Some(tape))
            }
            None => (c.clone(), None),
        };
        let mut row_cols = Vec::new();
        for p in c.params(sk) {
            let s = match p {
                PLACE => n_outer + n_q + w.len(),
                p => at(p).ok_or("lowering lost a column")?,
            };
            row_cols.push(s as u32);
        }
        w.extend(tape);
        let consts = c.consts_on(sk, None);
        lowered.push(crate::locus::Row {
            kind: crate::traced::RowKind::Kernel(c.kernel_id()), cols: row_cols, consts });
    }
    let value_numbers: Vec<f64> = values.iter().map(|&p| sk.params[p as usize].value).collect();
    // a pose starts it, so its seeds are read by nothing
    let zero = crate::expr::Ast::Num(0.0, crate::units::Dim::SCALAR);
    let zero = crate::tape::Tape::compile(&zero, &vars[..nf]).expect("a number always compiles");
    let seeds = vec![zero; n_q];
    if in_space {
        let rows = lowered.into_iter().map(|r| crate::traced::Row {
            kind: r.kind, cols: r.cols, consts: r.consts,
        }).collect();
        let body = crate::traced::Body::new(nf, n_outer, n_theta, n_q, 0, w, seeds, rows,
                                            Default::default())?.posed();
        return Ok(Some(space(sk, i, body, columns, value_numbers, pose, held, across)));
    }
    let seeds = pose.iter().map(|&p| seed(sk.params[p as usize].value, &vars)).collect();
    // each inner unknown an entity's own scalar, which its pose is read by and carried as
    let refs = owned(sk, &pose)?;
    let rates = crate::locus::Rates { rows: Vec::new(), init: Vec::new(), pose: false };
    let locus = crate::locus::Locus::new(n_outer, columns.len(), n_q, 0, w, seeds, lowered,
                                         Vec::new(), rates)?;
    let cv = &sk.curves[i];
    let shared = &sk.curve_defs[cv.def as usize];
    let def = CurveDef {
        name: format!("followed:{name}#{i}"),
        component: String::new(),
        port: String::new(),
        formals: shared.formals.clone(),
        columns: columns.clone(),
        values: value_names,
        param: name,
        turns: shared.turns,
        vars,
        body: CurveBody::Followed(Some(locus)),
        pose_of: Vec::new(),
        home: false,
    };
    let at = match sk.curve_defs.iter().position(|d| d.name == def.name) {
        Some(k) => {
            sk.curve_defs[k] = def;
            k
        }
        None => {
            sk.curve_defs.push(def);
            sk.curve_defs.len() - 1
        }
    };
    let cv = &mut sk.curves[i];
    cv.def = at as u32;
    cv.unknowns = columns;
    cv.values = value_numbers;
    cv.pose = refs;
    Ok(None)
}

/// The number `v` as a tape over `vars`.
fn seed(v: f64, vars: &[String]) -> crate::tape::Tape {
    crate::tape::Tape::compile(&crate::expr::Ast::Num(v, crate::units::Dim::SCALAR), vars)
        .expect("a number always compiles")
}

/// The numbers a row is lowered over: a contact's with a spline are the whole spline's.
fn read_by(sk: &Sketch, c: &crate::constraints::Constraint) -> Vec<u32> {
    c.whole_spline(sk).map_or_else(|| c.params(sk), |(_, params, _)| params)
}

/// Each of `pose`'s unknowns as an entity's own scalar: the entity, and which of its own.
fn owned(sk: &Sketch, pose: &[u32]) -> Result<Vec<(EntRef, usize)>, String> {
    let owners = (0..sk.points.len()).map(EntRef::point)
        .chain((0..sk.circles.len()).map(EntRef::circle))
        .chain((0..sk.arcs.len()).map(EntRef::arc));
    let mut of: BTreeMap<u32, (EntRef, usize)> = BTreeMap::new();
    for e in owners {
        for (j, p) in sk.own_params(e).into_iter().enumerate() {
            of.entry(p).or_insert((e, j));
        }
    }
    pose.iter().map(|p| of.get(p).copied().ok_or_else(|| {
        format!("it moves `{}`, a number no point, circle or arc of the drawing owns, which a \
                 curve held to cannot carry yet", sk.params[*p as usize].name)
    })).collect()
}

/// **The traced body a point followed in space is held to through** (#398 F): `body`, over the
/// free values `columns` (the curve's own, `CurveE::unknowns`) and the fixed `values`, its pose
/// the unknowns the march moves.  The curve is its argument, so its columns are the curve's, and
/// after it the point a moving frame holds, where it traces one (`held`), its columns the point's.
#[allow(clippy::too_many_arguments)]
fn space(
    sk: &mut Sketch, i: usize, body: crate::traced::Body, columns: Vec<String>, values: Vec<f64>,
    pose: Vec<u32>, held: bool, across: Option<String>,
) -> usize {
    let cv = &mut sk.curves[i];
    cv.unknowns = columns;
    let (mut over, class) = (vec![cv.over.clone()], cv.class.clone());
    // the place along the edge, from one end to the other
    over.extend(across.map(|n| crate::model::Running::new(&n, crate::units::Dim::SCALAR, 0.0, 1.0)));
    let twin = cv.args.first().copied().filter(|_| held);
    let args = std::iter::once(EntRef::new(EntKind::Curve, i)).chain(twin).collect();
    sk.traced.push(crate::model::TracedE {
        body, args, values, over,
        home: [0.0; 2], pose, name: String::new(), class,
    });
    sk.traced.len() - 1
}

