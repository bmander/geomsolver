//! **The numeric cross-check**: the Jacobian's rank where the drawing stands, the parameters that
//! can actually move, and the dependencies among its rows — everything the matching reads is
//! structural and cannot see a theorem-induced dependency, and this is what does.  The whole
//! Jacobian is factored dense up to `NUMERIC_MAX` free parameters, and past it part by part over
//! the block-triangular order (#88, `parts`).

use super::*;
use crate::constraints::same_constraint;
use crate::linalg::{
    norm, rank_and_nullspace, rank_and_nullspace_with, rrqr_with, Mat, RankNull, Tol,
};
use crate::system::SparseConditioned;
use crate::witness::{movable_columns, screen, shaky_warning};

/// A null-space entry below this is zero: the parameter does not move, the row takes no part.
const RTOL: f64 = 1e-8;

/// `RTOL`, or how surely `left`'s null space is known where that is less: rounding turns it toward
/// the direction the matrix takes most nearly to nothing by the rounding over that singular value
/// (#1723).  A linkage 3e-6 mm off its toggle has one of 5e-9 beside a rank's 1e-9, and put 1.1e-8
/// of itself in a dependency of rows it shares nothing with: the crank was named a surplus.
fn known(left: &RankNull) -> f64 {
    let least = left.rank.checked_sub(1).map_or(f64::INFINITY, |r| left.s[r]);
    RTOL.max(f64::EPSILON * left.s.first().copied().unwrap_or(0.0) / least)
}

/// How far the numeric cross-check reaches.
pub(super) struct Gate {
    /// Ranks are read at all: below `numeric_max`, or asked for.  The claims and the parameters'
    /// ledgers read theirs under the same gate.
    pub numeric: bool,
    /// The whole Jacobian is factored: ranks are read and there is a matrix to read them of.
    whole: bool,
    /// Past the dense limit the whole matrix is not factored, but its parts are (#88).
    pub by_parts: bool,
    /// Neither reading is taken.
    pub skipped: bool,
    /// The dependent rows are read for the constraints worth removing: all but `movable`.
    dependencies: bool,
}

impl Gate {
    pub fn of(opts: &DiagnoseOptions, sys: &System) -> Gate {
        let n_cols = sys.n_free;
        let some = n_cols > 0 && sys.n_res > 0;
        let numeric = opts.numeric.unwrap_or(n_cols <= opts.numeric_max);
        let by_parts = opts.numeric.is_none() && !numeric && some;
        let skipped = opts.numeric.is_none() && !numeric && !by_parts;
        Gate { numeric, whole: numeric && some, by_parts, skipped, dependencies: true }
    }

    /// The same reading of the rank and what moves, naming no constraint (`diagnose::movable`).
    pub(super) fn movable(self) -> Gate {
        Gate { dependencies: false, ..self }
    }
}

/// The numeric cross-check's answer at this configuration.
#[derive(Default)]
pub(super) struct Numeric {
    /// The Jacobian's rank, screened; `None` where it was not read.
    pub rank: Option<usize>,
    /// The motions the screen blocked (`Diagnosis::shaky`).
    pub shaky: usize,
    /// The parameters that can actually move, wherever the rank was read: rows of the null space
    /// that are nonzero.  Sharper than the DM under-block (which counts a parameter as free if it
    /// could be in some generic assignment); evaluated at the current configuration.
    pub movable: Option<Vec<u32>>,
    /// The dependencies among the rows, where the rank says there are any.
    pub dependencies: Option<Dependencies>,
}

/// The constraints a numeric reading finds wholly implied (`removable_constraints`).
pub(super) struct Dependencies {
    /// By any rows at all.
    pub removable: Vec<u32>,
    /// By the relations alone, an exact duplicate left out: what the relations already say.  The
    /// static "carries a dimension" test (`states_no_number`) stands in for the witness criterion
    /// (the deficiency survives jittered dimensions) because this runs after every edit.  An exact
    /// duplicate is never a theorem: two levels of one line match two variables, so the graph
    /// passes them, but a copy is a surplus whatever it is made of.
    pub implied: Vec<u32>,
    /// The constraints the dependencies no removable one takes are among (`said_twice`), and
    /// how many such dependencies there are.
    pub twice: (Vec<u32>, usize),
}

impl Dependencies {
    fn of(sk: &Sketch, removable: Vec<u32>, removable_rel: Vec<u32>) -> Dependencies {
        let implied = removable_rel.into_iter().filter(|&c| !duplicated(sk, c)).collect();
        Dependencies { removable, implied, twice: (Vec::new(), 0) }
    }
}

/// **The constraints a row said twice is among, where no one of them can go** (#850): the
/// dependencies among the rows (`w`, an orthonormal basis of the left null space, a column each,
/// a row per residual row of `row_c`) that leaving out every constraint `removable` names would
/// not take — those of W that vanish on its rows, `W · null(W[R])` — and the constraints whose
/// rows they reach, intrinsic ones too, in row order, with how many such dependencies there are.
/// A point held on two axes that meet, and the axes held through a point there: four statements
/// of two rows over the point's three numbers, each needed, and one row past them — no statement
/// is implied whole, so `removable` names none, and the count said "1700 equations, structural
/// rank 1699" and nothing more.
fn said_twice(w: &Mat, row_c: &[u32], removable: &[u32], rtol: f64) -> (Vec<u32>, usize) {
    let removable: BTreeSet<u32> = removable.iter().copied().collect();
    let named: Vec<usize> = (0..w.rows).filter(|&r| removable.contains(&row_c[r])).collect();
    // every row reached is a removable constraint's: their leaving out takes every dependency
    if w.cols == 0 || named.len() == w.rows {
        return (Vec::new(), 0);
    }
    // each row of `W · N`, where N spans the dependencies that vanish on the rows named
    let n = (!named.is_empty()).then(|| {
        let tol = crate::linalg::Tol::Abs(TWICE);
        crate::linalg::rank_and_nullspace_with(&w.select_rows(&named), tol).null()
    });
    let left = n.as_ref().map_or(w.cols, |n| n.cols);
    if left == 0 {
        return (Vec::new(), 0);
    }
    let mut ids: Vec<u32> = Vec::new();
    let mut seen = BTreeSet::new();
    for r in 0..w.rows {
        let share = match &n {
            Some(n) => n.mul_t_vec(w.row(r)),
            None => w.row(r).to_vec(),
        };
        if share.iter().any(|v| v.abs() > rtol) && seen.insert(row_c[r]) {
            ids.push(row_c[r]);
        }
    }
    (ids, left)
}

/// A dependency that touches the rows of the constraints named removable less than this (W being
/// orthonormal, an absolute measure) is one their leaving out does not take (`said_twice`).
const TWICE: f64 = 1e-6;

/// The numeric cross-check, the whole Jacobian or its parts as `gate` says.
pub(super) fn read(
    sk: &mut Sketch,
    sys: &mut System,
    m: &Matched,
    gate: &Gate,
    wit: Option<&WitnessReport>,
    warnings: &mut Vec<String>,
) -> Numeric {
    let out = if gate.whole {
        whole(sk, sys, m, gate, wit, warnings)
    } else if gate.by_parts {
        by_parts(sk, sys, m, gate, warnings)
    } else {
        return Numeric::default();
    };
    if let Some(rank) = out.rank.filter(|&r| r < m.dm.rank) {
        let structural = m.dm.rank;
        warnings.push(format!(
            "structural rank {structural} but numeric rank {rank}: a dependency the graph cannot \
             see (theorem-induced or degenerate configuration) — Stage 4"
        ));
    }
    out
}

/// The numeric cross-check on the whole Jacobian, factored dense.
fn whole(
    sk: &mut Sketch,
    sys: &mut System,
    m: &Matched,
    gate: &Gate,
    wit: Option<&WitnessReport>,
    warnings: &mut Vec<String>,
) -> Numeric {
    // the conditioned Jacobian at z, kept for the dependencies below rather than built a second
    // time at the same pose — the screen leaves both sketch and system as it found them, so it
    // is still the right matrix afterwards
    let mut cond: Option<crate::system::Conditioned> = None;
    // the motions the screen blocked, where it is this reading that took it
    let mut held: Option<Mat> = None;
    let (rank, shaky, movable) = match wit {
        // same J at the same x, screened already
        Some(w) if w.used_current => (w.numeric_rank, w.blocked, m.params(&w.movable)),
        _ => {
            let z = sys.z0(sk);
            let c = sys.conditioned(&z);
            let rn = c.rank_and_nullspace(RANK_TOL);
            cond = Some(c);
            if !rn.converged {
                // no rank at all, rather than the zero a failed SVD leaves behind — which
                // reads as "every constraint is redundant"
                warnings.push(
                    "numeric rank unavailable: the SVD did not converge (a degenerate or \
                     non-finite Jacobian) — the structural analysis stands alone"
                        .to_string(),
                );
                return Numeric::default();
            }
            let (rank, null, blocked) =
                screened(sk, sys, &z, rn.null(), rn.rank, m, warnings);
            let shaky = blocked.cols;
            held = Some(blocked);
            (rank, shaky, m.params(&movable_columns(&null, RTOL)))
        }
    };
    // ...and name the constraints worth removing, or the report would say "over-constrained"
    // with nothing to point at.  One extra SVD, only where something is redundant at all —
    // whether the matching saw it or only the Jacobian does.  Run only on the second case, a
    // determined square with a stated side had every one of its ten constraints `over`, the side
    // length first: the matching's over-block at DOF 0 is every row touching the cluster, where
    // W's reading is the relation-only closure it always was, which is `implied` and nothing to
    // fix (#45.5).
    let dependencies = (gate.dependencies && rank < m.n_rows()).then(|| {
        let z = sys.z0(sk);
        let j = cond.unwrap_or_else(|| sys.conditioned(&z));
        let left = j.left_nullspace(RANK_TOL);
        let rtol = known(&left);
        let blocked = match held {
            Some(b) => b,
            // the witness's own reading says how many it blocked and not which
            None if shaky > 0 => {
                let rn = j.rank_and_nullspace(RANK_TOL);
                screened(sk, sys, &z, rn.null(), rn.rank, m, &mut Vec::new()).2
            }
            None => Mat::zeros(sys.n_free, 0),
        };
        let bent = Bent::of(sys, &z, &blocked);
        let hard = sys.hard_rows();
        let w = bent.lasting(left.null(), &hard);
        // `implied` is what the relations alone already say: the same test on the left null
        // space of the relation-only rows (a dependency there embeds in W, so this is a subset
        // of the removable set).  Whatever is removable only with a dimension's help is `over`.
        let rel_rows: Vec<usize> = (0..j.rows())
            .filter(|&r| sk.constraint(m.row_c[r]).is_some_and(states_no_number))
            .collect();
        let (w_rel, rtol_rel) = if rel_rows.len() == j.rows() {
            (w.clone(), rtol)
        } else {
            let of: Vec<usize> = rel_rows.iter().map(|&r| hard[r]).collect();
            let left = j.select_rows(&rel_rows).left_nullspace(RANK_TOL);
            (bent.lasting(left.null(), &of), known(&left))
        };
        let row_c_rel: Vec<u32> = rel_rows.iter().map(|&r| m.row_c[r]).collect();
        let removable = removable_constraints(sk, &w, &m.row_c, rtol);
        let removable_rel = removable_constraints(sk, &w_rel, &row_c_rel, rtol_rel);
        let twice = said_twice(&w, &m.row_c, &removable, rtol);
        Dependencies { twice, ..Dependencies::of(sk, removable, removable_rel) }
    });
    Numeric { rank: Some(rank), shaky, movable: Some(movable), dependencies }
}

/// The numeric cross-check past the dense limit: the same reading part by part (#88).
fn by_parts(
    sk: &mut Sketch,
    sys: &mut System,
    m: &Matched,
    gate: &Gate,
    warnings: &mut Vec<String>,
) -> Numeric {
    let z = sys.z0(sk);
    let ByParts { rank, null, shaky, dependent } =
        numeric_by_parts(sk, sys, m, &z, gate.dependencies, warnings);
    let dependencies = dependent.filter(|_| rank < m.n_rows()).map(|d| Dependencies {
        twice: d.twice,
        ..Dependencies::of(sk, d.all, d.rel)
    });
    Numeric {
        rank: Some(rank),
        shaky,
        movable: Some(m.params(&movable_columns(&null, RTOL))),
        dependencies,
    }
}

/// Constraints that could be deleted without losing any information, given `w`, a basis of the
/// left null space of the Jacobian (one column per dependency).
///
/// With W orthonormal, dropping a set of rows R gives
/// `rank(J minus R) = rank(J) - |R| + rank(W[R])`, so a constraint is free to delete exactly when
/// its own rows are *independent* in W.  That distinction is the whole point: an arc whose
/// endpoints are mirrored about a line through its centre makes one of `Symmetric`'s two residuals
/// implied by the arc's radius equations, but `Symmetric` still carries the perpendicularity — its
/// two rows are dependent in W, it is doing real work, and telling the user to remove it would be
/// wrong.  Only a wholly implied constraint is worth naming.
///
/// Intrinsic constraints are skipped: they come with the primitive and cannot be deleted.
pub fn removable_constraints(sk: &Sketch, w: &Mat, row_c: &[u32], rtol: f64) -> Vec<u32> {
    if w.rows == 0 || w.cols == 0 {
        return Vec::new();
    }
    let mut rows: Vec<(u32, Vec<usize>)> = Vec::new();
    let mut at: BTreeMap<u32, usize> = BTreeMap::new(); // constraint -> its slot in `rows`
    for (r, &c) in row_c.iter().enumerate() {
        match at.get(&c) {
            Some(&i) => rows[i].1.push(r),
            None => {
                at.insert(c, rows.len());
                rows.push((c, vec![r]));
            }
        }
    }
    let intrinsic: BTreeSet<u32> =
        sk.constraints.iter().filter(|c| c.is_intrinsic()).map(|c| c.id).collect();
    let mut out = Vec::new();
    for (cid, rs) in rows {
        if intrinsic.contains(&cid) {
            continue;
        }
        // W is orthonormal, so both tests here are absolute and fair to every row alike
        let sub = w.select_rows(&rs);
        let peak = crate::linalg::absmax(&sub.data);
        if peak <= rtol {
            continue;
        }
        if rank_and_nullspace(&sub, rtol).rank == rs.len() {
            out.push(cid);
        }
    }
    out
}

/// Whether constraint `c` says exactly what another that acts says.  `same_constraint` compares
/// what is said, not whether it is said: a claim restating a relation matches it exactly, and
/// counted as a duplicate it would move that relation out of `implied` and into `over` — a claim
/// making the sketch over-constrained, which is the one thing §9.7 promises cannot happen.  Only
/// what acts can duplicate.
fn duplicated(sk: &Sketch, c: u32) -> bool {
    sk.constraint(c).is_some_and(|m| {
        sk.constraints.iter().any(|o| o.acts() && o.id != c && same_constraint(o, m))
    })
}

/// The second-order screen on a numeric reading's null space, as both readings take it: where
/// the Jacobian claims motions the matching cannot account for, settle-test them — a tangency at
/// its own contact is a double root whose "motion" walks back.  `screen` owns both guards (only
/// at a solution, never more than the discrepancy, so a motion the matching also sees is safe).
/// The rank screened, the motions left, and the ones it blocked.
fn screened(
    sk: &mut Sketch,
    sys: &mut System,
    z: &[f64],
    null: Mat,
    rank: usize,
    m: &Matched,
    warnings: &mut Vec<String>,
) -> (usize, Mat, Mat) {
    let cap = m.dm.rank.saturating_sub(rank);
    let all = null.clone();
    let (null, blocked) = screen(sk, sys, (&m.adj, &m.row_c), z, null, cap);
    if blocked > 0 {
        warnings.push(shaky_warning(blocked));
    }
    let gone = if blocked > 0 { beside(&all, &null) } else { Mat::zeros(sys.n_free, 0) };
    (rank + blocked, null, gone)
}

/// The ways of `all` that run across every way of `kept`, a part of it: both orthonormal columns, and
/// so are these.  The screen cuts what it keeps anew, so no column of `all` need be among them.
fn beside(all: &Mat, kept: &Mat) -> Mat {
    if kept.cols == 0 {
        return all.clone();
    }
    let mut along = Mat::zeros(kept.cols, all.cols);
    for c in 0..all.cols {
        for (k, x) in kept.mul_t_vec(&all.col(c)).into_iter().enumerate() {
            along.set(k, c, x);
        }
    }
    let none = crate::linalg::rank_and_nullspace_with(&along, crate::linalg::Tol::Abs(0.5)).null();
    let cols: Vec<Vec<f64>> = (0..none.cols).map(|c| all.mul_vec(&none.col(c))).collect();
    Mat::from_vec(cols.len(), all.rows, cols.concat()).transpose()
}

/// **How the rows bend along the motions the screen blocked** (#1723): each row's second
/// derivative along every two of them, a row per residual row.
///
/// A repeated equation is an identity among the rows, which holds as the drawing moves: `ω · r`
/// has no second derivative along a motion that is none of the rows' to first order.  At a double
/// root the rows depend too — four rods in line, their lengths adding up — and only there: the
/// combination bends along the motion it blocks, which is what blocks it.  That one says nothing
/// twice, and to name its statements as a surplus is wrong: without any one of them the drawing
/// moves.
struct Bent(Mat);

impl Bent {
    fn of(sys: &mut System, z: &[f64], blocked: &Mat) -> Bent {
        let k = blocked.cols;
        let mut bend = Mat::zeros(sys.n_res, k * (k + 1) / 2);
        let step = 1e-5 * sys.extent.max(1.0);
        let ways: Vec<Vec<f64>> = (0..k).map(|c| blocked.col(c)).collect();
        let mut c = 0;
        for a in 0..k {
            let mut at = |s: f64| {
                sys.conditioned_sparse(&z.iter().zip(&ways[a]).map(|(z, v)| z + s * v).collect::<Vec<_>>())
            };
            let (on, back) = (at(step), at(-step));
            for b in &ways[a..] {
                for r in 0..bend.rows {
                    bend.set(r, c, (on.row_dot(r, b) - back.row_dot(r, b)) / (2.0 * step));
                }
                c += 1;
            }
        }
        Bent(bend)
    }

    /// The dependencies of `w` (orthonormal columns, over the residual rows `of`) that no blocked
    /// motion bends: a basis of them, orthonormal, `w` itself where none is blocked.
    fn lasting(&self, w: Mat, of: &[usize]) -> Mat {
        if self.0.cols == 0 || w.cols == 0 {
            return w;
        }
        let bend = self.0.select_rows(of);
        let size = (0..bend.cols).map(|c| norm(&bend.col(c))).fold(0.0, f64::max);
        // each way's bend against each dependency
        let mut across = Mat::zeros(bend.cols, w.cols);
        for c in 0..bend.cols {
            for (k, x) in w.mul_t_vec(&bend.col(c)).into_iter().enumerate() {
                across.set(c, k, x);
            }
        }
        let still = crate::linalg::rank_and_nullspace_with(
            &across, crate::linalg::Tol::Abs(BENT * size)).null();
        let cols: Vec<Vec<f64>> = (0..still.cols).map(|c| w.mul_vec(&still.col(c))).collect();
        Mat::from_vec(cols.len(), w.rows, cols.concat()).transpose()
    }
}

/// A dependency that bends by less than this, of the rows' own bend, does not.
const BENT: f64 = 1e-5;

/// A row that states no number anyone edits — a relation, or a derivative row whatever its row
/// states (#148) — so a dependency through it is no surplus: the `implied` side of the line.
fn states_no_number(c: &Constraint) -> bool {
    !c.kind.has_dimension() || c.along.is_some()
}

/// What the parts say together (`parts`, #88): the whole Jacobian's rank and null space, screened,
/// and the constraints wholly implied — by any rows, and by relations alone.
struct ByParts {
    rank: usize,
    /// One column per motion, a row per free column.
    null: Mat,
    /// How many motions the screen blocked.
    shaky: usize,
    /// What the dependent rows name, where they were read.
    dependent: Option<Removable>,
}

/// The constraints the parts' dependent rows name: removable among all of them, among the
/// relations', and the constraints a row said twice is among (`said_twice`).
struct Removable {
    all: Vec<u32>,
    rel: Vec<u32>,
    twice: (Vec<u32>, usize),
}

/// **What the parts read, for a caller to hold it to the Jacobian itself** (#88, #780): the
/// conditioned Jacobian where `sk` stands, how many of its rows the parts read (the hard ones),
/// the motions the parts read (each a value per free column) and the dependencies among those
/// rows (each a value per residual row) — what `diagnose` reads past `NUMERIC_MAX`, without the
/// whole SVD it is otherwise held to.
#[doc(hidden)]
pub fn parts_null_spaces(sk: &Sketch) -> (SparseConditioned, usize, Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let mut sys = System::new(sk);
    let z = sys.z0(sk);
    let j = sys.conditioned_sparse(&z);
    let hard = sys.hard_rows();
    let all = parts::order(&j, &hard);
    let (null, left) = parts::null_spaces(&j, &all);
    (j, hard.len(), null, left)
}

/// **The rank of the hard rows where `z` stands and the motions they allow** (#1056), read as
/// `diagnose` reads them: factored whole up to `NUMERIC_MAX` free columns and part by part past
/// it, with no dependency among the rows — each motion a column `n_free` long.
pub fn rank_and_null(sys: &mut System, z: &[f64]) -> (usize, Mat) {
    let n = sys.n_free;
    if n <= NUMERIC_MAX {
        let rn = sys.conditioned(z).rank_and_nullspace(RANK_TOL);
        return (rn.rank.min(n), rn.null());
    }
    let j = sys.conditioned_sparse(z);
    let null = parts::right_null(&j, &parts::order(&j, &sys.hard_rows()));
    (n - null.len(), Mat::from_vec(null.len(), n, null.concat()).transpose())
}

/// `diagnose::ways`: the rank of each of `these` among the motions of the parts it has numbers in.
pub(super) fn ways(
    sk: &mut Sketch, sys: &mut System, m: &Matched, these: &[&BTreeSet<u32>],
) -> Vec<usize> {
    let z = sys.z0(sk);
    let j = sys.conditioned_sparse(&z);
    let hard = sys.hard_rows();
    let cols: Vec<usize> = (0..m.n_cols).collect();
    let parts = crate::graph::bipartite_components(&m.adj, m.n_cols).split(&hard, &cols);
    // where each free parameter stands among its part's columns
    let at: BTreeMap<u32, (usize, usize)> = parts.iter().enumerate()
        .flat_map(|(k, (_, cols))| cols.iter().enumerate().map(move |(i, &c)| (c, (k, i))))
        .map(|(c, at)| (m.free_params[c], at)).collect();
    let mut read: BTreeMap<usize, Mat> = BTreeMap::new();
    these.iter().map(|ps| {
        let mut of: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for &(k, c) in ps.iter().filter_map(|p| at.get(p)) {
            of.entry(k).or_default().push(c);
        }
        of.into_iter().map(|(k, cols)| {
            let null = read.entry(k).or_insert_with(|| motions(sk, sys, m, &z, &j, &parts[k]));
            rrqr_with(&null.select_rows(&cols), Tol::Rel(RTOL)).0
        }).sum()
    }).collect()
}

/// The motions the rows of one connected part leave it, screened, a row per column of the part:
/// read as the whole drawing's are (`rank_and_null`).
fn motions(
    sk: &mut Sketch, sys: &mut System, m: &Matched, z: &[f64], j: &SparseConditioned,
    (rows, cols): &(Vec<usize>, Vec<usize>),
) -> Mat {
    let dense = (cols.len() <= NUMERIC_MAX && !rows.is_empty())
        .then(|| rank_and_nullspace_with(&j.dense(rows, cols), Tol::Abs(RANK_TOL)))
        .filter(|rn| rn.converged);
    let null = dense.map(|rn| rn.null()).unwrap_or_else(|| {
        let part = j.select(rows, cols);
        let all: Vec<usize> = (0..rows.len()).collect();
        let null = parts::right_null(&part, &parts::order(&part, &all));
        Mat::from_vec(null.len(), cols.len(), null.concat()).transpose()
    });
    let matched = cols.iter().filter(|&&c| m.dm.mate_col[c] >= 0).count();
    let short = (matched + null.cols).saturating_sub(cols.len());
    if short == 0 {
        return null;
    }
    // (the screen moves the drawing, so it reads a motion of all its columns)
    let mut whole = Mat::zeros(m.n_cols, null.cols);
    for (i, &c) in cols.iter().enumerate() {
        (0..null.cols).for_each(|k| whole.set(c, k, null.at(i, k)));
    }
    screen(sk, sys, (&m.adj, &m.row_c), z, whole, short).0.select_rows(cols)
}

/// `dependencies` false reads the rank and the null space alone: no left null space.
fn numeric_by_parts(
    sk: &mut Sketch, sys: &mut System, m: &Matched, z: &[f64], dependencies: bool,
    warnings: &mut Vec<String>,
) -> ByParts {
    let j = sys.conditioned_sparse(z);
    let hard = sys.hard_rows();
    let all = parts::order(&j, &hard);
    // each hard row's constraint, by the full residual vector's rows
    let mut of_row = vec![u32::MAX; sys.n_res];
    for (&r, &c) in hard.iter().zip(&m.row_c) {
        of_row[r] = c;
    }
    // (more rows than columns have a dependency whatever the rank)
    let (null, left) = if dependencies && hard.len() > sys.n_free {
        let (null, left) = parts::null_spaces(&j, &all);
        (null, Some(left))
    } else {
        (parts::right_null(&j, &all), None)
    };
    // vectors as the columns of a matrix
    let as_cols = |vs: &[Vec<f64>], n: usize| Mat::from_vec(vs.len(), n, vs.concat()).transpose();
    // a dependency among rows only where there are more rows than the rank; among relations
    // only where there is one among all the rows
    let bare = sys.n_free - null.len();
    let (rank, null, blocked) =
        screened(sk, sys, z, as_cols(&null, sys.n_free), bare, m, warnings);
    let shaky = blocked.cols;
    if !dependencies {
        return ByParts { rank, null, shaky, dependent: None };
    }
    let sk: &Sketch = sk;
    let relation = |r: &usize| sk.constraint(of_row[*r]).is_some_and(states_no_number);
    let numbered: Vec<usize> = hard.iter().copied().filter(|r| !relation(r)).collect();
    // every row of the constraints a left null space reaches, and whose each is: one it is nothing on
    // too, or a constraint of two rows it takes one of reads as wholly implied (#1723)
    let n_res = sys.n_res;
    let reached = |w: &[Vec<f64>]| {
        let named: BTreeSet<u32> = (0..n_res).filter(|&r| w.iter().any(|v| v[r] != 0.0))
            .map(|r| of_row[r]).collect();
        let rows: Vec<usize> = (0..n_res).filter(|&r| named.contains(&of_row[r])).collect();
        let m = as_cols(w, n_res).select_rows(&rows);
        let ids: Vec<u32> = rows.iter().map(|&r| of_row[r]).collect();
        (m, ids)
    };
    let removable = |w: &[Vec<f64>]| {
        let (m, ids) = reached(w);
        removable_constraints(sk, &m, &ids, RTOL)
    };
    let rows = hard.len();
    let all_rows = left.unwrap_or_else(|| {
        if bare < rows { parts::left_null(&j, &all) } else { Vec::new() }
    });
    // the parts' reading is a basis and not an orthonormal one, which `said_twice` reads
    // (spanning what they do, so reaching the same rows, in the same order)
    let unit: Vec<Vec<f64>> = all_rows.iter().map(|v| (v, crate::linalg::norm(v)))
        .filter(|&(_, n)| n > 0.0)
        .map(|(v, n)| v.iter().map(|x| x / n).collect())
        .collect();
    let unit = crate::linalg::orthonormalize(&unit, 1e-10);
    let bent = Bent::of(sys, z, &blocked);
    let every: Vec<usize> = (0..n_res).collect();
    let lasting = |w: &[Vec<f64>]| -> Vec<Vec<f64>> {
        let w = bent.lasting(as_cols(w, n_res), &every);
        (0..w.cols).map(|c| w.col(c)).collect()
    };
    let (rel_rows, named, unit) = if shaky > 0 {
        let unit_rel = parts::left_null_without(&unit, &numbered);
        let unit = lasting(&unit);
        (lasting(&crate::linalg::orthonormalize(&unit_rel, 1e-10)), unit.clone(), unit)
    } else {
        (parts::left_null_without(&unit, &numbered), all_rows, unit)
    };
    let (m, ids) = reached(&named);
    let removable_all = removable_constraints(sk, &m, &ids, RTOL);
    let (w, _) = reached(&unit);
    let twice = said_twice(&w, &ids, &removable_all, RTOL);
    let dependent = Removable { all: removable_all, rel: removable(&rel_rows), twice };
    ByParts { rank, null, shaky, dependent: Some(dependent) }
}
