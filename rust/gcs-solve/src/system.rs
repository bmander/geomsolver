//! Compile a sketch to a flat evaluation plan; evaluate r(z), J(z); solve.
//!
//! `System` groups the sketch's constraints by kernel type into *blocks* — pure arrays of (kernel
//! id, global parameter indices, constants) — and owns the residual/Jacobian loop, the sparsity
//! structure and the solve iteration.  The Jacobian's structure (CSR indices, duplicate-summing
//! scatter map) is computed once at compile time; each evaluation only refills `data`.
//!
//! This compile-once / evaluate-many seam is the architectural boundary the program's Stage 1
//! calls for: the object model stays out of the hot loop.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::constraints::Constraint;
use crate::diagnose::analysis::Reach;
use crate::envelope::held::{self, MovedJac};
use crate::kernels::{self, Kernel, KernelKey};
use crate::linalg::{rank_and_nullspace_with, rrqr_with, Mat, RankNull, Tol};
use crate::model::{EntKind, EntRef, Sketch};
use crate::sparse::Ata;
use std::collections::BTreeMap;
use std::sync::Arc;

/// Free params up to which J is dense (exact minimum-norm step + rank); sparse normal equations
/// above.
pub const DENSE_MAX: usize = 120;

pub struct Block {
    pub kid: usize,
    pub count: usize,
    pub row0: usize,
    /// (count * n_par) global parameter index per local column.
    pub gidx: Vec<i32>,
    /// (count * n_const)
    pub consts: Vec<f64>,
    pub cids: Vec<u32>,
    jac_off: usize,
}

/// The tolerance a rank is judged at: a singular value of a `Conditioned` Jacobian below this
/// is zero.  Dimensionless and absolute — "a motion the size of the drawing changes this
/// residual by less than `RANK_TOL` of its own units" — so it is the same statement in every
/// sketch at every size.  The one number the diagnosis, the witness and `System::rank` share.
pub const RANK_TOL: f64 = 1e-9;

/// How far past where a solve stopped a driven deflection is read to tell the edge of its mesh
/// (`System::stop_at`), as a fraction of the drawing's extent: a step the solve could not take,
/// and no further.
const EDGE: f64 = 1e-3;

/// **Why a failed solve stopped where it did** (#510 P7, S2; `System::stop_at`): what every
/// retry and recovery after the attempt asks (`System::stop`, set by the attempt), and the
/// diagnosis says.
#[derive(Clone, Debug, PartialEq)]
pub enum Stop {
    /// Nothing an analysis says: the solve's, or a conflict's.
    Other,
    /// Every driven deflection that fails, out of reach of what drives it, with its verdict.
    OutOfReach(Vec<(u32, Reach)>),
    /// Folded on a mesh it is read on: each row at its edge with how far it read (none where one
    /// cannot be read at all).
    Folded(Vec<(u32, Reach)>),
}

thread_local! {
    /// What a compile makes stale on this thread: the `forget` of every cache keyed by where a
    /// contact's constants live, each put here by the cache itself (`forget_at_compile`).
    static FORGET: std::cell::RefCell<Vec<fn()>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Have every compile on this thread call `forget` (`System::new`).  A cache keyed by where a
/// contact's constants live calls this once, from its own `thread_local!` initializer, so the
/// solver need not name each feature that keeps one: a cache never touched has nothing to forget.
pub fn forget_at_compile(forget: fn()) {
    FORGET.with(|f| f.borrow_mut().push(forget));
}

/// `‖Jᵀr‖∞ / (‖J‖∞ ‖r‖∞)` below which a pose counts as stationary (`System::stationary`).  At
/// a minimum the solvers actually reach, the ratio is rounding — 1e-12 and below; a solve
/// that stopped short of one is off by orders of magnitude, so the line between them is wide.
pub const STATIONARY_TOL: f64 = 1e-6;

/// Rows of the Jacobian at z with the units divided out: row r over
/// `max(1, extent)^(degree - 1)`, columns already in world length (`z = x * col_scale`).  Every
/// entry is dimensionless and O(1) for a well-posed row, so a singular value is an absolute
/// statement and one tolerance judges every sketch at every size.
///
/// This is the only matrix a rank or a null space is ever asked of, and it is why: a raw row
/// is in its residual's units, a squared distance's gradient is `2d` next to a unit normal's
/// `1`, and a threshold relative to the largest singular value then belongs to whichever row
/// is largest — which may be a dimension in another figure entirely.  A relative tolerance is
/// not on offer here; the methods take an absolute one.  Only `System` builds one.
pub struct Conditioned {
    m: Mat,
}

impl Conditioned {
    pub fn rows(&self) -> usize {
        self.m.rows
    }

    pub fn cols(&self) -> usize {
        self.m.cols
    }

    /// The given rows, in the given order.
    pub fn select_rows(&self, rows: &[usize]) -> Conditioned {
        Conditioned { m: self.m.select_rows(rows) }
    }

    /// The given rows, over the given columns, each in the given order.
    pub fn select(&self, rows: &[usize], cols: &[usize]) -> Conditioned {
        Conditioned { m: self.m.select_rows(rows).select_cols(cols) }
    }

    /// Rank and right null space (the motions) from one SVD.
    pub fn rank_and_nullspace(&self, tol: f64) -> RankNull {
        rank_and_nullspace_with(&self.m, Tol::Abs(tol))
    }

    /// Rank and left null space (the dependencies among rows) from one SVD.
    pub fn left_nullspace(&self, tol: f64) -> RankNull {
        rank_and_nullspace_with(&self.m.transpose(), Tol::Abs(tol))
    }

    /// Rank by pivoted QR of the transpose: `(rank, pivots)`, the first `rank` pivots indexing
    /// a maximal independent set of rows.
    pub fn independent_rows(&self, tol: f64) -> (usize, Vec<i32>) {
        rrqr_with(&self.m.transpose(), Tol::Abs(tol))
    }

    pub fn rank_rrqr(&self, tol: f64) -> usize {
        rrqr_with(&self.m, Tol::Abs(tol)).0
    }

    /// The numbers, for handing across the ABI and for the witness's dependency coefficients.
    /// Not for a rank: that is the methods above, with the tolerance they insist on.
    #[doc(hidden)]
    pub fn as_mat(&self) -> &Mat {
        &self.m
    }
}

pub struct System {
    pub n_params: usize,
    pub free: Vec<i32>,
    pub n_free: usize,
    /// Each parameter's column: `>= 0` a free one, `-1` none (held), and `-2 - k` the `k`th
    /// derived parameter, whose Jacobian is folded into its bases' columns (`dcols`).
    pub col_of: Vec<i32>,
    /// A ring's turned copies' parameters (`Sketch::derived`): worked out from their bases
    /// wherever the free vector is written (`apply_z`, `full_x`).
    derived: Vec<crate::model::Derivation>,
    /// Per derived parameter, its free bases' columns with their weights: where one kernel output
    /// lands by the chain rule.
    dcols: Vec<Vec<(i64, f64)>>,
    pub n_res: usize,
    /// World length one unit of each free column is worth — `Param::scale`, gathered.  The
    /// solver's variables are `z = x * col_scale`, so a step of a given size means the same
    /// amount of motion whichever column it is in.  Without it a dimensionless unknown (a curve
    /// parameter, whose one unit is a whole span of curve) and a coordinate share one trust
    /// region and one minimum-norm objective, and the conditioning that follows is bad enough
    /// to stall a tangency that solves perfectly at a tenth the size.
    pub col_scale: Vec<f64>,
    /// False when every scale is 1 — the ordinary sketch, which then pays nothing for any of it.
    scaled: bool,
    pub extent: f64,
    /// Residual units for squared distances: `max(1, extent)²`.
    pub scale: f64,
    /// Residual units per row: `max(1, extent)^degree` for the row's kernel.  Kernels are not
    /// all written to the same power of length, so one system-wide scale judges half of them
    /// against a tolerance meant for the other half.
    ///
    /// **Every residual this system hands out is already divided by it**, and so is every row
    /// of the Jacobian — `residuals_into` and `compute_csr` are the two places a row is
    /// produced (`subset_residuals` and `subset_csr` for some of the rows), and each scales it
    /// there.  So the vector the solvers minimise is
    /// dimensionless: a degree-0 `angle` row (a bearing gap in radians, O(1)) sits beside a
    /// degree-2 `distance` row (a squared length, O(L²)) at equal weight.  Left raw, the
    /// dogleg's merit function, its ratio test and its Cauchy step all belonged to the length
    /// rows — a four-bar linkage with one angle stated turned its crank about a degree an
    /// iteration and ran out at a hundred, and the same figure at ten times the size did not
    /// move at all (issue #43).  The relative rule "solved" already used for the *test* is
    /// now the rule the *iteration* sees, which is the only way the two can agree.  The test has
    /// since moved to each row's own size (`row_size`, #492), which no far-out point stretches;
    /// the iteration keeps the extent, and is moved to the rows' own sizes only where the two
    /// disagree about a failed solve (`scale_rows`).
    pub row_scale: Vec<f64>,
    /// False when every `row_scale` is 1 — a drawing within a unit of the origin — which then
    /// pays nothing for the division.
    row_scaled: bool,
    /// Units of a row of the Jacobian: `max(1, extent)^(degree - 1)`, since the derivative of a
    /// degree-`d` residual with respect to a world length carries one power of length fewer.
    /// What `conditioned` divides a *raw* row by; over a row already over `row_scale`, that is
    /// a multiplication by `row_scale / jac_scale`, which is `max(1, extent)` for every row.
    jac_scale: Vec<f64>,
    /// What each parameter is to the size of the geometry a row reads (`Sizes`, #492).
    sizes: Sizes,
    /// Each row's own size where the system was compiled (`take_sizes`).
    pub(crate) compiled_size: Vec<f64>,
    /// **Each row's own size** (#492, `Sizes`): the extent of the geometry its constraint reads,
    /// the larger of where the system was compiled and where it was last judged (`size_rows`),
    /// between a unit and `max(1, extent)`.  What a row is *judged* at — "solved", the violated
    /// rows — where `row_scale` is what the iteration steps on.
    pub row_size: Vec<f64>,
    /// What a row's residual, over `row_scale`, is multiplied by to be over its own size's
    /// units: `row_scale / row_size^degree` — `(max(1, extent) / row_size)^degree`, 1 or more,
    /// where `row_scale` is the extent's.
    judged: Vec<f64>,
    /// One flag per residual row: rows that must be satisfied.
    pub hard: Vec<bool>,
    pub blocks: Vec<Block>,
    /// Constraint ids in block order (the order `constraint_errors` reports in).
    pub cids: Vec<u32>,
    /// The span of a spline each curve contact was compiled on — which control points its
    /// columns name.  Its constants are that span's knots, so a refresh reads them from here
    /// and not from a parameter that may since have moved to another span.  Empty for a sketch
    /// with no curves in it, which is the check every curve path is behind.
    spans: BTreeMap<u32, usize>,
    /// Whether a free contact's place is held to an arc's turn (#248): a bound beside the spans
    /// that `solve` brings a contact back within (`curve::clamp_contacts`).
    on_arcs: bool,
    pub csr_indptr: Vec<i32>,
    pub csr_indices: Vec<i32>,
    pub nnz: usize,
    x: Vec<f64>,
    jdata: Vec<f64>,
    ent_src: Vec<i32>,
    ent_slot: Vec<i32>,
    ent_w: Vec<f64>,
    csr_data: Vec<f64>,
    pub(crate) slot_of: BTreeMap<u32, (usize, usize)>,
    ata: Option<Ata>,
    /// The kernel of each block, by `Block::kid` — see `build_kernel`.
    kernels: Vec<Kernel>,
    /// Whether each is the interior's (`KernelKey::Interior`): a driven deflection's.
    interior: Vec<bool>,
    /// Each one's Jacobian at the columns that move alone, where it has one
    /// (`envelope::held::moved_jac`).
    moved_jac: Vec<Option<MovedJac>>,
    /// Whether each one's rows are what its numbers and constants say and nothing else: not one
    /// that keeps a surface, a mesh or a search between readings, which may start from what it
    /// kept.
    plain: Vec<bool>,
    /// Every start of a block's root search that came to no root (`System::start_key`), since the
    /// document solve began.
    pub(crate) rootless: std::collections::BTreeSet<Vec<u64>>,
    /// How many starts its blocks' root searches have minimised from, since then.
    pub searched: usize,
    /// Why the last attempt solved on this compile stopped short (`stop_at`), `Stop::Other`
    /// where it did not, or nothing asked.
    pub(crate) stop: Stop,
    /// Where the sketch stood when the document solve that failed with `stop` began (`solve`): a
    /// page that puts a failed solve's pose back diagnoses there, and reads `stop` rather than
    /// solving again (`diagnose::diagnose_with`).
    pub(crate) stopped_from: Option<Vec<f64>>,
    /// The block-triangular order of the hard rows, worked out the first time it is asked for
    /// (`block_order`) and kept for the life of the compile, whose topology it is a fact about.
    order: Option<Arc<BlockOrder>>,
    /// Each block's tearing at its unknowns, by the block's columns and the unknowns
    /// (`System::tearing`): a fact about the compile's topology, worked out once.
    pub(crate) tearings: BTreeMap<(Vec<usize>, Vec<usize>), Option<Arc<Tearing>>>,
    /// The slots whose constants `refresh_consts` reads, found against the sketch it was last
    /// given, where that held every one.
    const_slots: Option<Vec<ConstSlot>>,
}

/// A slot whose constants are read off the pose (`System::refresh_consts`): an instance of a
/// kernel block, and the constraint it reads them off — its place in the sketch and its id.
#[derive(Clone, Copy, Debug)]
struct ConstSlot {
    block: usize,
    instance: usize,
    index: usize,
    cid: u32,
}

/// One strongly connected block of a system's equations: rows that read one another round a
/// cycle and so are solved together, with the free columns matched to them.  Every other column
/// a row reads belongs to an earlier block (or to the over-determined part) and is held.
#[derive(Clone, Debug)]
pub struct SolveBlock {
    /// Residual rows of the full vector, ascending — every row of each instance below.
    pub rows: Vec<usize>,
    /// The free columns the rows are matched to, ascending: as many as there are rows.
    pub cols: Vec<usize>,
    /// The constraint instances producing the rows: (kernel block, instance in it), ascending.
    pub instances: Vec<(usize, usize)>,
}

/// A block torn at its unknowns (`System::tearing`): the statements whose rows are left over,
/// and the rest in its own block-triangular order.
#[derive(Debug)]
pub(crate) struct Tearing {
    pub outer: Vec<(usize, usize)>,
    pub inner: Vec<SolveBlock>,
}

/// The block-triangular order of a system's hard rows (`System::block_order`): the matched
/// square part of the Dulmage–Mendelsohn decomposition as strongly connected blocks in solve
/// order (`graph::blocks`), and the over- and under-determined parts beside them, which are in
/// no block — redundant rows have no columns of their own and free columns no rows, so neither
/// is solved block by block.  Rows are of the full residual vector; columns are free columns.
#[derive(Clone, Debug, Default)]
pub struct BlockOrder {
    pub blocks: Vec<SolveBlock>,
    /// How deep each block sits: 1 for one that reads no other (`graph::Blt::level`).
    pub level: Vec<usize>,
    pub over_rows: Vec<usize>,
    pub over_cols: Vec<usize>,
    /// The over part in a block-triangular order of its own (`graph::over_blocks`): each block's
    /// rows (of the full residual vector) and its free columns, ascending — as many rows as
    /// columns, or more.
    pub over_order: Vec<(Vec<usize>, Vec<usize>)>,
    pub under_rows: Vec<usize>,
    pub under_cols: Vec<usize>,
}

impl BlockOrder {
    /// The over part as a block (#850): its rows, read by none of the blocks' and reading only
    /// its columns, the instances making them — solved first, as a block of more rows than
    /// columns.  `None` where it has no row.
    pub fn over_block(&self, sys: &System) -> Option<SolveBlock> {
        if self.over_rows.is_empty() {
            return None;
        }
        let mut instances: Vec<(usize, usize)> =
            self.over_rows.iter().map(|&r| sys.instance_of(r)).collect();
        instances.sort_unstable();
        instances.dedup();
        Some(SolveBlock { rows: self.over_rows.clone(), cols: self.over_cols.clone(), instances })
    }

    /// The over part a block at a time (`over_order`), in its solve order: each block's rows and
    /// columns, and the instances those rows are of — a redundant statement's may fall in more
    /// than one.
    pub(crate) fn over_blocks(&self, sys: &System) -> Vec<SolveBlock> {
        self.over_order.iter().map(|(rows, cols)| {
            let mut instances: Vec<(usize, usize)> =
                rows.iter().map(|&r| sys.instance_of(r)).collect();
            instances.sort_unstable();
            instances.dedup();
            SolveBlock { rows: rows.clone(), cols: cols.clone(), instances }
        }).collect()
    }

    /// The longest chain of blocks, each reading the one before it.
    pub fn depth(&self) -> usize {
        self.level.iter().copied().max().unwrap_or(0)
    }
}

/// Columns' places in a list of them, looked up by search: a vector over every column of the
/// system, made for each of thousands of small selections, is quadratic in the system.
struct Local(Vec<(usize, usize)>);

impl Local {
    fn of(cols: &[usize]) -> Local {
        let mut v: Vec<(usize, usize)> = cols.iter().enumerate().map(|(k, &c)| (c, k)).collect();
        v.sort_unstable();
        Local(v)
    }

    fn get(&self, c: usize) -> Option<usize> {
        self.0.binary_search_by_key(&c, |e| e.0).ok().map(|k| self.0[k].1)
    }
}

/// The conditioned Jacobian as sparse rows (`System::conditioned_sparse`).
pub struct SparseConditioned {
    pub n_cols: usize,
    indptr: Vec<i32>,
    indices: Vec<i32>,
    data: Vec<f64>,
}

impl SparseConditioned {
    /// How many rows: the full residual vector's.
    pub fn n_rows(&self) -> usize {
        self.indptr.len() - 1
    }

    /// Row `r`'s entries, `(column, value)`.
    pub fn row(&self, r: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let (a, b) = (self.indptr[r] as usize, self.indptr[r + 1] as usize);
        self.indices[a..b].iter().zip(&self.data[a..b]).map(|(&c, &v)| (c as usize, v))
    }

    /// Row `r` against a whole column vector.
    pub fn row_dot(&self, r: usize, x: &[f64]) -> f64 {
        self.row(r).map(|(c, v)| v * x[c]).sum()
    }

    /// The given rows against the given columns, dense, in the given orders.
    pub fn dense(&self, rows: &[usize], cols: &[usize]) -> Mat {
        let local = Local::of(cols);
        let mut m = Mat::zeros(rows.len(), cols.len());
        for (i, &r) in rows.iter().enumerate() {
            for (c, v) in self.row(r) {
                if let Some(k) = local.get(c) {
                    m.data[i * cols.len() + k] = v;
                }
            }
        }
        m
    }

    /// The given rows over the given columns, still sparse: row `i` is `rows[i]`, column `k` is
    /// `cols[k]` (#851) — so what is read of a few rows of a large system is sized to them.
    pub fn select(&self, rows: &[usize], cols: &[usize]) -> SparseConditioned {
        let local = Local::of(cols);
        let mut j = SparseConditioned {
            n_cols: cols.len(),
            indptr: Vec::with_capacity(rows.len() + 1),
            indices: Vec::new(),
            data: Vec::new(),
        };
        j.indptr.push(0);
        for &r in rows {
            for (c, v) in self.row(r) {
                if let Some(k) = local.get(c) {
                    j.indices.push(k as i32);
                    j.data.push(v);
                }
            }
            j.indptr.push(j.indices.len() as i32);
        }
        j
    }

    /// Each of the given rows' columns among the given columns, by their place in `cols`: the
    /// structure of `rows` over `cols` alone.
    pub fn adjacency(&self, rows: &[usize], cols: &[usize]) -> Vec<Vec<usize>> {
        let local = Local::of(cols);
        rows.iter().map(|&r| {
            let mut a: Vec<usize> = self.row(r).filter_map(|(c, _)| local.get(c)).collect();
            a.sort_unstable();
            a.dedup();
            a
        }).collect()
    }

    /// The transpose: a row per column, a column per row.
    pub fn transpose(&self) -> SparseConditioned {
        let n_rows = self.n_rows();
        let mut indptr = vec![0i32; self.n_cols + 1];
        for &c in &self.indices {
            indptr[c as usize + 1] += 1;
        }
        for c in 0..self.n_cols {
            indptr[c + 1] += indptr[c];
        }
        let mut at = indptr.clone();
        let mut indices = vec![0i32; self.indices.len()];
        let mut data = vec![0.0; self.data.len()];
        for r in 0..n_rows {
            for (c, v) in self.row(r) {
                let p = at[c] as usize;
                indices[p] = r as i32;
                data[p] = v;
                at[c] += 1;
            }
        }
        SparseConditioned { n_cols: n_rows, indptr, indices, data }
    }
}

/// Some of a system's constraint instances, evaluated on their own over some of its columns
/// (`System::subset`): their residual rows, and a CSR Jacobian of those rows against the chosen
/// columns only, every other column read from `z` and held.  Each number is the one the whole
/// system's evaluation makes for that row and column, to the bit — the same kernels on the same
/// slices, the same summation order for a column a constraint names twice, and the same
/// `row_scale` and `col_scale` — so a block solved through it is solved in the whole system's
/// units, and a traced contact reads its constants at the address its memory is keyed by.
#[derive(Clone)]
pub struct Subset {
    /// (kernel block, first instance, count, first local row, first local kernel Jacobian output).
    runs: Vec<(usize, usize, usize, usize, usize)>,
    /// Residual rows of the full vector, in the order they are evaluated (ascending).
    pub rows: Vec<usize>,
    /// The free columns differentiated against, in local order.
    pub cols: Vec<usize>,
    /// Every free column its rows read, ascending: all of the whole free vector it is evaluated
    /// at that it needs written (`System::apply_cols`).
    reads: Vec<usize>,
    pub indptr: Vec<i32>,
    pub indices: Vec<i32>,
    /// The Jacobian's values over `indptr`/`indices`, as `System::subset_csr` last filled them.
    pub data: Vec<f64>,
    ent_src: Vec<i32>,
    ent_slot: Vec<i32>,
    ent_w: Vec<f64>,
    jdata: Vec<f64>,
    v: Vec<f64>,
    /// Which parameter of each run's instances is among `cols`, for a kernel that differentiates
    /// those alone (`System::moved_jac`); empty for a run of any other.
    moved: Vec<Vec<bool>>,
}

impl Subset {
    /// out (rows) <- J v (columns), from the values `System::subset_csr` last filled.
    pub(crate) fn j_mul(&self, v: &[f64], out: &mut [f64]) {
        csr_mul(&self.indptr, &self.indices, &self.data, v, out);
    }

    /// `out` <- the columns `lo..hi` of the Jacobian `System::subset_csr` last filled, dense and
    /// row-major (`rows × (hi − lo)`), every other entry zero.
    pub(crate) fn dense_into(&self, lo: usize, hi: usize, out: &mut [f64]) {
        let w = hi - lo;
        out.iter_mut().for_each(|v| *v = 0.0);
        for r in 0..self.rows.len() {
            for p in self.indptr[r]..self.indptr[r + 1] {
                let c = self.indices[p as usize] as usize;
                if (lo..hi).contains(&c) {
                    out[r * w + c - lo] = self.data[p as usize];
                }
            }
        }
    }

    /// out (columns) <- Jᵀ v (rows), likewise.
    pub(crate) fn jt_mul(&self, v: &[f64], out: &mut [f64]) {
        out.iter_mut().for_each(|x| *x = 0.0);
        for r in 0..self.rows.len() {
            for p in self.indptr[r]..self.indptr[r + 1] {
                out[self.indices[p as usize] as usize] += self.data[p as usize] * v[r];
            }
        }
    }
}

/* -- evaluation, shared by the whole system and a subset of it -------------------------------- */
// Each is one step both paths take, written once so a subset's numbers cannot drift from the
// whole system's: the same values gathered, the same entries in the same order, the same sums.

/// `v` <- the parameter values `gidx` names, in order: a kernel call's input.
fn gather(v: &mut Vec<f64>, x: &[f64], gidx: &[i32]) {
    v.clear();
    v.extend(gidx.iter().map(|&g| x[g as usize]));
}

/// Fill `count` instances' Jacobian outputs, from the start of `out`, with the kernel's constant
/// Jacobian where it has one — once, since nothing recomputes it.
fn fill_const_jac(kn: Kernel, count: usize, out: &mut [f64]) {
    if let Some(cj) = kn.const_jac {
        let sz = kn.n_res * kn.n_par;
        for i in 0..count {
            out[i * sz..(i + 1) * sz].copy_from_slice(cj);
        }
    }
}

/// Push the Jacobian entries of `count` instances of `kn` over the parameters `gidx`, their first
/// row `row0` and their first kernel output `src0`, as `(row * ncols + column, output, weight)`
/// in (instance, row, parameter) order; `col` pushes a parameter's columns with their weights —
/// none where it has none, one of weight 1 where it is free, a derived one's bases by the chain
/// rule.
fn jac_entries(
    es: &mut Vec<(i64, i32, f64)>,
    kn: Kernel,
    gidx: &[i32],
    count: usize,
    row0: usize,
    src0: usize,
    ncols: i64,
    mut col: impl FnMut(i32, &mut Vec<(i64, f64)>),
) {
    let mut cs = Vec::new();
    for i in 0..count {
        for t in 0..kn.n_res {
            for c in 0..kn.n_par {
                cs.clear();
                col(gidx[i * kn.n_par + c], &mut cs);
                let row = (row0 + i * kn.n_res + t) as i64;
                let src = (src0 + (i * kn.n_res + t) * kn.n_par + c) as i32;
                for &(col, w) in &cs {
                    es.push((row * ncols + col, src, w));
                }
            }
        }
    }
}

/// A CSR Jacobian's structure, and per entry the kernel output it reads and the value it adds to.
struct Csr {
    indptr: Vec<i32>,
    indices: Vec<i32>,
    ent_src: Vec<i32>,
    ent_slot: Vec<i32>,
    ent_w: Vec<f64>,
}

/// The structure of `n_rows` rows from `jac_entries`' list: sorted stably by position, so a
/// column a row names twice is one value, summed in the order its entries were listed.
fn csr_structure(mut es: Vec<(i64, i32, f64)>, n_rows: usize, ncols: i64) -> Csr {
    es.sort_by_key(|e| e.0);
    let mut indptr = vec![0i32; n_rows + 1];
    let mut indices: Vec<i32> = Vec::with_capacity(es.len());
    let (mut ent_src, mut ent_slot) = (Vec::with_capacity(es.len()), Vec::with_capacity(es.len()));
    let mut ent_w = Vec::with_capacity(es.len());
    for e in 0..es.len() {
        if e == 0 || es[e].0 != es[e - 1].0 {
            indices.push((es[e].0 % ncols) as i32);
            indptr[(es[e].0 / ncols) as usize + 1] = indices.len() as i32;
        }
        ent_src.push(es[e].1);
        ent_slot.push(indices.len() as i32 - 1);
        ent_w.push(es[e].2);
    }
    for i in 1..indptr.len() {
        if indptr[i] < indptr[i - 1] {
            indptr[i] = indptr[i - 1];
        }
    }
    Csr { indptr, indices, ent_src, ent_slot, ent_w }
}

/// out <- J v, J the CSR over `indptr`, `indices` and `data`.
pub(crate) fn csr_mul(indptr: &[i32], indices: &[i32], data: &[f64], v: &[f64], out: &mut [f64]) {
    for i in 0..indptr.len() - 1 {
        let mut s = 0.0;
        for p in indptr[i]..indptr[i + 1] {
            s += data[p as usize] * v[indices[p as usize] as usize];
        }
        out[i] = s;
    }
}

/// `data` <- every entry's kernel output, times its weight, summed into its value.  A weight is
/// 1 but where a derived parameter's output is folded into a base, and multiplying by 1 is exact,
/// so a sketch with no ring keeps every bit.
fn assemble(data: &mut [f64], jdata: &[f64], ent_src: &[i32], ent_slot: &[i32], ent_w: &[f64]) {
    for v in data.iter_mut() {
        *v = 0.0;
    }
    for e in 0..ent_src.len() {
        data[ent_slot[e] as usize] += ent_w[e] * jdata[ent_src[e] as usize];
    }
}

/// Push parameter `p`'s columns with their weights: its own where it is free, a derived one's
/// bases', none where it is held.
fn fold(col_of: &[i32], dcols: &[Vec<(i64, f64)>], p: i32, cs: &mut Vec<(i64, f64)>) {
    match col_of[p as usize] {
        c if c >= 0 => cs.push((c as i64, 1.0)),
        -1 => {}
        c => cs.extend_from_slice(&dcols[(-2 - c) as usize]),
    }
}

/// `x` <- every derived parameter worked out from its bases.
fn settle(x: &mut [f64], derived: &[crate::model::Derivation]) {
    for d in derived {
        x[d.param as usize] = d.value(x);
    }
}

/// Each CSR value over its row's units and its column's scale — `row_scale` and `col_scale` of
/// a row and a column of the CSR's own.
fn to_units(
    data: &mut [f64],
    indptr: &[i32],
    indices: &[i32],
    row_scale: impl Fn(usize) -> f64,
    col_scale: impl Fn(usize) -> f64,
) {
    for r in 0..indptr.len() - 1 {
        let inv = 1.0 / row_scale(r);
        for p in indptr[r]..indptr[r + 1] {
            let p = p as usize;
            data[p] *= inv / col_scale(indices[p] as usize);
        }
    }
}

/// The kernel a key names (`Constraint::kernel_key`): a static one, or one built from the
/// sketch.
///
/// A curve family's kernel is not in `KERNELS` because there is no fixed number of them, and its
/// width is the family's rather than the type's — as a spline length's is its control-point
/// count's.  Building them here — once per key, at compile time, like everything else about a
/// block — is what lets two different curves have different column counts while each block
/// keeps a fixed one.
pub fn build_kernel(sk: &Sketch, key: KernelKey) -> Kernel {
    use crate::constraints::FamilyKernel;
    match key {
        KernelKey::Static(id) => kernels::KERNELS[id],
        KernelKey::Family { def, fk } => {
            let d = &sk.curve_defs[def];
            let n_theta = d.vars.len().saturating_sub(1 + d.values.len());
            let (n_const, body, formed) = match &d.body {
                crate::model::CurveBody::Exprs { x, y } => {
                    (3 + x.flat.len() + y.flat.len() + d.values.len(), kernels::FORMULA, true)
                }
                crate::model::CurveBody::Trace(l) | crate::model::CurveBody::Followed(Some(l)) => {
                    (3 + d.values.len() + l.flat.len() + l.n_q(), kernels::TRACE, l.without_form().is_none())
                }
                crate::model::CurveBody::Envelope(g) => {
                    (2 + d.values.len() + g.flat.len(), kernels::ENVELOPE, true)
                }
                crate::model::CurveBody::Extremal(x) => (x.n_const(), kernels::EXTREMAL, true),
                crate::model::CurveBody::Developed(x) => (x.n_const, kernels::DEVELOPED, true),
                crate::model::CurveBody::Followed(None) => {
                    unreachable!("nothing is held to a followed curve not lowered \
                                  (`constraints::validate`)")
                }
            };
            match (FamilyKernel::ALL[fk as usize], body) {
                (FamilyKernel::Contact, kernels::FORMULA) => kernels::curve_kernel(n_theta, n_const),
                (FamilyKernel::Contact, _) => kernels::point_on_body_kernel(n_theta, n_const, body),
                (FamilyKernel::Tangent, _) => kernels::curve_tangent_kernel(n_theta, n_const, body),
                (FamilyKernel::Curvature, _) => {
                    kernels::curve_curvature_kernel(n_theta, n_const, body, formed)
                }
                (FamilyKernel::Extrusion, _) => kernels::extrusion_kernel(n_theta, n_const, body),
            }
        }
        KernelKey::Dual(inner) => kernels::dual_kernel(inner),
        KernelKey::SplineLength { n, free } => kernels::spline_length_kernel(n, free),
        KernelKey::Stationary(cid) => crate::variational::kernel(sk, cid),
        KernelKey::Least(cid) => crate::least::kernel(sk, cid),
        KernelKey::Envelope { fk, n_par, n_const } => {
            crate::envelope::held::kernel(crate::envelope::held::Contact::ALL[fk as usize], n_par, n_const)
        }
        KernelKey::Meshing { contact, n_par, n_const } => {
            let c = crate::envelope::meshing::Contact::ALL[contact as usize];
            crate::envelope::meshing::kernel(c, n_par, n_const)
        }
        KernelKey::Regular { n_par, n_const } => crate::envelope::regular::kernel(n_par, n_const),
        KernelKey::Traced { contact, n_par, n_const } => {
            crate::traced::kernel(crate::traced::Contact::ALL[contact as usize], n_par, n_const)
        }
        KernelKey::Rate { word, form, n_par, n_const } => {
            use crate::contact_rate::{Form, Word};
            crate::contact_rate::kernel(Word::ALL[word as usize], Form::ALL[form as usize], n_par,
                                        n_const)
        }
        KernelKey::Motion { reading, n_par, n_const } => {
            crate::envelope::screw::kernel(crate::envelope::screw::Reading::ALL[reading as usize], n_par, n_const)
        }
        KernelKey::Interior { n_par, n_const } => crate::interior::kernel(n_par, n_const),
    }
}

/// **A row is judged at its own size** (#492): the size of the geometry each row reads, read off
/// what each parameter is to it — a coordinate of a point, a radius, or neither.
///
/// One extent for every row is stretched by one far-out point: a point seeded a kilometre out
/// makes the drawing's extent 1e6 mm, and a contact on a 20 mm circle — a squared length,
/// accepted at `1e-6 · extent²` — then reads as holding a millimetre off it, a belt of two equal
/// circles held to meet reads as solved, and its claim as a theorem.  So a row is judged over
/// its own size's units instead: the longest side of the box round the points it reads (the
/// coordinates of them it reads) or its largest radius, at least a tenth of how far those points
/// and any other number it reads stand off their origin (`OFF_ORIGIN`: what rounding leaves of a
/// row is in proportion to that, not to its size) and a unit (the floor `max(1, extent)` has
/// always had), and at most `max(1, extent)`, so a row is never judged more loosely than the
/// extent judged it.  A row reading no point and no radius — an axis's, a plane's, an angle's
/// alone — is judged at the extent as before.  The size is read where the system was compiled
/// and where the row is judged, and the larger taken (`System::size_rows`).
///
/// **A point far out of the rest a row reads is left out of its size** (`FAR_OUT`): `x` on a
/// run, `(x − s) × (e − s)`, is a kilometre times the run's 120 mm, and over a kilometre squared
/// a run tilted 20 mm off `x` reads as 2e-9.  Its size is the run's.  A row reading two points
/// and nothing else (a distance) has no rest to be far out of.
///
/// The iteration still steps on `row_scale` (but see `System::scale_rows`): this is the measure
/// of the answer, not the path to it.  A trace block's inner rows are judged the same way
/// (`locus::newton`: over the magnitude of what they read).
pub struct Sizes {
    /// Per parameter: the point it is a coordinate of and along which axis (`0..3`), `RADIUS`,
    /// or `NO_SIZE`.
    part: Vec<(u32, u8)>,
}

/// `Sizes::part` of a parameter no size is read off.
const NO_SIZE: u8 = u8::MAX;

/// `Sizes::part` of a radius; 0, 1 and 2 are a point's coordinates.
const RADIUS: u8 = 3;

/// How many times the size of the rest of what a row reads a point must stand outside it to be
/// left out of the row's size (`Sizes`).
pub const FAR_OUT: f64 = 100.0;

/// How many times its size the points a row reads may stand off their frame's origin (`Sizes`):
/// a number is known to its last bit, so a row of degree `d` over points `m` off the origin
/// carries `ε·m^d` of rounding whatever its size, and judged at less than `m / OFF_ORIGIN` that
/// is more than `ε · OFF_ORIGIN^d`, 2e-14 at degree 2 — under the 1e-12 the fixtures are solved
/// to (`fixtures::read::accurate`), with room.
pub const OFF_ORIGIN: f64 = 10.0;

impl Sizes {
    pub fn of(sk: &Sketch) -> Sizes {
        let mut part = vec![(0, NO_SIZE); sk.params.len()];
        for (i, p) in sk.points.iter().enumerate() {
            part[p.x as usize] = (i as u32, 0);
            part[p.y as usize] = (i as u32, 1);
            if let Some(z) = p.z {
                part[z as usize] = (i as u32, 2);
            }
        }
        for r in sk.circles.iter().map(|c| c.radius).chain(sk.arcs.iter().map(|a| a.radius)) {
            part[r as usize] = (0, RADIUS);
        }
        Sizes { part }
    }

    /// The size of what `params` read where the parameters stand at `x`, between a unit and
    /// `max(1, extent)`: the longest side of the box round the points they read, a point far out
    /// of the rest left out, or their largest radius, and a tenth of the largest number they read
    /// (`OFF_ORIGIN`); `max(1, extent)` where they read no point and no radius.
    pub fn size(&self, x: &[f64], params: impl Iterator<Item = usize>, extent: f64) -> f64 {
        let whole = extent.max(1.0);
        // each point read, by the coordinates of it read (NaN where one is not)
        let mut points: Vec<(u32, [f64; 3])> = Vec::new();
        let mut radius = 0.0f64;
        // the largest number read that is no point's coordinate and no radius: an axis's place,
        // a plane's, a contact's — rounding is in proportion to it as to a coordinate
        let mut other = 0.0f64;
        let mut read = false;
        for p in params {
            let (i, k) = self.part.get(p).copied().unwrap_or((0, NO_SIZE));
            if k == NO_SIZE {
                other = other.max(x.get(p).map_or(0.0, |v| v.abs()));
                continue;
            }
            read = true;
            let v = x[p];
            if k == RADIUS {
                radius = radius.max(v.abs());
                continue;
            }
            let at = match points.iter().position(|q| q.0 == i) {
                Some(at) => at,
                None => {
                    points.push((i, [f64::NAN; 3]));
                    points.len() - 1
                }
            };
            points[at].1[k as usize] = v;
        }
        if !read {
            return whole;
        }
        // the size of the points read but `skip`, and their box
        let side = |skip: Option<usize>| {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            let mut far = 0.0f64;
            for (j, (_, c)) in points.iter().enumerate() {
                if Some(j) == skip {
                    continue;
                }
                for a in 0..3 {
                    if !c[a].is_nan() {
                        (lo[a], hi[a]) = (lo[a].min(c[a]), hi[a].max(c[a]));
                        far = far.max(c[a].abs());
                    }
                }
            }
            let side =
                (0..3).filter(|&a| hi[a] >= lo[a]).map(|a| hi[a] - lo[a]).fold(0.0, f64::max);
            (side.max(radius).max(far / OFF_ORIGIN), lo, hi)
        };
        let mut l = side(None).0;
        // the point standing farthest outside the box of the rest, where the rest has a size
        if points.len() >= 2 {
            let outside = |j: usize| {
                let (rest, lo, hi) = side(Some(j));
                let c = points[j].1;
                let out = (0..3).filter(|&a| !c[a].is_nan() && hi[a] >= lo[a])
                    .map(|a| (lo[a] - c[a]).max(c[a] - hi[a]))
                    .fold(0.0, f64::max);
                (out, rest)
            };
            let far = (0..points.len()).map(outside)
                .fold((0.0f64, 0.0f64), |m, o| if o.0 > m.0 { o } else { m });
            if far.1 > 0.0 && far.0 > FAR_OUT * far.1.max(1.0) {
                l = far.1;
            }
        }
        let l = l.max(other / OFF_ORIGIN);
        // NaN fails both comparisons: a size that cannot be read is the whole drawing's
        if l <= whole {
            l.max(1.0)
        } else {
            whole
        }
    }
}

impl System {
    pub fn new(sk: &Sketch) -> System {
        // A remembered pose is addressed by where its contact's constants live, and this is the
        // one moment those move: the blocks about to be built may take the memory a dropped
        // system's did, and a pose read back through a reused address would be another curve's.
        // Forgetting here is exact — nothing earlier is worth carrying past a recompile anyway.
        // Copied out first: a `forget` reads its own cache, never this list.
        for forget in FORGET.with(|f| f.borrow().clone()) {
            forget();
        }
        let n = sk.params.len();
        let free = sk.free_indices();
        let n_free = free.len();
        let mut col_of = vec![-1i32; n];
        for (i, &p) in free.iter().enumerate() {
            col_of[p as usize] = i as i32;
        }
        let derived = sk.derived();
        let mut dcols = Vec::with_capacity(derived.len());
        for (k, d) in derived.iter().enumerate() {
            col_of[d.param as usize] = -2 - k as i32;
            dcols.push(
                d.terms.iter()
                    .filter(|&&(b, _)| col_of[b as usize] >= 0)
                    .map(|&(b, w)| (col_of[b as usize] as i64, w))
                    .collect::<Vec<_>>(),
            );
        }
        // A contact parameter's scale is read off the thing it runs along here rather than off
        // the Param, so it is a fact about this compile and cannot be stale — and once per
        // entity, not once per contact, since the arc-length walk is the expensive part.  Either
        // family: an ellipse resized since its contact was added would otherwise keep the scale
        // the seed recorded, which is the stall the scaling exists to prevent.
        let mut speed: BTreeMap<EntRef, f64> = BTreeMap::new();
        let mut scale_of: BTreeMap<u32, f64> = BTreeMap::new();
        let mut on_arcs = false;
        for c in &sk.constraints {
            if let Some((e, t)) = c.place() {
                on_arcs |= e.kind == EntKind::Arc && !sk.params[t as usize].fixed;
                let v = *speed
                    .entry(e)
                    .or_insert_with(|| crate::constraints::contact_speed(sk, e));
                scale_of.insert(t, v);
            }
        }
        let col_scale: Vec<f64> = free
            .iter()
            .map(|&p| {
                let s = scale_of.get(&(p as u32)).copied().unwrap_or(sk.params[p as usize].scale);
                if s.is_finite() && s > 0.0 {
                    s
                } else {
                    1.0
                }
            })
            .collect();
        let scaled = col_scale.iter().any(|&s| s != 1.0);
        let extent = sk.extent();
        let scale = extent.max(1.0).dpowi(2);

        // group by kernel id, then sketch order — deterministic.  A claim is no equation and no
        // system carries one, which is the whole of what keeps a claim from moving the geometry:
        // the diagnosis judges it by stacking its rows onto a compiled system (`conditioned_with`)
        // rather than by compiling a system that has them.
        let spans = crate::curve::contact_spans(sk);
        let rows = sk.rows_by();
        let mut by_kernel: BTreeMap<KernelKey, Vec<usize>> = BTreeMap::new();
        for (i, c) in sk.constraints.iter().enumerate() {
            // a constraint with no rows here compiles none: an energy's are carried once, by the
            // constraint leading its group (#121), an axis's foot only where it is placed (#87)
            // — nor a claim or a bound, which state no row at all (§9.6, §9.7)
            if !c.states_rows() || rows(c) == 0 {
                continue;
            }
            by_kernel.entry(c.kernel_key(sk)).or_default().push(i);
        }
        // the axes' feet in the order the drawing first says where each is, so the rows of one
        // document stand in one order however it was built or read
        for feet in by_kernel.values_mut()
            .filter(|l| sk.constraints[l[0]].kind == crate::constraints::CKind::AxisFoot)
        {
            let mut first = vec![usize::MAX; sk.axes.len()];
            for (i, c) in sk.constraints.iter().enumerate() {
                for r in c.axes_placed_by() {
                    first[r] = first[r].min(i);
                }
            }
            feet.sort_by_key(|&i| first[sk.constraints[i].args[0].ent().i()]);
        }
        let table: Vec<Kernel> = by_kernel.keys().map(|&k| build_kernel(sk, k)).collect();
        let interior = by_kernel.keys().map(|k| matches!(k, KernelKey::Interior { .. })).collect();
        let plain = by_kernel.keys().map(|k| !matches!(k, KernelKey::Interior { .. }
            | KernelKey::Regular { .. } | KernelKey::Traced { .. } | KernelKey::Stationary(_)
            | KernelKey::Rate { .. })).collect();
        let moved_jac = by_kernel.keys().map(|k| match *k {
            KernelKey::Envelope { fk, .. } => Some(held::moved_jac(held::Contact::ALL[fk as usize])),
            _ => None,
        }).collect();

        let mut blocks: Vec<Block> = Vec::new();
        let mut slot_of = BTreeMap::new();
        let mut cids: Vec<u32> = Vec::new();
        let mut hard: Vec<bool> = Vec::new();
        let mut row0 = 0usize;
        let mut joff = 0usize;
        for (kid, idxs) in by_kernel.values().enumerate() {
            let kn = table[kid];
            let nb = idxs.len();
            let mut gidx = Vec::with_capacity(nb * kn.n_par);
            let mut consts = Vec::with_capacity(nb * kn.n_const);
            let mut bcids = Vec::with_capacity(nb);
            for (i, &ci) in idxs.iter().enumerate() {
                let c = &sk.constraints[ci];
                // one span for the block: the columns it names and the knots it carries
                let span = spans.get(&c.id).copied();
                let ps = c.params_on(sk, span);
                debug_assert_eq!(ps.len(), kn.n_par, "{:?} params", c.kind);
                // an intrinsic row over held unknowns only — the unit row of an axis whose
                // direction a `fix` holds outright (`std.x`) — is a fact about the numbers held,
                // true by construction and no equation the drawing answers for.  Counted, it
                // would stand in the ledger as an equation over the rank.  Not hard, so no count
                // or rank sees it.  A statement over held numbers stays one: it may be wrong.
                let held = c.is_intrinsic() && ps.iter().all(|&p| col_of[p as usize] < 0);
                for p in ps {
                    gidx.push(p as i32);
                }
                if kn.n_const > 0 {
                    consts.extend(c.consts_on(sk, span));
                }
                bcids.push(c.id);
                slot_of.insert(c.id, (blocks.len(), i));
                cids.push(c.id);
                for _ in 0..kn.n_res {
                    hard.push(!c.soft && !held);
                }
            }
            blocks.push(Block { kid, count: nb, row0, gidx, consts, cids: bcids, jac_off: joff });
            row0 += nb * kn.n_res;
            joff += nb * kn.n_res * kn.n_par;
        }
        let n_res = row0;

        let mut jdata = vec![0.0; joff.max(1)];
        for b in &blocks {
            fill_const_jac(table[b.kid], b.count, &mut jdata[b.jac_off..]);
        }

        // Jacobian structure: entry (block, i, res, par) -> (row, col), duplicates merged
        let ncols = n_free.max(1) as i64;
        let mut es: Vec<(i64, i32, f64)> = Vec::with_capacity(joff);
        for b in &blocks {
            let col = |p: i32, cs: &mut Vec<(i64, f64)>| fold(&col_of, &dcols, p, cs);
            jac_entries(&mut es, table[b.kid], &b.gidx, b.count, b.row0, b.jac_off, ncols, col);
        }
        let Csr { indptr: csr_indptr, indices: csr_indices, ent_src, ent_slot, ent_w } =
            csr_structure(es, n_res, ncols);
        let nnz = csr_indices.len();

        let mut row_scale = vec![1.0; n_res];
        let mut jac_scale = vec![1.0; n_res];
        for b in &blocks {
            let kn = table[b.kid];
            let sc = extent.max(1.0).dpowi(kn.degree as i32);
            let jsc = extent.max(1.0).dpowi(kn.degree as i32 - 1);
            for r in b.row0..b.row0 + b.count * kn.n_res {
                row_scale[r] = sc;
                jac_scale[r] = jsc;
            }
        }
        let row_scaled = row_scale.iter().any(|&s| s != 1.0);

        let mut sys = System {
            n_params: n,
            free,
            n_free,
            col_of,
            derived,
            dcols,
            n_res,
            col_scale,
            scaled,
            extent,
            scale,
            row_scale,
            row_scaled,
            jac_scale,
            sizes: Sizes::of(sk),
            // each row's own size and what it is judged over, read by `take_sizes` below
            compiled_size: vec![0.0; n_res],
            row_size: vec![0.0; n_res],
            judged: vec![0.0; n_res],
            hard,
            blocks,
            cids,
            spans,
            on_arcs,
            csr_indptr,
            csr_indices,
            nnz,
            x: sk.get_x(),
            jdata,
            ent_src,
            ent_slot,
            ent_w,
            csr_data: vec![0.0; nnz.max(1)],
            slot_of,
            ata: None,
            kernels: table,
            interior,
            moved_jac,
            plain,
            rootless: Default::default(),
            searched: 0,
            stop: Stop::Other,
            stopped_from: None,
            order: None,
            tearings: BTreeMap::new(),
            const_slots: None,
        };
        sys.take_sizes();
        sys
    }

    /// Each row's own size read where the system stands (`x`), kept as where it was compiled
    /// (`compiled_size`), and judged at (`size_rows`).
    pub(crate) fn take_sizes(&mut self) {
        self.compiled_size.fill(0.0);
        self.size_rows();
        self.compiled_size.copy_from_slice(&self.row_size);
    }

    /// Each row's own size read where the system stands (`x`) — or where it was compiled, where
    /// that is larger — and what its residual is multiplied by to be judged over it (`row_size`,
    /// `judged`, #492): called wherever a row is judged, after the residuals that put `x` there.
    /// The larger of the two: a drawing seeded in a heap, or one that shrinks as it solves — two
    /// points seeded 60 apart and held 0.43 apart — is never judged at a size its iteration,
    /// stepping over the extent it was compiled at, could not see.
    pub(crate) fn size_rows(&mut self) {
        for b in &self.blocks {
            let kn = self.kernels[b.kid];
            for i in 0..b.count {
                let ps = b.gidx[i * kn.n_par..(i + 1) * kn.n_par].iter().map(|&p| p as usize);
                let r0 = b.row0 + i * kn.n_res;
                let l = self.sizes.size(&self.x, ps, self.extent).max(self.compiled_size[r0]);
                for r in r0..r0 + kn.n_res {
                    self.row_size[r] = l;
                    self.judged[r] = judged(self.row_scale[r], l, kn.degree);
                }
            }
        }
    }

    /// Every row over its own size's units for the iteration as well (`own`, #492), or over the
    /// drawing's extent as compiled: what a document solve the extent reads as converged and its
    /// rows' own sizes do not is solved on in (`solve::System::at_own_sizes`).  A point far out
    /// stretches the extent, and the trust region then stops on a residual that reads as nothing
    /// at that size — a gradient of `1e-16 / extent`, a contact on a 20 mm circle a micrometre
    /// off — without ever having seen the rows it left unsolved.  `jac_scale` is the extent's
    /// either way, so a rank is judged as at any compile.
    pub(crate) fn scale_rows(&mut self, own: bool) {
        let whole = self.extent.max(1.0);
        for b in &self.blocks {
            let degree = self.kernels[b.kid].degree as i32;
            for r in b.row0..b.row0 + b.count * self.kernels[b.kid].n_res {
                self.row_scale[r] = if own { self.row_size[r] } else { whole }.dpowi(degree);
                self.judged[r] = judged(self.row_scale[r], self.row_size[r], degree as u32);
            }
        }
        self.row_scaled = self.row_scale.iter().any(|&s| s != 1.0);
    }

    /// The span of a spline each curve contact was compiled on — which control points its
    /// columns name.  Empty for a sketch with no curves in it, which is the check every curve
    /// path is behind.
    pub fn spans(&self) -> &BTreeMap<u32, usize> {
        &self.spans
    }

    /// Whether a free contact's place is held to an arc's turn (#248).
    pub fn on_arcs(&self) -> bool {
        self.on_arcs
    }

    // -- constants -----------------------------------------------------------

    /// Push a constraint's (mutated) constants into the compiled plan — a moving drag target or
    /// an edited dimension.  Topology is unchanged, so no recompile.
    pub fn update_consts(&mut self, sk: &Sketch, cid: u32) {
        let Some(&(b, i)) = self.slot_of.get(&cid) else { return };
        let kn = self.kernels[self.blocks[b].kid];
        if kn.n_const == 0 {
            return;
        }
        if self.spans.contains_key(&cid) {
            return; // a curve contact's constants are invariant for this system — see below
        }
        let Some(c) = sk.constraint(cid) else { return };
        let vals = c.consts_on(sk, None);
        self.blocks[b].consts[i * kn.n_const..(i + 1) * kn.n_const].copy_from_slice(&vals);
    }

    /// Re-read every constraint's constants (after arbitrary dimension edits).  Curve contacts
    /// are skipped: see below.
    ///
    /// One pass over the sketch's constraints, not a `Sketch::constraint` lookup per slot: that
    /// is a linear scan, so looking each one up would make refreshing quadratic in the
    /// constraint count — and this runs on every plan solve and at every drag start.
    ///
    /// Which constraint of `sk` each slot reads is found once and kept (`const_slots`), each
    /// checked by its id before it is read and all found again where one has moved: a block pass
    /// reads the constants again at every block, thousands of times a solve.
    pub fn refresh_consts(&mut self, sk: &Sketch) {
        let fits = |slots: &[ConstSlot]| {
            slots.iter().all(|s| sk.constraints.get(s.index).is_some_and(|c| c.id == s.cid))
        };
        let kept = self.const_slots.take().filter(|slots| fits(slots));
        let (slots, whole) = match kept {
            Some(slots) => (slots, true),
            None => self.const_slots_of(sk),
        };
        for s in &slots {
            let b = &mut self.blocks[s.block];
            let n = self.kernels[b.kid].n_const;
            let v = sk.constraints[s.index].consts_on(sk, None);
            b.consts[s.instance * n..(s.instance + 1) * n].copy_from_slice(&v);
        }
        // kept only where the sketch holds every slot's constraint: one it lacks is read again
        // the moment it has it
        self.const_slots = whole.then_some(slots);
    }

    /// Every slot whose constants `refresh_consts` reads, in its order, with the constraint of
    /// `sk` it reads them off; and whether `sk` holds the constraint of every slot.
    fn const_slots_of(&self, sk: &Sketch) -> (Vec<ConstSlot>, bool) {
        let by_id: BTreeMap<u32, usize> =
            sk.constraints.iter().enumerate().map(|(k, c)| (c.id, k)).collect();
        let mut slots = Vec::new();
        let mut whole = true;
        for (block, b) in self.blocks.iter().enumerate() {
            if self.kernels[b.kid].n_const == 0 {
                continue;
            }
            for (instance, &cid) in b.cids.iter().enumerate() {
                // a curve contact's constants are its compiled span's knots — document data no
                // solve moves, and the span is pinned for this system's life, so there is nothing
                // here that could have changed
                if self.spans.contains_key(&cid) {
                    continue;
                }
                match by_id.get(&cid) {
                    Some(&index) => slots.push(ConstSlot { block, instance, index, cid }),
                    None => whole = false,
                }
            }
        }
        (slots, whole)
    }

    /// First residual row of a constraint — `None` for one this plan was not compiled from.
    pub fn row_of(&self, cid: u32) -> Option<usize> {
        let &(b, i) = self.slot_of.get(&cid)?;
        Some(self.blocks[b].row0 + i * self.kernels[self.blocks[b].kid].n_res)
    }

    // -- what a reading over intervals asks (`diagnose::certified`) ------------

    /// The drawing's equations, each a block and an instance of it: the hard ones.
    pub(crate) fn instances(&self) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        for (b, block) in self.blocks.iter().enumerate() {
            let n_res = self.kernels[block.kid].n_res;
            let hard = |i: &usize| self.hard[block.row0 + i * n_res];
            out.extend((0..block.count).filter(hard).map(|i| (b, i)));
        }
        out
    }

    /// The kernel of block `b`.
    pub(crate) fn kernel_of(&self, b: usize) -> Kernel {
        self.kernels[self.blocks[b].kid]
    }

    /// The parameters instance `i` of block `b` reads.
    pub(crate) fn params_of(&self, b: usize, i: usize) -> &[i32] {
        let n = self.kernel_of(b).n_par;
        &self.blocks[b].gidx[i * n..(i + 1) * n]
    }

    /// Parameter `p`'s free columns with their weights (`fold`).
    pub(crate) fn columns_of(&self, p: usize) -> Vec<(usize, f64)> {
        let mut cs = Vec::new();
        fold(&self.col_of, &self.dcols, p as i32, &mut cs);
        cs.into_iter().map(|(c, w)| (c as usize, w)).collect()
    }

    /// The parameters worked out from others.
    pub(crate) fn derived(&self) -> &[crate::model::Derivation] {
        &self.derived
    }

    // -- evaluation ----------------------------------------------------------

    /// Free values of the current sketch geometry, in the solver's scaled units (also refreshes
    /// our copy of x).
    pub fn z0(&mut self, sk: &Sketch) -> Vec<f64> {
        self.x = sk.get_x();
        if !self.scaled {
            return self.free.iter().map(|&i| self.x[i as usize]).collect();
        }
        self.free
            .iter()
            .enumerate()
            .map(|(i, &p)| self.x[p as usize] * self.col_scale[i])
            .collect()
    }

    pub fn full_x(&self, z: &[f64]) -> Vec<f64> {
        let mut x = self.x.clone();
        for (i, &p) in self.free.iter().enumerate() {
            x[p as usize] = if self.scaled { z[i] / self.col_scale[i] } else { z[i] };
        }
        settle(&mut x, &self.derived);
        x
    }

    fn apply_z(&mut self, z: &[f64]) {
        for (i, &p) in self.free.iter().enumerate() {
            self.x[p as usize] = if self.scaled { z[i] / self.col_scale[i] } else { z[i] };
        }
        settle(&mut self.x, &self.derived);
    }

    /// `apply_z` for the columns `cols` alone: what a subset reads, written as the whole vector
    /// would write it.  Every parameter its rows read is held, free in `cols`, or derived from
    /// bases in `cols` (`fold`), so it reads what it would after `apply_z`, to the bit; the
    /// rest of `x` is left as it was, and nothing but a subset's own evaluation reads it before
    /// the next `apply_z` (#459: a boundary's 4 rows no longer write a document's every column).
    fn apply_cols(&mut self, z: &[f64], cols: &[usize]) {
        for &i in cols {
            let p = self.free[i] as usize;
            self.x[p] = if self.scaled { z[i] / self.col_scale[i] } else { z[i] };
        }
        settle(&mut self.x, &self.derived);
    }

    pub fn residuals_into(&mut self, z: &[f64], r: &mut [f64]) {
        self.apply_z(z);
        let mut v: Vec<f64> = Vec::new();
        for b in &self.blocks {
            let kn = self.kernels[b.kid];
            gather(&mut v, &self.x, &b.gidx[..b.count * kn.n_par]);
            let rows = b.count * kn.n_res;
            (kn.res)(b.count, &v, &b.consts, &mut r[b.row0..b.row0 + rows]);
        }
        // each row in its own units — see `row_scale`
        if self.row_scaled {
            for i in 0..self.n_res {
                r[i] /= self.row_scale[i];
            }
        }
    }

    pub fn residuals(&mut self, z: &[f64]) -> Vec<f64> {
        let mut r = vec![0.0; self.n_res];
        self.residuals_into(z, &mut r);
        r
    }

    fn jac_blocks(&mut self, z: &[f64]) {
        self.apply_z(z);
        let mut v: Vec<f64> = Vec::new();
        for b in &self.blocks {
            let kn = self.kernels[b.kid];
            if kn.const_jac.is_some() {
                continue;
            }
            let gidx = &b.gidx[..b.count * kn.n_par];
            gather(&mut v, &self.x, gidx);
            let sz = b.count * kn.n_res * kn.n_par;
            let j = &mut self.jdata[b.jac_off..b.jac_off + sz];
            match self.moved_jac[b.kid] {
                Some(jac) => {
                    let moved: Vec<bool> =
                        gidx.iter().map(|&p| self.col_of[p as usize] != -1).collect();
                    jac(b.count, &v, &b.consts, &moved, j);
                }
                None => (kn.jac)(b.count, &v, &b.consts, j),
            }
        }
    }

    /// Refill the Jacobian's CSR values at z (the structure never changes).
    pub fn compute_csr(&mut self, z: &[f64]) -> &[f64] {
        self.jac_blocks(z);
        assemble(&mut self.csr_data, &self.jdata, &self.ent_src, &self.ent_slot, &self.ent_w);
        // dr/dz = (dr/dx) / col_scale: the same chain rule that turned x into z above — and the
        // row over its own units, as `residuals_into` hands the residual out
        if self.scaled || self.row_scaled {
            let (rs, cs) = (&self.row_scale, &self.col_scale);
            to_units(&mut self.csr_data, &self.csr_indptr, &self.csr_indices, |r| rs[r], |c| cs[c]);
        }
        &self.csr_data
    }

    /// The raw `dr/dz` — what the solvers step on and what a finite-difference check has to see.
    /// Its rows are in the residuals' own units and not comparable with each other: a rank or
    /// a null space is asked of `conditioned`, never of this.
    pub fn jacobian_dense(&mut self, z: &[f64]) -> Mat {
        let rows: Vec<usize> = (0..self.n_res).collect();
        self.scatter(z, &rows)
    }

    /// The chosen rows of the CSR Jacobian, filled into a dense matrix: what `conditioned_of`
    /// divides each row's units out of, which is the whole of what `Conditioned` is.
    fn scatter(&mut self, z: &[f64], rows: &[usize]) -> Mat {
        let mut m = Mat::zeros(rows.len(), self.n_free);
        if self.n_free == 0 || rows.is_empty() {
            return m;
        }
        self.compute_csr(z);
        for (i, &r) in rows.iter().enumerate() {
            for p in self.csr_indptr[r]..self.csr_indptr[r + 1] {
                m.data[i * self.n_free + self.csr_indices[p as usize] as usize] =
                    self.csr_data[p as usize];
            }
        }
        m
    }

    /// max |r| over hard rows at z, each over its own size's units (`row_size`).  This is
    /// `max_relative_residual` under its older name; both are kept because the ABI publishes
    /// both.
    pub fn max_hard_residual(&mut self, z: &[f64]) -> f64 {
        let r = self.residuals(z);
        self.size_rows();
        let mut mx = 0.0f64;
        for i in 0..self.n_res {
            if self.hard[i] {
                if r[i].is_nan() {
                    return f64::NAN; // NaN is not "no error": it must not read as converged
                }
                let a = self.judged(i, r[i]);
                if a > mx {
                    mx = a;
                }
            }
        }
        mx
    }

    /// Whether `z` is a stationary point of ½‖r‖² over the hard rows: `‖Jᵀr‖∞` within
    /// `STATIONARY_TOL` of `‖J‖∞ · ‖r‖∞`, which is the largest one entry of the gradient could
    /// be, so the ratio is dimensionless and the same statement at every size.
    ///
    /// A pose that is not a solution means one of two things, and only this question tells
    /// them apart.  At a stationary point the solver could go no further: the residual left
    /// is what the constraints *cannot* agree on, and the diagnosis may call it a conflict and
    /// look for the minimal set behind it.  Anywhere else the solver simply stopped — out of
    /// iterations, a collapsed trust region — and the unsatisfied rows are a fact about the
    /// solve, not about the geometry: a diagnosis that read them as a conflict named three
    /// innocent statements on a consistent four-bar linkage and invited the user to delete one
    /// (issue #43).  A NaN anywhere is not stationary either; nothing is known there.
    pub fn stationary(&mut self, z: &[f64]) -> bool {
        let r = self.residuals(z);
        self.compute_csr(z);
        let mut g = vec![0.0; self.n_free];
        let (mut jmax, mut rmax) = (0.0f64, 0.0f64);
        for row in 0..self.n_res {
            if !self.hard[row] {
                continue;
            }
            if r[row].is_nan() {
                return false;
            }
            rmax = rmax.max(r[row].abs());
            for p in self.csr_indptr[row]..self.csr_indptr[row + 1] {
                let p = p as usize;
                let v = self.csr_data[p];
                if v.is_nan() {
                    return false;
                }
                jmax = jmax.max(v.abs());
                g[self.csr_indices[p] as usize] += v * r[row];
            }
        }
        let gmax = g.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        gmax <= STATIONARY_TOL * jmax * rmax
    }

    /// max |residual| / (that row's units) over the hard rows — dimensionless, so one threshold
    /// judges every kernel.  This is what "solved" means.  A row's units are its kernel's power
    /// of its *own* size (`row_size`, #492), not of the drawing's extent, which one far-out
    /// point stretches: the residual handed out over `row_scale` is multiplied back by
    /// `judged`.  `locus::newton` states the same rule in miniature for a trace block's inner
    /// rows; an edit to what counts toward a row's units has a twin there.
    pub fn max_relative_residual(&mut self, z: &[f64]) -> f64 {
        self.max_hard_residual(z)
    }

    /// Row `row`'s residual `r`, as this system hands it out (over `row_scale`), over the units
    /// of the row's own size instead (`row_size`): what "solved" judges.  NaN stays NaN.
    pub fn judged(&self, row: usize, r: f64) -> f64 {
        r.abs() * self.judged[row]
    }

    /// How many numbers one evaluation reads, its rows' unknowns and constants: what it costs, a
    /// row on a traced curve reading the whole of its mechanism.
    pub fn reads(&self) -> usize {
        self.blocks.iter().map(|b| b.gidx.len() + b.consts.len()).sum()
    }

    /// max |residual| per constraint, in block order (`self.cids`), each in its own units.
    /// How many constraints this plan was compiled from — the length `constraint_errors`
    /// reports, which is the sketch's count only until the sketch is edited.
    pub fn n_constraints(&self) -> usize {
        self.cids.len()
    }

    pub fn constraint_errors(&mut self, z: &[f64]) -> Vec<f64> {
        let r = self.residuals(z);
        self.size_rows();
        let mut out = Vec::with_capacity(self.cids.len());
        for b in &self.blocks {
            let kn = self.kernels[b.kid];
            for i in 0..b.count {
                let mut mx = 0.0f64;
                for t in 0..kn.n_res {
                    let row = b.row0 + i * kn.n_res + t;
                    let v = self.judged(row, r[row]);
                    if v.is_nan() {
                        mx = f64::NAN;
                        break;
                    }
                    if v.abs() > mx {
                        mx = v.abs();
                    }
                }
                out.push(mx);
            }
        }
        out
    }

    /// Whether row `row` is a driven deflection's (`CKind::Deflection`): the interior's kernel
    /// (`KernelKey::Interior`), an analysis's output, and the one row `reach` reads.
    fn drives(&self, row: usize) -> bool {
        self.interior[self.blocks[self.instance_of(row).0].kid]
    }

    /// `f` of row `row`'s instance read at `z`: the system, the parameters the row reads, their
    /// values (`gather`, as `residuals_into` reads them) and its constants.
    fn with_instance<T>(&mut self, z: &[f64], row: usize,
                        f: impl FnOnce(&System, &[i32], &[f64], &[f64]) -> T) -> T {
        self.apply_z(z);
        let (b, i) = self.instance_of(row);
        let (block, kn) = (&self.blocks[b], self.kernels[self.blocks[b].kid]);
        let gidx = &block.gidx[i * kn.n_par..(i + 1) * kn.n_par];
        let mut v = Vec::new();
        gather(&mut v, &self.x, gidx);
        f(self, gidx, &v, &block.consts[i * kn.n_const..(i + 1) * kn.n_const])
    }

    /// **Whether hard row `row` is out of reach at `z`** (#510 P7): a driven deflection's verdict
    /// (`interior::reach_of`) over the parameters it reads that the solve moves — a free column,
    /// or one worked out from free ones — each moved across the drawing's extent in its own units
    /// (`Param::scale`), with its value there.  `None` for any other row, and for one that cannot
    /// be read there.
    fn reach(&mut self, sk: &Sketch, z: &[f64], row: usize) -> Option<(Reach, f64)> {
        if !self.drives(row) {
            return None;
        }
        self.with_instance(z, row, |sys, gidx, v, k| {
            let extent = sys.extent.max(1.0);
            let free: Vec<bool> = gidx.iter().map(|&g| sys.col_of[g as usize] != -1).collect();
            let scale: Vec<f64> = gidx.iter().map(|&g| match sk.params[g as usize].scale {
                s if s > 0.0 => extent / s,
                _ => extent,
            }).collect();
            crate::interior::reach_of(v, k, &free, &scale)
        })
    }

    /// **Why a failed solve stopped at `z`** (#510 P7, S2), read once, the residuals evaluated
    /// once: of the driven deflections that do not hold there (over their own size, past `tol`),
    /// - every one out of reach of what drives it (`reach`: nothing it reads moves it toward
    ///   what it states, so no solve from here meets it) — `Stop::OutOfReach`.  Any other row that
    ///   does not hold is left to be what the pull toward the requirement made it: a hole's radius
    ///   driven toward nothing reads its own circle's row over a size that went with it;
    /// - else, in a drawing holding meshes (`Sketch::meshed`), one that cannot be read there, or a
    ///   step on along its rate — its own Newton step, no longer than `EDGE` of the drawing's
    ///   extent, or that step back, since on a mesh about to fold the rate may point either way —
    ///   where the mesh it was compiled with folds: `Stop::Folded`, each read with where it was
    ///   read to (`Reach::Edge`).  Every retry reads that mesh and stops there again; meshed where
    ///   the solve stopped (`solve::System::remeshed`), it may read on;
    /// - else `Stop::Other`: the failure is the solve's or a conflict's.
    pub fn stop_at(&mut self, sk: &Sketch, z: &[f64], tol: f64) -> Stop {
        if !self.interior.iter().any(|i| *i) {
            return Stop::Other;
        }
        let r = self.residuals(z);
        self.size_rows();
        // a NaN is no holding row
        let failing: Vec<usize> = (0..self.n_res)
            .filter(|&row| self.hard[row] && self.drives(row) && !(self.judged(row, r[row]) <= tol))
            .collect();
        if failing.is_empty() {
            return Stop::Other;
        }
        let cid = |sys: &System, row: usize| {
            let (b, i) = sys.instance_of(row);
            sys.blocks[b].cids[i]
        };
        let read: Vec<Option<(Reach, f64)>> = failing.iter().map(|&row| self.reach(sk, z, row))
            .collect();
        let out: Option<Vec<(u32, Reach)>> = failing.iter().zip(&read).map(|(&row, r)| match r {
            Some((v @ (Reach::Held | Reach::Extreme { .. }), _)) => Some((cid(self, row), *v)),
            _ => None,
        }).collect();
        if let Some(out) = out {
            return Stop::OutOfReach(out);
        }
        if sk.meshed.is_empty() {
            return Stop::Other;
        }
        if failing.iter().any(|&row| r[row].is_nan()) {
            return Stop::Folded(Vec::new());
        }
        self.compute_csr(z);
        let reach = EDGE * self.extent.max(1.0);
        let mut edges = Vec::new();
        for (row, read) in failing.into_iter().zip(read) {
            let span = self.csr_indptr[row] as usize..self.csr_indptr[row + 1] as usize;
            let g = self.csr_data[span.clone()].iter().map(|g| g * g).sum::<f64>().sqrt();
            if !(g > 0.0 && g.is_finite()) {
                continue;
            }
            // the row's own Newton step, −r g / |g|², no longer than `reach`, and back
            let length = (r[row].abs() / g).min(reach);
            let folds = [1.0, -1.0].into_iter().any(|way| {
                let mut on = z.to_vec();
                for p in span.clone() {
                    on[self.csr_indices[p] as usize] -=
                        way * r[row].signum() * self.csr_data[p] / g * length;
                }
                self.with_instance(&on, row, |_, _, v, k| crate::interior::reading(v, k).is_none())
            });
            // where it was read to
            if let (true, Some((_, value))) = (folds, read) {
                edges.push((cid(self, row), Reach::Edge { value }));
            }
        }
        if edges.is_empty() { Stop::Other } else { Stop::Folded(edges) }
    }

    /// Numerical rank of the Jacobian at z — the workhorse of Stage 2/4 diagnosis.  `tol` is
    /// absolute and dimensionless (`RANK_TOL` is the one the diagnosis uses).
    pub fn rank(&mut self, z: &[f64], tol: f64, hard_only: bool) -> usize {
        if self.n_free == 0 || self.n_res == 0 {
            return 0;
        }
        let rows: Vec<usize> = if hard_only { self.hard_rows() } else { (0..self.n_res).collect() };
        self.condition(z, &rows).rank_rrqr(tol)
    }

    /// The hard rows of the Jacobian at z with their units divided out — see `Conditioned`.
    /// Rows are in `structure()`'s order, so its `row_c[i]` names row `i` here.
    pub fn conditioned(&mut self, z: &[f64]) -> Conditioned {
        let rows = self.hard_rows();
        self.condition(z, &rows)
    }

    /// `conditioned`, with the rows of constraints this system was *not* compiled from stacked
    /// underneath, and the owning constraint id per row.  Its one caller is the diagnosis judging
    /// a `claim` (§9.7): a claim has no rows precisely because it is never solved for, so asking
    /// whether it adds rank means asking about this matrix plus its rows.
    ///
    /// It is asked *here* rather than by compiling a second `System` over the claims, for two
    /// reasons the compile would get wrong.  The row's units and the column mapping are written
    /// down once, in `scatter` and `col_of`, and a caller assembling rows itself would be a
    /// second copy of both.  And a compile calls `locus::forget`, which is what makes an
    /// address-keyed pose sound — so a second system built beside a live one throws that one's
    /// remembered trace poses away and every contact re-walks its march from the home.  On
    /// `peaucellier`, a traced document that ends on a claim, that cost 834 µs a diagnosis
    /// against 45 µs for the whole of the rest of it.
    ///
    /// `extra` may own no `Param` and bind no free variable — which is exactly what a claim may
    /// not do either (`CKind::claimable`, `expr::write_value`), so its columns are its entities'
    /// and `kind.kernel()` is safe to ask.
    pub(crate) fn conditioned_with(
        &mut self,
        sk: &Sketch,
        z: &[f64],
        extra: &[&Constraint],
    ) -> (Conditioned, Vec<u32>) {
        self.conditioned_over(sk, z, extra, &[])
    }

    /// `conditioned_with`, with a column appended for each parameter of `cols` — numbers this
    /// system holds, which `extra` reads as unknowns of its own: a claim's witnesses (#460),
    /// held by the drawing and solved for by the claim's rows alone.  Column `n_free + k` is
    /// `cols[k]` (sorted), in the units a coordinate's column is; this system's rows read none
    /// of them.
    pub(crate) fn conditioned_over(
        &mut self,
        sk: &Sketch,
        z: &[f64],
        extra: &[&Constraint],
        cols: &[u32],
    ) -> (Conditioned, Vec<u32>) {
        let base = self.conditioned(z);
        let (_, mut row_c) = self.structure();
        if extra.is_empty() || self.n_free + cols.len() == 0 {
            return (base, row_c);
        }
        let n_cols = self.n_free + cols.len();
        let n_extra: usize = extra.iter().map(|c| c.rows_in(sk)).sum();
        let mut m = Mat::zeros(base.rows() + n_extra, n_cols);
        for r in 0..base.rows() {
            m.data[r * n_cols..r * n_cols + self.n_free]
                .copy_from_slice(&base.as_mat().data[r * self.n_free..(r + 1) * self.n_free]);
        }
        let mut r = base.rows();
        for c in extra {
            let ps = c.params(sk);
            let v = c.local_values(sk);
            let j = c.jacobian(sk, &v);
            let kn = c.kernel_in(sk);
            let inv = 1.0 / self.extent.max(1.0).dpowi(kn.degree as i32 - 1);
            let mut cs = Vec::new();
            for t in 0..kn.n_res {
                for (k, &p) in ps.iter().enumerate() {
                    cs.clear();
                    fold(&self.col_of, &self.dcols, p as i32, &mut cs);
                    if let Ok(w) = cols.binary_search(&p) {
                        cs.push(((self.n_free + w) as i64, 1.0));
                    }
                    for &(col, w) in &cs {
                        m.data[r * n_cols + col as usize] += w * j[t * kn.n_par + k] * inv;
                    }
                }
                row_c.push(c.id);
                r += 1;
            }
        }
        (Conditioned { m }, row_c)
    }

    /// `conditioned`'s numbers as sparse rows, never made dense: what the diagnosis reads a
    /// system past the dense limit by, part by part (`diagnose::parts`, #88).  Rows are of the
    /// full residual vector, columns free columns; only the entries not zero here are kept.
    pub fn conditioned_sparse(&mut self, z: &[f64]) -> SparseConditioned {
        let mut j = SparseConditioned {
            n_cols: self.n_free,
            indptr: vec![0; self.n_res + 1],
            indices: Vec::new(),
            data: Vec::new(),
        };
        if self.n_free == 0 || self.n_res == 0 {
            return j;
        }
        self.compute_csr(z);
        // an entry zero where the Jacobian is taken is none (#858): a unit row's against a
        // component of its direction that is zero there, which a reading by its structure would
        // pair the row with
        for r in 0..self.n_res {
            let inv = self.conditioning(r);
            for p in self.csr_indptr[r] as usize..self.csr_indptr[r + 1] as usize {
                let v = self.csr_data[p] * inv;
                if v != 0.0 {
                    j.indices.push(self.csr_indices[p]);
                    j.data.push(v);
                }
            }
            j.indptr[r + 1] = j.indices.len() as i32;
        }
        j
    }

    /// What a CSR row is multiplied by to be conditioned: it is already over `row_scale`, and
    /// conditioning wants it over `jac_scale`.
    fn conditioning(&self, r: usize) -> f64 {
        self.row_scale[r] / self.jac_scale[r]
    }

    /// A matrix whose row `k` is row `rows[k]` of this system, differentiated against any
    /// columns in the solver's units (`z`), with each row's units divided out (`jac_scale`): this
    /// system's own rows (`condition`).
    pub(crate) fn conditioned_of(&self, rows: &[usize], mut j: Mat) -> Conditioned {
        for (k, &r) in rows.iter().enumerate() {
            let inv = self.conditioning(r);
            j.data[k * j.cols..(k + 1) * j.cols].iter_mut().for_each(|v| *v *= inv);
        }
        Conditioned { m: j }
    }

    fn condition(&mut self, z: &[f64], rows: &[usize]) -> Conditioned {
        let m = self.scatter(z, rows);
        self.conditioned_of(rows, m)
    }

    /// Structural Jacobian as a bipartite graph: `adj[row]` = sorted free columns with a
    /// structural nonzero, plus row → owning constraint id.  The public surface for diagnosis and
    /// decomposition, derived from the compiled blocks so it stays in step with what the solver
    /// actually evaluates.  Soft rows (drag targets) are never part of it.
    pub fn structure(&self) -> (Vec<Vec<usize>>, Vec<u32>) {
        let mut adj = Vec::new();
        let mut row_c = Vec::new();
        for b in &self.blocks {
            let kn = self.kernels[b.kid];
            for i in 0..b.count {
                let cid = b.cids[i];
                // a soft constraint has no hard rows; `hard` is per row, so consult row0
                if !self.hard[b.row0 + i * kn.n_res] {
                    continue;
                }
                let mut cols: Vec<usize> = Vec::with_capacity(kn.n_par);
                let mut cs = Vec::new();
                for t in 0..kn.n_par {
                    cs.clear();
                    fold(&self.col_of, &self.dcols, b.gidx[i * kn.n_par + t], &mut cs);
                    cols.extend(cs.iter().map(|&(c, _)| c as usize));
                }
                cols.sort_unstable();
                cols.dedup();
                for _ in 0..kn.n_res {
                    adj.push(cols.clone());
                    row_c.push(cid);
                }
            }
        }
        (adj, row_c)
    }

    /// Rows of the full residual vector that are hard, in order.
    pub fn hard_rows(&self) -> Vec<usize> {
        (0..self.n_res).filter(|&i| self.hard[i]).collect()
    }

    /// The constraint instance a residual row belongs to: (kernel block, instance in it).
    pub fn instance_of(&self, row: usize) -> (usize, usize) {
        let b = self.blocks.partition_point(|b| b.row0 <= row) - 1;
        (b, (row - self.blocks[b].row0) / self.kernels[self.blocks[b].kid].n_res)
    }

    /// The block-triangular order of the hard rows — see `BlockOrder`.  Worked out once per
    /// compile: `structure()`, `graph::dulmage_mendelsohn`, then `graph::blocks` over the
    /// matched square part.  A constraint's rows name the same columns, so they always fall in
    /// one block (each reads the columns the others are matched to).
    pub fn block_order(&mut self) -> Arc<BlockOrder> {
        if let Some(o) = &self.order {
            return o.clone();
        }
        let (adj, _) = self.structure();
        let hard = self.hard_rows();
        let dm = crate::graph::dulmage_mendelsohn(&adj, self.n_free);
        let blt = crate::graph::blocks(&adj, &dm);
        let mut order = BlockOrder { level: blt.level, ..BlockOrder::default() };
        for rows in &blt.rows {
            let mut cols: Vec<usize> = rows.iter().map(|&r| dm.mate_row[r] as usize).collect();
            cols.sort_unstable();
            let mut instances: Vec<(usize, usize)> =
                rows.iter().map(|&r| self.instance_of(hard[r])).collect();
            instances.dedup();
            let full = self.rows_of(&instances);
            debug_assert_eq!(full, rows.iter().map(|&r| hard[r]).collect::<Vec<_>>());
            order.blocks.push(SolveBlock { rows: full, cols, instances });
        }
        order.over_rows = dm.over_rows.iter().map(|&r| hard[r]).collect();
        order.over_order = crate::graph::over_blocks(&adj, &dm).rows.iter().map(|rows| {
            let mut cols: Vec<usize> =
                rows.iter().filter(|&&r| dm.mate_row[r] >= 0).map(|&r| dm.mate_row[r] as usize).collect();
            cols.sort_unstable();
            (rows.iter().map(|&r| hard[r]).collect(), cols)
        }).collect();
        order.under_rows = dm.under_rows.iter().map(|&r| hard[r]).collect();
        order.over_cols = dm.over_cols;
        order.under_cols = dm.under_cols;
        let order = Arc::new(order);
        self.order = Some(order.clone());
        order
    }

    /// Every residual row of the given instances, in order.
    pub(crate) fn rows_of(&self, instances: &[(usize, usize)]) -> Vec<usize> {
        let mut rows = Vec::new();
        for &(b, i) in instances {
            let n_res = self.kernels[self.blocks[b].kid].n_res;
            let r0 = self.blocks[b].row0 + i * n_res;
            rows.extend(r0..r0 + n_res);
        }
        rows
    }

    /// The seam a block is solved through: `instances` (kernel block, instance) evaluated on
    /// their own, differentiated against `cols` (free columns) only — see `Subset`.
    pub fn subset(&self, instances: &[(usize, usize)], cols: &[usize]) -> Subset {
        let mut inst = instances.to_vec();
        inst.sort_unstable();
        inst.dedup();
        // each column's place in `cols`, by search: a vector over every free column, made for
        // each of a document's thousands of boundaries, is quadratic in the document
        let mut local: Vec<(usize, i32)> =
            cols.iter().enumerate().map(|(k, &c)| (c, k as i32)).collect();
        local.sort_unstable();
        let local_of =
            |c: usize| local.binary_search_by_key(&c, |e| e.0).map_or(-1, |k| local[k].1);
        let mut reads: Vec<usize> = Vec::new();
        // contiguous instances of one kernel block are one call, as the whole system's are
        let mut runs: Vec<(usize, usize, usize, usize, usize)> = Vec::new();
        let (mut out, mut joff) = (0usize, 0usize);
        for &(b, i) in &inst {
            let kn = self.kernels[self.blocks[b].kid];
            match runs.last_mut() {
                Some(run) if run.0 == b && run.1 + run.2 == i => run.2 += 1,
                _ => runs.push((b, i, 1, out, joff)),
            }
            out += kn.n_res;
            joff += kn.n_res * kn.n_par;
        }
        let rows = self.rows_of(&inst);
        // entries in the whole system's order — (instance, row, parameter) — so a column named
        // twice sums in the same order, merged as `new` merges them
        let ncols = cols.len().max(1) as i64;
        let mut es: Vec<(i64, i32, f64)> = Vec::with_capacity(joff);
        let mut jdata = vec![0.0; joff];
        let mut moved = Vec::new();
        for &(b, i0, count, out0, joff0) in &runs {
            let blk = &self.blocks[b];
            let kn = self.kernels[blk.kid];
            let gidx = &blk.gidx[i0 * kn.n_par..(i0 + count) * kn.n_par];
            let col = |p: i32, cs: &mut Vec<(i64, f64)>| {
                fold(&self.col_of, &self.dcols, p, cs);
                reads.extend(cs.iter().map(|&(c, _)| c as usize));
                cs.retain_mut(|(c, _)| {
                    *c = local_of(*c as usize) as i64;
                    *c >= 0
                });
            };
            jac_entries(&mut es, kn, gidx, count, out0, joff0, ncols, col);
            fill_const_jac(kn, count, &mut jdata[joff0..]);
            moved.push(match self.moved_jac[blk.kid] {
                None => Vec::new(),
                Some(_) => gidx.iter().map(|&p| {
                    let mut cs = Vec::new();
                    fold(&self.col_of, &self.dcols, p, &mut cs);
                    cs.iter().any(|&(c, _)| local_of(c as usize) >= 0)
                }).collect(),
            });
        }
        reads.sort_unstable();
        reads.dedup();
        let Csr { indptr, indices, ent_src, ent_slot, ent_w } = csr_structure(es, rows.len(), ncols);
        let data = vec![0.0; indices.len()];
        Subset { runs, rows, cols: cols.to_vec(), reads, indptr, indices, data, ent_src, ent_slot,
            ent_w, moved,
            jdata, v: Vec::new() }
    }

    /// The subset's residuals at `z` (the whole free vector), one per `s.rows`, each over its
    /// row's units exactly as `residuals_into` hands it out.
    pub fn subset_residuals(&mut self, s: &mut Subset, z: &[f64], out: &mut [f64]) {
        self.apply_cols(z, &s.reads);
        for &(b, i0, count, out0, _) in &s.runs {
            let blk = &self.blocks[b];
            let kn = self.kernels[blk.kid];
            gather(&mut s.v, &self.x, &blk.gidx[i0 * kn.n_par..(i0 + count) * kn.n_par]);
            let k = &blk.consts[i0 * kn.n_const..(i0 + count) * kn.n_const];
            (kn.res)(count, &s.v, k, &mut out[out0..out0 + count * kn.n_res]);
        }
        if self.row_scaled {
            for (k, &r) in s.rows.iter().enumerate() {
                out[k] /= self.row_scale[r];
            }
        }
    }

    /// **What a minimisation of the subset from `start` (its own columns) depends on, to the bit**:
    /// every number its rows read, the columns it does not own as `z` has them, their constants,
    /// their kernels, the units of its rows and columns, and the tolerances.  Two starts of one key
    /// come to the same place, so a start that came to no root is not tried again
    /// (`System::rootless`): a steered solve searches the same block once for each place it stands
    /// a point, from the same scattered starts.  `None` where a row reads more than its numbers
    /// (`System::plain`).
    pub(crate) fn start_key(&mut self, s: &mut Subset, z: &[f64], start: &[f64],
        opts: &crate::solve::SolveOpts) -> Option<Vec<u64>> {
        if !s.runs.iter().all(|&(b, ..)| self.plain[self.blocks[b].kid]) {
            return None;
        }
        let mut at = z.to_vec();
        for (&c, &v) in s.cols.iter().zip(start) {
            at[c] = v;
        }
        self.apply_cols(&at, &s.reads);
        let mut key = vec![opts.tol.to_bits(), opts.acceptance_tol.to_bits(),
                           opts.max_nfev as u64, opts.max_iter as u64, self.extent.to_bits()];
        key.extend(s.cols.iter().map(|&c| self.col_scale[c].to_bits()));
        key.extend(start.iter().map(|v| v.to_bits()));
        key.extend(s.rows.iter().map(|&r| self.row_scale[r].to_bits()));
        for &(b, i0, count, _, _) in &s.runs {
            let blk = &self.blocks[b];
            let kn = self.kernels[blk.kid];
            let gidx = &blk.gidx[i0 * kn.n_par..(i0 + count) * kn.n_par];
            gather(&mut s.v, &self.x, gidx);
            key.extend([kn.res as usize as u64, count as u64]);
            // which parameters, and what: two of one value now are not one column
            key.extend(gidx.iter().map(|&p| p as u64));
            key.extend(s.v.iter().map(|v| v.to_bits()));
            let k = &blk.consts[i0 * kn.n_const..(i0 + count) * kn.n_const];
            key.extend(k.iter().map(|v| v.to_bits()));
        }
        Some(key)
    }

    /// Fill `s.data`: the subset's Jacobian at `z` against its columns, each value the whole
    /// system's `compute_csr` makes for that row and column.
    pub fn subset_csr(&mut self, s: &mut Subset, z: &[f64]) {
        self.apply_cols(z, &s.reads);
        for (&(b, i0, count, _, joff0), moved) in s.runs.iter().zip(&s.moved) {
            let blk = &self.blocks[b];
            let kn = self.kernels[blk.kid];
            if kn.const_jac.is_some() {
                continue;
            }
            gather(&mut s.v, &self.x, &blk.gidx[i0 * kn.n_par..(i0 + count) * kn.n_par]);
            let k = &blk.consts[i0 * kn.n_const..(i0 + count) * kn.n_const];
            let sz = count * kn.n_res * kn.n_par;
            let j = &mut s.jdata[joff0..joff0 + sz];
            match self.moved_jac[blk.kid] {
                Some(jac) => jac(count, &s.v, k, moved, j),
                None => (kn.jac)(count, &s.v, k, j),
            }
        }
        assemble(&mut s.data, &s.jdata, &s.ent_src, &s.ent_slot, &s.ent_w);
        if self.scaled || self.row_scaled {
            let (rs, cs, rows, cols) = (&self.row_scale, &self.col_scale, &s.rows, &s.cols);
            to_units(&mut s.data, &s.indptr, &s.indices, |k| rs[rows[k]], |j| cs[cols[j]]);
        }
    }

    // -- linear algebra plumbing for the solvers -----------------------------

    pub(crate) fn ata_mut(&mut self) -> &mut Ata {
        if self.ata.is_none() {
            self.ata = Some(Ata::new(self.n_res, self.n_free, &self.csr_indptr, &self.csr_indices));
        }
        self.ata.as_mut().unwrap()
    }

    pub(crate) fn csr_values(&self) -> &[f64] {
        &self.csr_data
    }

    /// out (n) <- Jᵀ v (m), from the CSR values last computed.
    pub(crate) fn jt_mul_sparse(&self, v: &[f64], out: &mut [f64]) {
        for x in out.iter_mut() {
            *x = 0.0;
        }
        for i in 0..self.n_res {
            let vi = v[i];
            if vi == 0.0 {
                continue;
            }
            for p in self.csr_indptr[i]..self.csr_indptr[i + 1] {
                out[self.csr_indices[p as usize] as usize] += self.csr_data[p as usize] * vi;
            }
        }
    }

    /// out (m) <- J v (n), from the CSR values last computed.
    pub(crate) fn j_mul_sparse(&self, v: &[f64], out: &mut [f64]) {
        csr_mul(&self.csr_indptr, &self.csr_indices, &self.csr_data, v, out);
    }
}

/// What a row's residual over its `row_scale` is multiplied by to be over its own size `size` to
/// its kernel's power `degree` (#492): the one rule `size_rows` and `scale_rows` both keep.
fn judged(row_scale: f64, size: f64, degree: u32) -> f64 {
    row_scale / size.dpowi(degree as i32)
}
