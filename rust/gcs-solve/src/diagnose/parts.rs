//! **The numeric rank, part by part** (#88).  Past `NUMERIC_MAX` the whole Jacobian is too large
//! to factor after every edit, but its block-triangular order (`order`, of the entries the
//! Jacobian has where it is taken) cuts it into parts that are each small, ordered so a part's
//! rows read only its own columns and earlier parts': the over-determined part (its rows read
//! nothing else), the square blocks in the order the matching solves them, and the
//! under-determined part last — itself cut the same way (`graph::under_blocks`, #858): its free
//! columns, then its rows in square blocks over the columns matched to them.  Each part is
//! factored on its own, and what one part leaves free is carried into the parts after it.
//!
//! **The reading is exact, not a bound.**  A vector the whole Jacobian sends to zero is zero on
//! the first part's rows, so its piece there is in that part's null space; on each later part's
//! rows, the part's own piece makes up what the earlier ones put there.  So every such vector is
//! a combination of *candidates* — a part's null vector, its effect on each later part made up by
//! that part's minimum-norm solve — and only where a later part cannot make it up (rows it is
//! short of) does a combination fail.  Those few rows against the few candidates are one small
//! matrix; its null space is the whole's.  Summing the parts' ranks instead reads a later part
//! making up an earlier one's deficiency (two tangencies of one belt) as a freedom it is not.
//! Dependencies among rows are the same reading of the transpose, the parts taken backwards.

use crate::linalg::{null_by_qr, rrqr_with, svd, Mat, Svd, Tol};
use crate::system::{SparseConditioned, RANK_TOL};

/// One part: its rows (of the full residual vector) and its free columns.
pub(super) struct Part {
    pub rows: Vec<usize>,
    pub cols: Vec<usize>,
}

/// A part, factored: its rank, its null space (a vector per column of the part), and the SVD a
/// minimum-norm solve reads, where one is asked of it.
struct Factored {
    rank: usize,
    null: Vec<Vec<f64>>,
    svd: Option<Svd>,
}

impl Factored {
    /// `a` factored; `solves` says whether a minimum-norm solve will be asked of it, which needs
    /// the SVD with its left singular vectors.  A part asked only for its null space is read by
    /// a pivoted QR where one says enough — of full column rank, it has none; else its null space
    /// is in a QR of its transpose, where that says the rank plainly (`null_by_qr`) — a few times
    /// cheaper than the SVD.
    fn of(a: &Mat, solves: bool) -> Factored {
        // columns no row reads are free, each one (the SVD of no rows says nothing useful)
        if a.rows == 0 {
            let null = (0..a.cols).map(|k| (0..a.cols).map(|i| f64::from(i == k)).collect());
            return Factored { rank: 0, null: null.collect(), svd: None };
        }
        if !solves && a.cols <= a.rows && a.cols > 0 {
            let (rank, _) = rrqr_with(a, Tol::Abs(RANK_TOL));
            if rank == a.cols {
                return Factored { rank, null: Vec::new(), svd: None };
            }
        }
        if !solves {
            if let Some(n) = null_by_qr(a, Tol::Abs(RANK_TOL)) {
                let null = (0..n.cols).map(|k| n.col(k)).collect();
                return Factored { rank: a.cols - n.cols, null, svd: None };
            }
        }
        let d = svd(a, solves);
        // an SVD that did not converge says nothing: the matching's rank stands for the part
        if !d.converged {
            return Factored { rank: a.rows.min(a.cols), null: Vec::new(), svd: None };
        }
        let rank = d.s.iter().filter(|&&x| x > RANK_TOL).count();
        let null = (rank..d.vt.rows).map(|k| d.vt.row(k).to_vec()).collect();
        Factored { rank, null, svd: solves.then_some(d) }
    }

    /// `A⁺ b` for each `b`, over the singular values past the tolerance: what makes up `b` as
    /// well as the part can, and nothing along its null space.  `None` where the part was not
    /// factored to solve (its SVD did not converge).
    fn solve(&self, bs: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
        let d = self.svd.as_ref()?;
        let n = d.vt.cols;
        Some(bs.iter().map(|b| {
            let mut x = vec![0.0; n];
            for k in 0..self.rank {
                let coef = (0..b.len()).map(|i| d.u.at(i, k) * b[i]).sum::<f64>() / d.s[k];
                for (xj, vj) in x.iter_mut().zip(d.vt.row(k)) {
                    *xj += coef * vj;
                }
            }
            x
        }).collect())
    }
}

fn normalized(mut v: Vec<f64>) -> Vec<f64> {
    let n = crate::linalg::norm(&v);
    if n > 0.0 {
        v.iter_mut().for_each(|x| *x /= n);
    }
    v
}

/// **A part cut into the pieces its own structure falls into** (#851): its rows and columns by the
/// connected components of its rows over its own columns alone.  Over those the part's matrix is
/// block-diagonal, so each piece is a part of its own, in any order after the parts before it:
/// its rows read its own columns and earlier parts', never another piece's.  An under-determined
/// part is often many unrelated pieces — every plane a pass leaves turning — and factored whole
/// it is the cube of all of them.
fn pieces(j: &SparseConditioned, rows: &[usize], cols: &[usize]) -> Vec<(Vec<usize>, Vec<usize>)> {
    let comps = crate::graph::bipartite_components(&j.adjacency(rows, cols), cols.len());
    let mut out: Vec<(Vec<usize>, Vec<usize>)> = vec![(Vec::new(), Vec::new()); comps.count];
    for (k, &r) in rows.iter().enumerate() {
        out[comps.comp_row[k]].0.push(r);
    }
    for (k, &c) in cols.iter().enumerate() {
        out[comps.comp_col[k]].1.push(c);
    }
    out
}

/// The null space of `j`, over the parts in an order where each part's rows read only its own
/// columns and earlier parts', each read piece by piece (`pieces`): each vector `j.n_cols` long.
fn null_by_parts<'p>(
    j: &SparseConditioned,
    parts: impl Iterator<Item = (&'p [usize], &'p [usize])>,
) -> Vec<Vec<f64>> {
    let n = j.n_cols;
    let mut cands: Vec<Vec<f64>> = Vec::new();
    // rows a part could not make up exactly: where a combination of candidates may still fail
    let mut short: Vec<usize> = Vec::new();
    for (rows, cols) in parts {
        // a candidate born in one piece of a part is zero on every other piece's rows: only those
        // of earlier parts are made up
        let born = cands.len();
        for (rows, cols) in pieces(j, rows, cols) {
            let (rows, cols) = (&rows[..], &cols[..]);
            if cols.is_empty() {
                // rows that read none of their part's columns make nothing up
                short.extend(rows);
                continue;
            }
            // what each earlier candidate puts on this piece's rows, to be made up here
            let bs: Vec<Vec<f64>> = cands[..born].iter()
                .map(|v| rows.iter().map(|&r| -j.row_dot(r, v)).collect()).collect();
            let solves = bs.iter().any(|b| b.iter().any(|x| *x != 0.0));
            let f = Factored::of(&j.dense(rows, cols), solves);
            if solves {
                match f.solve(&bs) {
                    Some(xs) => {
                        for (v, x) in cands[..born].iter_mut().zip(xs) {
                            for (&c, y) in cols.iter().zip(x) {
                                v[c] = y;
                            }
                        }
                    }
                    None => short.extend(rows),
                }
            }
            if f.rank < rows.len() {
                short.extend(rows);
            }
            for nv in f.null {
                let mut v = vec![0.0; n];
                for (&c, y) in cols.iter().zip(nv) {
                    v[c] = y;
                }
                cands.push(normalized(v));
            }
        }
    }
    if short.is_empty() {
        return cands;
    }
    // the combinations every short row sends to zero: a candidate that puts nothing on any of
    // them is one already, and only the others are combined (#858) — a chain's candidates born
    // past its last short row, or in a piece no short row reads
    let (touch, kept): (Vec<_>, Vec<_>) = cands.into_iter()
        .map(|v| {
            let on: Vec<f64> = short.iter().map(|&r| j.row_dot(r, &v)).collect();
            (v, on)
        })
        .partition(|(_, on)| on.iter().any(|&x| x != 0.0));
    let kept = kept.into_iter().map(|(v, _)| v);
    if touch.is_empty() {
        return kept.collect();
    }
    kept.chain(combined(touch, short.len(), n)).collect()
}

/// The combinations of `touch` — each a candidate and what it puts on the short rows — that put
/// nothing on any of them.  **Cut into the pieces the candidates fall into over those rows**, as a
/// part is (`pieces`): candidates reaching no row in common are never combined, and a drawing of
/// many unrelated pieces each short of a row (every plane touching a cylinder where it stands
/// square to one of its rows) was one matrix of all of them, the cube of the drawing.
fn combined(touch: Vec<(Vec<f64>, Vec<f64>)>, short: usize, n: usize) -> Vec<Vec<f64>> {
    let reaches: Vec<Vec<usize>> = touch.iter()
        .map(|(_, on)| (0..short).filter(|&r| on[r] != 0.0).collect()).collect();
    let comps = crate::graph::bipartite_components(&reaches, short);
    let mut pieces: Vec<(Vec<usize>, Vec<usize>)> = vec![(Vec::new(), Vec::new()); comps.count];
    for k in 0..touch.len() {
        pieces[comps.comp_row[k]].0.push(k);
    }
    for r in 0..short {
        pieces[comps.comp_col[r]].1.push(r);
    }
    let mut out = Vec::new();
    for (vs, rows) in pieces.into_iter().filter(|(vs, _)| !vs.is_empty()) {
        let on: Vec<f64> = rows.iter().flat_map(|&r| vs.iter().map(move |&k| (k, r)))
            .map(|(k, r)| touch[k].1[r]).collect();
        let found = Factored::of(&Mat::from_vec(rows.len(), vs.len(), on), false).null;
        if found.is_empty() {
            continue;
        }
        let all: Vec<f64> = vs.iter().flat_map(|&k| &touch[k].0).copied().collect();
        let combos = Mat::from_vec(vs.len(), n, all);
        out.extend(found.iter().map(|c| normalized(combos.mul_t_vec(c))));
    }
    out
}

/// The whole Jacobian's null space over its free columns, part by part: each vector `n_cols` long.
pub(super) fn right_null(j: &SparseConditioned, parts: &[Part]) -> Vec<Vec<f64>> {
    null_by_parts(j, parts.iter().map(|p| (&p.rows[..], &p.cols[..])))
}

/// The whole Jacobian's left null space over the parts' rows: the null space of its transpose,
/// the parts taken backwards with rows and columns exchanged — each vector indexed by the full
/// residual vector's rows.
pub(super) fn left_null(j: &SparseConditioned, parts: &[Part]) -> Vec<Vec<f64>> {
    null_by_parts(&j.transpose(), parts.iter().rev().map(|p| (&p.cols[..], &p.rows[..])))
}

/// `right_null` and `left_null`, each a reading of the Jacobian alone, read side by side.
pub(super) fn null_spaces(j: &SparseConditioned, parts: &[Part]) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let read = [right_null, left_null];
    let mut spaces = crate::par::map(&read, |null| null(j, parts)).into_iter();
    (spaces.next().unwrap_or_default(), spaces.next().unwrap_or_default())
}

/// **The dependencies among the kept rows alone**, of those among all of them (`left`, each a unit
/// vector square to the others): the combinations of `left` that put nothing on a row `drop`
/// takes, so no row is factored again.  Each is zero on those rows, exactly.
pub(super) fn left_null_without(left: &[Vec<f64>], drop: &[usize]) -> Vec<Vec<f64>> {
    let (Some(first), false) = (left.first(), drop.is_empty()) else {
        return left.to_vec();
    };
    let on: Vec<f64> = drop.iter().flat_map(|&r| left.iter().map(move |v| v[r])).collect();
    let all = Mat::from_vec(left.len(), first.len(), left.concat());
    Factored::of(&Mat::from_vec(drop.len(), left.len(), on), false).null.iter().map(|c| {
        let mut v = all.mul_t_vec(c);
        drop.iter().for_each(|&r| v[r] = 0.0);
        normalized(v)
    }).collect()
}

/// **The parts `rows` of `j` fall into, in an order where a part's rows read only its own columns
/// and earlier parts'** (#88, #858): the Dulmage–Mendelsohn decomposition of the entries `j` has
/// where it was taken, not of the rows' structure — the over-determined part, the square blocks
/// in their solve order (`graph::blocks`), and the under-determined part in its own
/// (`graph::under_blocks`): its free columns, then its square blocks.  An entry zero where the
/// drawing stands is none (`System::conditioned_sparse`): a matching of the structure pairs a
/// unit row with a component of its direction that is zero there, and each such block is
/// singular — its rows fall to the one matrix every candidate is read against at the end, and a
/// chain of seated parts, their directions square to the world, is the cube of all of them
/// again.  Rows and columns are `j`'s.
pub(super) fn order(j: &SparseConditioned, rows: &[usize]) -> Vec<Part> {
    let adj: Vec<Vec<usize>> = rows.iter().map(|&r| j.row(r).map(|(c, _)| c).collect()).collect();
    let dm = crate::graph::dulmage_mendelsohn(&adj, j.n_cols);
    let blt = crate::graph::blocks(&adj, &dm);
    let (free, under) = crate::graph::under_blocks(&adj, &dm);
    let of = |local: &[usize]| local.iter().map(|&r| rows[r]).collect::<Vec<usize>>();
    // a square block: its rows and the columns matched to them
    let square = |block: &Vec<usize>| {
        let mut cols: Vec<usize> = block.iter().map(|&r| dm.mate_row[r] as usize).collect();
        cols.sort_unstable();
        Part { rows: of(block), cols }
    };
    let mut parts = vec![Part { rows: of(&dm.over_rows), cols: dm.over_cols.clone() }];
    parts.extend(blt.rows.iter().map(square));
    parts.push(Part { rows: Vec::new(), cols: free });
    parts.extend(under.rows.iter().map(square));
    parts
}

/// **The rank of `rows` of `j` over `cols` alone** (#851), read part by part as the whole is past
/// `NUMERIC_MAX`: the selection taken out of `j` (`SparseConditioned::select`, so every vector
/// read is the selection's size and not the system's), cut into its own parts (`order`) and its
/// null space read through them, exact as `right_null` is.  So a reading of one instance of a
/// definition costs what its blocks do, not the cube of everything it makes: the instance of a
/// definition that seats forty others is forty small blocks, not one matrix of all of them.  An
/// entry outside `cols` is not read.
pub fn rank_by_parts(j: &SparseConditioned, rows: &[usize], cols: &[usize]) -> usize {
    if rows.is_empty() || cols.is_empty() {
        return 0;
    }
    let sub = j.select(rows, cols);
    let all: Vec<usize> = (0..rows.len()).collect();
    cols.len() - right_null(&sub, &order(&sub, &all)).len()
}
