//! The kernel's dense linear algebra (`util::linalg`) checked against an independent
//! implementation.
//!
//! There is no LAPACK/BLAS anywhere in the crate: the pivoted QR, the complete orthogonal
//! decomposition behind the minimum-norm step, the SVD, the LU and the symmetric eigenvalues are
//! ours.  `nalgebra` is the reference that keeps them honest — the one place two implementations
//! are still compared, on purpose.  It is a **dev-dependency**, the crate's one; the library's
//! own promise of no dependencies is unchanged.  (The solver's sparse factors and its eigensolver
//! are checked the same way in its own suite, geomsolver's `gcs-core/tests/linalg.rs`.)
//!
//! Each test also states the property the reference cannot: `A ≈ QR` on the pivots,
//! `NᵀN ≈ I`, a minimum-norm solution orthogonal to the null space.  A reference agreeing is
//! evidence; a property holding is the contract.

use cad_kernel::util::linalg::{
    dot, lu_solve, min_norm_lstsq, min_norm_solve, null_by_qr, rank_and_nullspace, rank_rrqr, rrqr, svd,
    Mat, Tol,
};
use cad_kernel::util::rng::Rng;

use nalgebra::DMatrix;

const RCOND: f64 = 1e-12;

/// A random matrix.  `dm` turns it into the reference's, so one draw feeds both and the two
/// implementations are never compared on different inputs.
fn rand(seed: u32, m: usize, n: usize) -> Mat {
    let mut rng = Rng::new(seed);
    Mat::from_vec(m, n, (0..m * n).map(|_| rng.normal(0.0, 1.0)).collect())
}

/// The same numbers as an `nalgebra` matrix — ours is row-major, and `from_row_slice` reads
/// the same order.
fn dm(a: &Mat) -> DMatrix<f64> {
    DMatrix::from_row_slice(a.rows, a.cols, &a.data)
}

fn rand_vec(seed: u32, n: usize) -> Vec<f64> {
    let mut rng = Rng::new(seed);
    (0..n).map(|_| rng.normal(0.0, 1.0)).collect()
}

fn close(a: f64, b: f64, atol: f64) -> bool {
    (a - b).abs() <= atol
}

fn assert_vec_close(got: &[f64], want: &[f64], atol: f64, what: &str) {
    assert_eq!(got.len(), want.len(), "{what}: length");
    for (i, (&g, &w)) in got.iter().zip(want).enumerate() {
        assert!(close(g, w, atol), "{what}[{i}]: {g} vs {w}");
    }
}

/// nalgebra's SVD-based least squares: the pseudo-inverse solution, which *is* the minimum-norm
/// one — the solution a rank-revealing least squares is expected to pick.
fn ref_min_norm(a: &DMatrix<f64>, b: &[f64]) -> (Vec<f64>, usize) {
    let svd = a.clone().svd(true, true);
    let smax = svd.singular_values.iter().cloned().fold(0.0f64, f64::max);
    let cut = RCOND * smax;
    let bv = DMatrix::from_column_slice(b.len(), 1, b);
    let x = svd.solve(&bv, cut).expect("reference least squares");
    (x.as_slice().to_vec(), svd.rank(cut))
}

#[test]
fn min_norm_solve_matches_the_reference() {
    for (m, n) in [(6usize, 4usize), (4, 6), (5, 5), (12, 3), (3, 12)] {
        let a = rand((m * 31 + n) as u32, m, n);
        let b = rand_vec(9_000 + (m * 31 + n) as u32, m);
        let (x, rank) = min_norm_solve(&a, &b, RCOND);
        let (xr, rank_r) = ref_min_norm(&dm(&a), &b);
        assert_eq!(rank, rank_r, "rank for {m}x{n}");
        assert_vec_close(&x, &xr, 1e-9, &format!("min_norm_solve {m}x{n}"));
    }
}

#[test]
fn min_norm_solve_is_minimum_norm_when_rank_deficient() {
    // column 0 repeated: rank 3 of 4
    let a = rand(7, 6, 3).select_cols(&[0, 1, 2, 0]);
    let b = rand_vec(77, 6);
    let (x, rank) = min_norm_solve(&a, &b, RCOND);
    assert_eq!(rank, 3);
    let (xr, _) = ref_min_norm(&dm(&a), &b);
    assert_vec_close(&x, &xr, 1e-8, "pseudo-inverse solution");

    // and the property the reference cannot state: no component in the null space
    let null = rank_and_nullspace(&a, RCOND).null();
    for c in 0..null.cols {
        let d = dot(&x, &null.col(c));
        assert!(d.abs() < 1e-9, "solution has a null-space component: {d}");
    }
}

#[test]
fn min_norm_lstsq_takes_several_right_hand_sides() {
    let a = rand(11, 7, 5);
    let b = rand(12, 7, 3);
    let (x, rank) = min_norm_lstsq(&a, &b, RCOND);
    assert_eq!(rank, 5);
    assert_eq!((x.rows, x.cols), (5, 3));
    for c in 0..3 {
        let (one, _) = min_norm_solve(&a, &b.col(c), RCOND);
        assert_vec_close(&x.col(c), &one, 1e-9, &format!("column {c}"));
    }
}

#[test]
fn rrqr_rank_matches_the_reference() {
    for seed in 0..4u32 {
        let a = rand(seed + 1, 8, 5);
        assert_eq!(rank_rrqr(&a, RCOND), dm(&a).rank(1e-10), "full rank, seed {seed}");

        // one dependent column
        let mut b = a.clone();
        for i in 0..8 {
            b.set(i, 3, a.at(i, 0) + 2.0 * a.at(i, 1));
        }
        assert_eq!(rank_rrqr(&b, RCOND), 4);
        let (rank, piv) = rrqr(&b, RCOND);
        assert_eq!(rank, 4);
        let mut sorted: Vec<i32> = piv.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, (0..5).collect::<Vec<i32>>(), "pivots are a permutation");
        // the first `rank` pivots index a maximal independent set of columns
        let keep: Vec<usize> = piv[..rank].iter().map(|&p| p as usize).collect();
        assert_eq!(dm(&b.select_cols(&keep)).rank(1e-10), rank);
    }
}

#[test]
fn svd_singular_values_match_the_reference() {
    for (m, n) in [(6usize, 4usize), (4, 6), (5, 5)] {
        let a = rand((m * 13 + n) as u32, m, n);
        let d = svd(&a, true);
        assert!(d.converged);
        // nalgebra's are min(m, n) long but in no promised order
        let mut want: Vec<f64> =
            dm(&a).svd(false, false).singular_values.iter().cloned().collect();
        want.sort_by(|x, y| y.partial_cmp(x).unwrap());
        assert_vec_close(&d.s, &want, 1e-10, &format!("singular values {m}x{n}"));

        // and the factorization reconstructs A: U diag(s) Vt[:mn]
        let mn = m.min(n);
        for i in 0..m {
            for j in 0..n {
                let v: f64 = (0..mn).map(|k| d.u.at(i, k) * d.s[k] * d.vt.at(k, j)).sum();
                assert!(close(v, a.at(i, j), 1e-9), "reconstruction at ({i},{j})");
            }
        }
    }
}

#[test]
fn rank_and_nullspace_spans_the_kernel() {
    let a = rand(3, 4, 7);
    let rn = rank_and_nullspace(&a, RCOND);
    assert_eq!(rn.rank, 4);
    let n = rn.null();
    assert_eq!((n.rows, n.cols), (7, 3));
    // A N = 0
    for c in 0..n.cols {
        for (r, v) in a.mul_vec(&n.col(c)).iter().enumerate() {
            assert!(v.abs() < 1e-9, "A N is not zero at ({r},{c}): {v}");
        }
    }
    // orthonormal columns
    for i in 0..n.cols {
        for j in 0..n.cols {
            let v = dot(&n.col(i), &n.col(j));
            assert!(close(v, if i == j { 1.0 } else { 0.0 }, 1e-9), "NᵀN at ({i},{j}): {v}");
        }
    }
}

/// The null space read off a pivoted QR is the kernel the SVD reads, wide, square and tall, of full
/// row rank or short of it by rows others say; and where the rank is not plain it says nothing.
#[test]
fn null_by_qr_spans_the_kernel_or_says_nothing() {
    for (seed, m, n, rank) in [(7, 4, 9, 4), (8, 12, 20, 9), (9, 10, 10, 7), (10, 15, 8, 5), (11, 3, 3, 3)] {
        let (l, r) = (rand(seed, m, rank), rand(seed + 100, rank, n));
        let data = (0..m).flat_map(|i| r.mul_t_vec(l.row(i))).collect();
        let a = Mat::from_vec(m, n, data);
        let null = null_by_qr(&a, Tol::Abs(1e-9)).expect("a plain rank");
        assert_eq!((null.rows, null.cols), (n, n - rank), "{m}×{n} of rank {rank}");
        assert_eq!(rank_and_nullspace(&a, RCOND).rank, rank);
        for i in 0..null.cols {
            assert_vec_close(&a.mul_vec(&null.col(i)), &vec![0.0; m], 1e-9, "A N");
            for j in 0..null.cols {
                let v = dot(&null.col(i), &null.col(j));
                assert!(close(v, if i == j { 1.0 } else { 0.0 }, 1e-9), "NᵀN at ({i},{j}): {v}");
            }
        }
    }
    // forty rows each a little under the cut, and past it all together
    let small = |i: usize, j: usize| if i != j { 0.0 } else if i == 0 { 1.0 } else { 0.9e-9 };
    let a = Mat::from_vec(41, 41, (0..41 * 41).map(|k| small(k / 41, k % 41)).collect());
    assert!(null_by_qr(&a, Tol::Abs(1e-9)).is_none(), "a rank the pivots do not say plainly");
}

#[test]
fn lu_solve_matches_the_reference() {
    let a = rand(5, 6, 6);
    let b = rand_vec(555, 6);
    let mut aw = a.data.clone();
    let mut bw = b.clone();
    assert!(lu_solve(6, &mut aw, &mut bw));
    let want = dm(&a)
        .lu()
        .solve(&DMatrix::from_column_slice(6, 1, &b))
        .expect("reference LU solve");
    assert_vec_close(&bw, want.as_slice(), 1e-9, "lu_solve");
}

/// The symmetric eigenvalues, against nalgebra's, on random symmetric matrices of mixed sign —
/// and the properties: their sum is the trace, and `sym_eigen`'s vectors are orthonormal
/// eigenvectors.
#[test]
fn symmetric_eigenvalues_agree_with_nalgebra() {
    for (seed, n) in [(1u32, 1usize), (2, 2), (3, 5), (4, 9), (5, 16)] {
        let r = rand(seed, n, n);
        let mut a = Mat::zeros(n, n);
        for i in 0..n {
            for j in 0..n {
                a.data[i * n + j] = r.data[i * n + j] + r.data[j * n + i];
            }
        }
        let got = cad_kernel::util::linalg::sym_eigenvalues(&a);
        let mut want: Vec<f64> = dm(&a).symmetric_eigen().eigenvalues.iter().copied().collect();
        want.sort_by(|x, y| x.total_cmp(y));
        assert_vec_close(&got, &want, 1e-10, "eigenvalues");
        let trace: f64 = (0..n).map(|i| a.data[i * n + i]).sum();
        assert!(close(got.iter().sum(), trace, 1e-10));
        // and with vectors: the same values, `A V = V Λ`, `VᵀV = I`
        let (values, v) = cad_kernel::util::linalg::sym_eigen(&a);
        assert_eq!(values, got, "sym_eigen's values are sym_eigenvalues'");
        for c in 0..n {
            let lv: Vec<f64> = v.col(c).iter().map(|x| x * values[c]).collect();
            assert_vec_close(&a.mul_vec(&v.col(c)), &lv, 1e-10, "A v = λ v");
            for d in 0..n {
                let vv = dot(&v.col(c), &v.col(d));
                assert!(close(vv, if c == d { 1.0 } else { 0.0 }, 1e-12), "VᵀV at ({c},{d})");
            }
        }
    }
}

/// Defence in depth for the same thing: a NaN anywhere in a residual vector has to win the max,
/// not be skipped by `x > m`.
#[test]
fn a_nan_residual_wins_the_max() {
    assert!(cad_kernel::util::linalg::absmax(&[1.0, f64::NAN, 2.0]).is_nan());
    assert_eq!(cad_kernel::util::linalg::absmax(&[1.0, -3.0, 2.0]), 3.0);
}

/// `gr_svd` gives up after a fixed number of QR sweeps.  Its `false` return used to be discarded,
/// so a non-finite Jacobian came back as rank 0 with a full null space — read everywhere above as
/// "every constraint is redundant and every parameter is free".
#[test]
fn a_non_convergent_svd_is_reported_rather_than_read_as_rank_zero() {
    use cad_kernel::util::linalg::{rank_and_nullspace, svd, Mat};

    let good = Mat::from_vec(2, 2, vec![1.0, 0.0, 0.0, 1.0]);
    let rn = rank_and_nullspace(&good, 1e-10);
    assert!(rn.converged && rn.rank == 2);
    assert!(svd(&good, false).converged);

    let bad = Mat::from_vec(2, 2, vec![1.0, f64::NAN, 0.0, 1.0]);
    let rn = rank_and_nullspace(&bad, 1e-10);
    assert!(!rn.converged, "a NaN matrix was reported as a converged rank {}", rn.rank);
    assert!(!svd(&bad, false).converged);
}
