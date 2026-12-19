//! The four predicates with their answers proved: each returns the sign of the real determinant,
//! whatever the doubles round to, or `None` outside the range where every step it takes is exact
//! — never a wrong sign.  This is what `util::predicates` has to answer.  Its expansions answer
//! in its place, being ten to thirty times faster, and are held to these: by a debug assertion
//! on its exact evaluations (`predicates::held`), and over families of cases by this crate's
//! suite.
//!
//! The three modules below are not written here.  They are `experiments/rattle-kernel`'s `exact`,
//! `signs` and `predicates`, written in Rattle with contracts that state what each function
//! computes, and proved there; `extract.py` drops the contracts and leaves the code, line for
//! line, which is what this crate compiles.  What is proved is that source under Rattle's reading
//! of it.  That rustc reads the same lines the same way is not proved: it is held by running both
//! builds over the same cases (`experiments/rattle-kernel/compare.sh`).
//!
//! The determinant is multiplied out into doubles whose sum is its value exactly (a difference
//! is two doubles, a product of two doubles two more by one fused step) and the sign of that sum
//! is read in whole numbers.  Nothing is gathered on the way, so an answer costs more than an
//! expansion's: `power` adds forty thousand doubles.
mod exact;
mod predicates;
mod signs;

pub use predicates::{in_circle,orient2,orient3,power};
