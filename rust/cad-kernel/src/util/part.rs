//! **The numbers a reading is held to that are no tolerance** (#1082): each a part of the scale it
//! is read against and so dimensionless, or a sine; and, named as such, the few still absolute — a
//! length or a parameter read against no size — which a later change reads as a part of one.  The
//! operations layer writes none of these as a literal (`tests/tolerance.rs`): a bar is one of these,
//! a reach of the arrangement's tolerance (`tolerant::Tol`), or a constant of its own module with
//! its reason beside it.

/// **Nought, as a divisor or a magnitude**: the least a quantity is read at where it divides or is
/// asked whether it is any at all — below anything the kernel measures, in any unit it reads, so a
/// quotient by a vanishing length stays finite and a test against it is a test of nought.
pub const NOUGHT: f64 = 1e-300;

/// **A part of a value its own rounding reaches** over the few dozen operations of a closed form
/// (about 4500 ε): two values within it of their scale are one value.
pub const ROUNDED: f64 = 1e-12;

/// **A part of its place a settled iteration still moves by** (about 4.5 ε): a step, a bracket or a
/// root's width under it of where it stands moves nothing there.
pub const SETTLED: f64 = 1e-15;

/// **A part of its bracket a root is narrowed to** before it is taken.
pub const BRACKETED: f64 = 1e-13;

/// **The tolerance's part of a size** (`geom::tolerance`): a part of a scale read as none of it —
/// a slack at the end of a stretch, a margin under a bound, a point's sameness.
pub const PART: f64 = 1e-9;

/// **A part of a size a step or a gap is read as none of below**, where what is measured comes of
/// a search rather than a closed form.
pub const FINE: f64 = 1e-6;

/// **A part of a range a difference or a side is read across** (a central difference's half-step,
/// a nudge to either side of a point of a half).
pub const NUDGE: f64 = 1e-6;

/// **The sine (or the angle) at which two unit directions are one** — parallel, or square where it
/// is a cosine — in a closed form exact to its rounding.
pub const PARALLEL: f64 = 1e-12;

/// `PARALLEL` squared, for a square of a sine read against a product of squares.
pub const PARALLEL_SQUARED: f64 = 1e-24;

/// **The sine (or the angle) at which two directions read off a surface are one**: an axis, a
/// frame's or a sheet's direction come of a fit or a reading, where a closed form's `PARALLEL` is
/// finer than they are known to — as the tolerance's part of a size (`PART`).
pub const ALIGNED: f64 = 1e-9;

/// **A length read as nought where no size is at hand** (absolute, mm): a radius, a chord, a
/// derivative's length.  Absolute, so one of the bars a later change reads as a part of a size.
pub const LENGTH_NOUGHT: f64 = 1e-12;

/// `LENGTH_NOUGHT` squared (absolute, mm²): a squared length read as nought.
pub const LENGTH_NOUGHT_SQUARED: f64 = 1e-24;

/// **The largest a surface's feature is read as where a step is a part of it** (absolute, mm: a
/// plane's is unbounded).  Absolute, as `LENGTH_NOUGHT`.
pub const FEATURE_MOST: f64 = 1e6;

/// **No vertex stands farther than this from the origin** (absolute, mm): past it, a point is a
/// reading gone wrong (`tolerant::Pool`, `build::hull`).
pub const FARTHEST: f64 = 1e12;

/// **A parameter's stretch read as nought** (absolute, in the curve's or the sheet's own
/// parameter): a bracket's width, a stretch's slack.  Absolute, as `LENGTH_NOUGHT`.
pub const PARAM_NOUGHT: f64 = 1e-12;

/// **A parameter's slack at the end of a stretch** (absolute, in the curve's own parameter): a
/// point read just past an end is at it.  Absolute, as `LENGTH_NOUGHT`.
pub const PARAM_SLACK: f64 = 1e-9;
