//! **A kernel's rows read over intervals**: what lets a claim's verdict state a margin that is
//! proved (`diagnose::certified`, spec §9.7).
//!
//! A static kernel is written once, over a number `T`.  Read over floats it is a residual, over
//! `Dual`s its Jacobian, over `Jet`s its Taylor form; read over [`Ranged`]s it is an enclosure: every
//! value the row takes, and its derivative along one direction, wherever its columns stand in the
//! intervals given, rounding included.
//!
//! What such a row may ask of a number is [`Row`], and it is **not its value**: an interval has
//! none, and a branch taken on its middle would be proved on one side only.  A floor, a turn's
//! wrap, a sign are each asked of the number, which says it cannot tell (`under`, `None`) or holds
//! no enclosure (`Iv` of none) where the interval stands on both sides.  A kernel that reads a
//! value (`Num::val`) does not compile over `Row`, so it has no enclosure rather than a wrong one.

use crate::interval::{Interval, Iv, Num as _};
use crate::kernels::Num;
use std::ops::{Add, Div, Mul, Sub};

/// A turn, as the kernels hold it.
pub(crate) const TURN: f64 = 2.0 * std::f64::consts::PI;

/// A number a kernel's rows are written over: every `Num`, and a [`Ranged`].
pub(crate) trait Row:
    Copy + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Div<Output = Self>
{
    /// A constant.
    fn cst(v: f64) -> Self;
    /// What a row reads where it cannot be read.
    fn unknown() -> Self;
    /// Its product by the constant `k`.
    fn scaled(self, k: f64) -> Self;
    fn sqrt(self) -> Self;
    /// `(sin a, cos a)`, read together.
    fn sin_cos(self) -> (Self, Self);
    /// The bearing of `(x, y)`, on (−π, π].
    fn atan2(y: Self, x: Self) -> Self;
    /// `atan2` **to whole turns**: what a row reads that wraps it (`wrapped`, `swept`) or takes
    /// its sine, where it is all one which side of the cut a bearing of half a turn is read on.
    /// Never one that scales it.
    fn bearing(y: Self, x: Self) -> Self;
    /// It where it is over `floor`, and `floor`, a constant, where not.
    fn floored(self, floor: f64) -> Self;
    /// Whether it is less than `o`, where that can be told.
    fn under(self, o: Self) -> Option<bool>;
    /// Whether it is nought, and what is divided by it no number.
    fn nought(self) -> bool;
    /// Its size, its sign dropped.
    fn magnitude(self) -> Self;
    /// It less the whole turns that bring it nearest nought.
    fn wrapped(self) -> Self;
    /// A difference of two bearings as a sweep counter-clockwise, on (0, 2π].
    fn swept(self) -> Self;

    fn cos(self) -> Self {
        self.sin_cos().1
    }
    /// It moved by the constant `d`.
    fn shift(self, d: f64) -> Self {
        self + Self::cst(d)
    }
}

impl<T: Num> Row for T {
    fn cst(v: f64) -> T {
        <T as Num>::cst(v)
    }
    fn unknown() -> T {
        <T as Num>::cst(f64::NAN)
    }
    fn scaled(self, k: f64) -> T {
        Num::scaled(self, k)
    }
    fn sqrt(self) -> T {
        Num::sqrt(self)
    }
    fn sin_cos(self) -> (T, T) {
        Num::sin_cos(self)
    }
    fn atan2(y: T, x: T) -> T {
        <T as Num>::atan2(y, x)
    }
    fn bearing(y: T, x: T) -> T {
        <T as Num>::atan2(y, x)
    }
    fn floored(self, floor: f64) -> T {
        if self.val() > floor { self } else { <T as Num>::cst(floor) }
    }
    fn under(self, o: T) -> Option<bool> {
        Some(self.val() < o.val())
    }
    fn nought(self) -> bool {
        self.val() == 0.0
    }
    fn magnitude(self) -> T {
        if self.val() < 0.0 { <T as Num>::cst(0.0) - self } else { self }
    }
    fn wrapped(self) -> T {
        self + <T as Num>::cst(-TURN * (self.val() * (1.0 / TURN)).round())
    }
    fn swept(self) -> T {
        if self.val() <= 0.0 { self + <T as Num>::cst(TURN) } else { self }
    }
    fn cos(self) -> T {
        Num::cos(self)
    }
}

/// **An enclosure of a number and of its derivative along one direction**, each an
/// outward-rounded interval, or none where a reading left its domain.
#[derive(Clone, Copy, Debug)]
pub struct Ranged {
    pub v: Iv,
    pub d: Iv,
}

/// π, enclosed: `PI` is it rounded, so it lies between the floats either side.
fn half_turn() -> Iv {
    let pi = std::f64::consts::PI;
    Iv::new(pi.next_down(), pi.next_up())
}

/// Whether `a` lies wholly under `b`.
fn clear(a: Iv, b: Iv) -> bool {
    a.hi() < b.lo()
}

impl Ranged {
    const NONE: Ranged = Ranged { v: Iv(None), d: Iv(None) };

    /// A constant.
    pub fn held(v: Iv) -> Ranged {
        Ranged { v, d: Iv::point(0.0) }
    }

    /// The variable the derivative is read along.
    pub fn along(v: Iv) -> Ranged {
        Ranged { v, d: Iv::point(1.0) }
    }

    /// Moved by `k` whole turns.
    fn turned(self, k: f64) -> Ranged {
        Ranged { v: self.v + half_turn().times(2.0 * k), d: self.d }
    }
}

impl Add for Ranged {
    type Output = Ranged;
    fn add(self, o: Ranged) -> Ranged {
        Ranged { v: self.v + o.v, d: self.d + o.d }
    }
}

impl Sub for Ranged {
    type Output = Ranged;
    fn sub(self, o: Ranged) -> Ranged {
        Ranged { v: self.v - o.v, d: self.d - o.d }
    }
}

impl Mul for Ranged {
    type Output = Ranged;
    fn mul(self, o: Ranged) -> Ranged {
        Ranged { v: self.v * o.v, d: self.d * o.v + self.v * o.d }
    }
}

impl Div for Ranged {
    type Output = Ranged;
    fn div(self, o: Ranged) -> Ranged {
        let v = self.v / o.v;
        Ranged { v, d: (self.d - v * o.d) / o.v }
    }
}

impl Row for Ranged {
    fn cst(v: f64) -> Ranged {
        Ranged::held(Iv::point(v))
    }
    fn unknown() -> Ranged {
        Ranged::NONE
    }
    fn scaled(self, k: f64) -> Ranged {
        Ranged { v: self.v.times(k), d: self.d.times(k) }
    }
    fn sqrt(self) -> Ranged {
        let v = self.v.sqrt();
        Ranged { v, d: self.d / v.times(2.0) }
    }
    fn sin_cos(self) -> (Ranged, Ranged) {
        let (s, c) = self.v.sin_cos();
        (Ranged { v: s, d: c * self.d }, Ranged { v: c, d: -(s * self.d) })
    }
    fn atan2(y: Ranged, x: Ranged) -> Ranged {
        let (out, pi) = (Ranged::bearing(y, x), half_turn());
        if clear(out.v, pi) && clear(-pi, out.v) { out } else { Ranged::NONE }
    }
    /// Read off a bearing `t` near it, a float: turned back by `t` the place stands ahead, at
    /// `(x', y')` with `x' > 0`, and its bearing there is `atan(y'/x')`, between nought and
    /// `y'/x'`.
    fn bearing(y: Ranged, x: Ranged) -> Ranged {
        use crate::fmath::Det;
        let mid = |a: Iv| a.bounds().map_or(f64::NAN, |[lo, hi]| 0.5 * (lo + hi));
        let t = mid(y.v).datan2(mid(x.v));
        let (s, c) = Iv::point(t).sin_cos();
        let (ahead, aside) = (x.v * c + y.v * s, y.v * c - x.v * s);
        if !(ahead.lo() > 0.0) {
            return Ranged::NONE;
        }
        let q = aside / ahead;
        let Some([lo, hi]) = q.bounds() else { return Ranged::NONE };
        Ranged {
            v: Iv::point(t) + Iv::new(lo.min(0.0), hi.max(0.0)),
            d: (x.v * y.d - y.v * x.d) / (x.v * x.v + y.v * y.v),
        }
    }
    fn floored(self, floor: f64) -> Ranged {
        if self.v.lo() > floor { self } else { Ranged::NONE }
    }
    fn under(self, o: Ranged) -> Option<bool> {
        if clear(self.v, o.v) {
            Some(true)
        } else if self.v.lo() >= o.v.hi() {
            Some(false)
        } else {
            None
        }
    }
    /// Never told: a quotient by an interval holding nought is none already.
    fn nought(self) -> bool {
        false
    }
    fn magnitude(self) -> Ranged {
        if self.v.lo() >= 0.0 {
            self
        } else if self.v.hi() <= 0.0 {
            self.scaled(-1.0)
        } else {
            // either side of nought: the size of each, and the slope of either
            let top = self.v.hi().max(-self.v.lo());
            Ranged { v: Iv::new(0.0, top), d: self.d.hull(-self.d) }
        }
    }
    /// The whole turns are its middle's; the answer must then stand clear of half a turn either
    /// way, where any number of the interval would have taken the same.
    fn wrapped(self) -> Ranged {
        let Some([lo, hi]) = self.v.bounds() else { return Ranged::NONE };
        let k = (0.5 * (lo + hi) / TURN).round();
        let out = if k == 0.0 { self } else { self.turned(-k) };
        let pi = half_turn();
        if clear(out.v, pi) && clear(-pi, out.v) { out } else { Ranged::NONE }
    }
    /// The one reading modulo a turn that lies between nought and one, clear of both.
    fn swept(self) -> Ranged {
        let Some([lo, hi]) = self.v.bounds() else { return Ranged::NONE };
        let k = (0.5 * (lo + hi) / TURN).floor();
        let out = if k == 0.0 { self } else { self.turned(-k) };
        if out.v.lo() > 0.0 && clear(out.v, half_turn().times(2.0)) { out } else { Ranged::NONE }
    }
}

/// A kernel's rows over `Ranged`s, into the last.
pub type RangedForm = fn(&[Ranged], &[f64], &mut [Ranged]);

/// The interval between `lo` and `hi`, none where they are no interval.
pub(crate) fn between(lo: f64, hi: f64) -> Iv {
    Iv(Interval::new(lo, hi).ok())
}
