//! Residual / Jacobian kernels — one per constraint type, evaluated for a whole block of
//! same-typed constraints per call.
//!
//! `v` is (n * n_par) local parameter values, `k` is (n * n_const) constants, `r` is (n * n_res)
//! residuals and `j` is (n * n_res * n_par).  Column conventions match the `params` tuples the
//! model builds; see the comment above each kernel.  Residual forms follow the program: squared
//! distances (no sqrt), a determinant for parallel, a wrapped atan2 gap for the directed angle,
//! signed distance minus radius for tangency.
//!
//! The order of `KERNELS` **is** the kernel id and is part of the plan ABI.

#[allow(unused_imports)]
use crate::enclosure::{Ranged, Row};
use crate::fmath::Det;
use crate::taylor::{self, Form, Jet};
/// Kernel ids, in registration order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum K {
    Coincident = 0,
    Distance,
    Midpoint,
    Drag,
    Horizontal,
    Vertical,
    Parallel,
    Perpendicular,
    Angle,
    EqualLength,
    PointOnLine,
    PointOnCircle,
    Radius,
    EqualRadius,
    TangentLineCircle,
    TangentCircleCircle,
    TangentArcLine,
    Symmetric,
    ParallelDistance,
    PointLineDistance,
    AnnularDistance,
    PointOnSpline,
    SplineTangentLine,
    SplineCurvature,
    // an ordinate along a view's own axes, between two points drawn in it: the run and the rise
    OrdinateU,
    OrdinateV,
    // the same dimensions again, with the number they state left to the solver
    DistanceFree,
    AngleFree,
    RadiusFree,
    ParallelDistanceFree,
    PointLineDistanceFree,
    AnnularDistanceFree,
    OrdinateUFree,
    OrdinateVFree,
    Project,
    // and the magnitude forms of the two distances measured *from a line*, which a statement
    // that names no side compiles to: both sides are solutions and the seed picks (issue #48,
    // item 4).  Each with its own free twin, since a magnitude may state a shared unknown too.
    PointLineMagnitude,
    PointLineMagnitudeFree,
    ParallelMagnitude,
    ParallelMagnitudeFree,
    // a hidden point held at the lift of the point it stands for, drawn in a plane
    Lift,
    // the relations in space, over the hidden points drawn points lift to: each dimension with
    // its free twin beside it, and the two that read a plane's axes and origin
    Coincident3,
    Distance3,
    Distance3Free,
    PointLine3,
    PointLine3Free,
    LineLine3,
    LineLine3Free,
    Angle3,
    Angle3Free,
    Perpendicular3,
    Parallel3,
    PointOnPlane,
    PointOnCircle3,
    // a projection between two images either of whose planes moves in the solve
    ProjectSolved,
    // a point on a line in space, true lengths equal, and an ordinate along a line drawn in the
    // points' own view, and free
    PointOnLine3,
    EqualLength3,
    OrdinateLine,
    OrdinateLineFree,
    LineOnPlane,
    // the midpoint and the mirror in a line, in space
    Midpoint3,
    Symmetric3,
    // two directed angles equal, and an arc's length along itself stated and free
    EqualAngle,
    ArcLength,
    ArcLengthFree,
    // an axis's own two rows, and a point on one
    AxisUnit,
    AxisFoot,
    PointOnAxis,
    // an ordinate in space along an axis or a line, and from a plane's origin along its frame's
    // `û`, `v̂` and normal, each free too
    OrdinateSpace,
    OrdinateFrameU,
    OrdinateSpaceFree,
    OrdinateFrameUFree,
    OrdinateFrameV,
    OrdinateFrameVFree,
    OrdinateFrameN,
    OrdinateFrameNFree,
    // an axis in a plane, square to its normal and along it, and two planes apart
    AxisOnPlane,
    AxisParallelPlane,
    AxisPerpendicularPlane,
    PlaneDistance,
    PlaneDistanceFree,
    // two axes on one line, either way
    AxisCoincident,
    // two planes facing alike, either way
    PlaneParallel,
    // the soft drag target of a point in space: seen by the eye where the pointer is
    DragSeen,
    // a line lying on an axis
    LineOnAxis,
    // a point at a fraction of a line's run and of an arc's turn, in a view and in space (#248)
    PointAlongLine,
    PointAlongArc,
    PointAlongLine3,
    PointAlongArc3,
    // a point carried by an affine map, and by a similarity (#357)
    Mapped,
    MappedSimilar,
    // a circle carried by a similarity: its centre, and its radius scaled (#357)
    MappedCircle,
    // a line in space touching a round at a point of it (#363 S4)
    TangentCircleAt3,
    // a hidden point held at the lift of a point drawn in a spatial frame's three coordinates
    // (#383)
    ChartLift,
    // a line along a plane's normal, its ends drawn anywhere
    LinePerpendicularPlane,
    // `parallel3`, `axis_coincident` and `line_on_axis` that say which way the second runs (#535)
    Parallel3Sensed,
    AxisCoincidentSensed,
    LineOnAxisSensed,
    // the directed angle about an axis, and its free twin (#558)
    AngleAbout,
    AngleAboutFree,
    // a development's home ruling as long as the panel's (#645)
    DevelopedLength,
    // a plane touching a line, a round, and a corner of two lines at a point of each (#645)
    PlaneTangentLine,
    PlaneTangentRound,
    PlaneSupportsCorner,
    // where a point on a line stands along it, a fraction of its run: a contact's interval (#645),
    // and free
    LineFraction,
    LineFractionFree,
    // and round an arc, a fraction of its turn, and where a contact's place is (#109)
    ArcFraction,
    ArcFractionFree,
    CurvePlace,
    CurvePlaceFree,
    // the mirror in an axis, in space: the half turn about its line
    SymmetricAxis,
    // two rounds touching at a point of both, their centres and it on one line (#962)
    TangentCirclesAt,
    // a line in space touching a round at no point named: in its plane, a radius from its centre
    TangentLineCircle3,
    // a point on the surface a straight or a round edge makes turned about an axis (#373)
    PointOnTurnedLine,
    PointOnTurnedRound,
    // two lines on one line, in a plane and in space (#904 B5)
    LineOnLine,
    LineOnLine3,
    // a point's distance from an axis's line in space (#904 B1), and free
    PointAxisDistance,
    PointAxisDistanceFree,
    // two arcs running on into one another at the end they share
    TangentArcsAt,
    // a line and an arc running on into one another, in space and in a plane
    RunsOn3,
    RunsOn,
    // how far apart two points are, a number the drawing finds: a length, never less than nothing
    DistanceFound,
    Distance3Found,
    // a line touching a circle on no side said, in a plane and in space: the start says which
    TangentLineCircleMagnitude,
    TangentLineCircle3Magnitude,
    // the inner control points an arc, and a line beside one, are rational cubics over (0.379)
    ArcPole,
    LinePole,
}

pub const N_KERNELS: usize = 127;

#[derive(Clone, Copy)]
pub struct Kernel {
    pub name: &'static str,
    pub n_res: usize,
    pub n_par: usize,
    pub n_const: usize,
    /// Power of length the residual carries: 0 for the ones read off unit directions (angles,
    /// `parallel`, `perpendicular`), 1 for the ones written as a signed distance (coincident,
    /// radius, the distance-to-a-line family, a tangency at a contact), 2 for the ones written
    /// squared (distance, the remaining dot/cross forms).  A residual of 1e-6 means something quite
    /// different in the two, so the tolerance a row is judged against is `tol * extent^degree`
    /// rather than one threshold for the whole system.
    pub degree: u32,
    pub res: fn(n: usize, v: &[f64], k: &[f64], r: &mut [f64]),
    pub jac: fn(n: usize, v: &[f64], k: &[f64], j: &mut [f64]),
    /// n_res*n_par entries when the Jacobian is instance-independent.
    pub const_jac: Option<&'static [f64]>,
    /// How the kernel is read over `Jet`s (`taylor::Form`): what a trace's higher orders and a
    /// row's derivative read; `None` for one with no form yet, and for every kernel built
    /// rather than registered.
    pub form: Option<Form>,
}

impl Kernel {
    /// One instance's Jacobian at `v` into `j` (`n_res × n_par`, row-major): the constant one
    /// where the kernel has it, else computed.
    pub fn jac_into(&self, v: &[f64], k: &[f64], j: &mut [f64]) {
        match self.const_jac {
            Some(cj) => j.copy_from_slice(cj),
            None => (self.jac)(1, v, k, j),
        }
    }
}

/// Which kernel a row runs, as `System` keys its blocks (`Constraint::kernel_key`): a static
/// one, or one built from the sketch — a curve definition's, a row's derivative (§6.21), a
/// spline's length at its control-point count (#121).  The derived order is the block order,
/// every static kernel first, so a document with no built kernel compiles as it always has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum KernelKey {
    Static(usize),
    Family { def: usize, fk: u8 },
    Dual(usize),
    SplineLength { n: usize, free: bool },
    /// A free curve's length stationary under its energy (`H = 0`, #144), by the energy's first
    /// statement.
    Stationary(u32),
    /// The rows of a `least` where it is met (#74), by its statement.
    Least(u32),
    /// A contact with an envelope in space (#283), at its block's widths: `fk` the
    /// `envelope::held::Contact`.
    Envelope { fk: u8, n_par: usize, n_const: usize },
    /// A contact with the meshing of two flanks (#283, #345), at its block's widths: `contact`
    /// the `envelope::meshing::Contact`.
    Meshing { contact: u8, n_par: usize, n_const: usize },
    /// A flank's regularity within a blank (#345), at its block's widths.
    Regular { n_par: usize, n_const: usize },
    /// A relation reading a motion's twist (#326), at its block's widths: `reading` the
    /// `envelope::screw::Reading`.
    Motion { reading: u8, n_par: usize, n_const: usize },
    /// A contact with a body traced in space (#326), at its block's widths: `contact` the
    /// `traced::Contact`.
    Traced { contact: u8, n_par: usize, n_const: usize },
    /// A rate of a contact (#365), whatever its source: one kernel at its word's rows, the form
    /// its source holds a rate to a line in, and its block's widths (`contact_rate::kernel`).
    Rate { word: u8, form: u8, n_par: usize, n_const: usize },
    /// An output of a linear solve, its gradient the adjoint (#510 P5), at its block's widths
    /// (`interior::kernel`).
    Interior { n_par: usize, n_const: usize },
}

pub fn kernel(id: K) -> &'static Kernel {
    &KERNELS[id as usize]
}

/// The kernel for one curve definition: `point_on_curve` at that definition's widths.
///
/// Not in `KERNELS` because there is no fixed number of them — a document defines as many curve
/// families as it likes.  `System` builds its own table of the static ones plus one of these per
/// definition, which is what keeps a block's columns a fixed width while letting two different
/// curves have different ones.
pub fn curve_kernel(n_theta: usize, n_const: usize) -> Kernel {
    Kernel {
        name: "point_on_curve",
        n_res: 2,
        n_par: 3 + n_theta,
        n_const,
        degree: 1,
        res: point_on_curve_res,
        jac: point_on_curve_jac,
        const_jac: None,
        form: None,
    }
}

/// **A row's derivative** (§6.21): the twin of static kernel `inner` that a set's body row is
/// stated as for `l tangent S` — `J(x)·ẋ`, the row's rate as the use's geometry moves along the
/// set, where `ẋ` is, column by column, a component of the line's direction `b − a` (the
/// contact's place in space), a **tangent unknown** of its own (geometry the use made privately,
/// or a contact whose direction is solved for), or 0 (a number the set was given, held).  The
/// columns are the row's, then a tangent column for each (the fixed zero where it has none), then
/// the line's ends in space; the constants the row's kernel, its constants, and how each column
/// moves (`Constraint::consts_on`): 0 held, 1 to 3 a component of the direction, `TANGENT` its
/// tangent column.
///
/// Of the same degree as the row: a Jacobian of degree `g − 1` times a length.  Every number is
/// read from the row's Taylor form (`taylor::residual`), along `x + ẋε`: the residual is the first
/// coefficient, and its derivative in `x` the Hessian along `ẋ`, `ẋᵀH e_c`, by polarisation of
/// the second, `[c₂(ẋ + s e_c) − c₂(ẋ − s e_c)] / 2s` — exact, no step.  In `ẋ` and the line's
/// ends it is the row's own Jacobian, routed by how each column moves.
pub fn dual_kernel(inner: usize) -> Kernel {
    let kn = &KERNELS[inner];
    Kernel {
        name: "dual",
        n_res: kn.n_res,
        n_par: 2 * kn.n_par + 6,
        n_const: 1 + kn.n_const + kn.n_par,
        degree: kn.degree,
        res: dual_row_res,
        jac: dual_row_jac,
        const_jac: None,
        form: None,
    }
}

/// How a dual row's column moves that has a tangent column of its own (`dual_kernel`).
pub const TANGENT: usize = 4;

/// One derivative row's parts: the row's kernel id and kernel, its columns, its tangent columns,
/// its constants, how each column moves, and the line's direction.
struct DualRow<'a> {
    kid: usize,
    kn: &'static Kernel,
    x: &'a [f64],
    t: &'a [f64],
    kc: &'a [f64],
    mask: &'a [f64],
    dir: [f64; 3],
}

impl<'a> DualRow<'a> {
    fn read(v: &'a [f64], k: &'a [f64]) -> Option<DualRow<'a>> {
        let kid = *k.first()? as usize;
        let kn = KERNELS.get(kid)?;
        let m = kn.n_par;
        if v.len() != 2 * m + 6 || k.len() != 1 + kn.n_const + m {
            return None;
        }
        let (a, b) = (&v[2 * m..2 * m + 3], &v[2 * m + 3..2 * m + 6]);
        Some(DualRow {
            kid,
            kn,
            x: &v[..m],
            t: &v[m..2 * m],
            kc: &k[1..1 + kn.n_const],
            mask: &k[1 + kn.n_const..],
            dir: [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
        })
    }

    /// `ẋ`, column by column, into `out`.
    fn xdot(&self, out: &mut Vec<f64>) {
        out.clear();
        out.extend((0..self.x.len()).map(|c| match self.mask[c] as usize {
            d @ 1..=3 => self.dir[d - 1],
            TANGENT => self.t[c],
            _ => 0.0,
        }));
    }

    /// The row's Taylor coefficients along `x + wε`, into `r`; `false` where it has no form.
    /// `path` is scratch, its constant terms the row's columns.
    fn along(&self, w: &[f64], path: &mut Vec<Jet>, r: &mut [Jet], jrow: &mut Vec<f64>) -> bool {
        crate::taylor::along(self.kid, self.x, w, self.kc, path, r, jrow)
    }
}

fn dual_row_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    let (mut jets, mut jrow, mut path, mut xd) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for i in 0..n {
        let Some(d) = DualRow::read(&v[n_par * i..n_par * (i + 1)], &k[n_const * i..n_const * (i + 1)])
        else {
            continue;
        };
        let nr = d.kn.n_res;
        jets.resize(nr, Jet::default());
        d.xdot(&mut xd);
        let ok = d.along(&xd, &mut path, &mut jets, &mut jrow);
        for row in 0..nr {
            r[nr * i + row] = if ok { jets[row].0[1] } else { f64::NAN };
        }
    }
}

fn dual_row_jac(n: usize, v: &[f64], k: &[f64], out: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    let (mut j, mut jrow, mut path, mut w) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut plus, mut minus) = (Vec::new(), Vec::new());
    for i in 0..n {
        let Some(d) = DualRow::read(&v[n_par * i..n_par * (i + 1)], &k[n_const * i..n_const * (i + 1)])
        else {
            continue;
        };
        let (m, nr) = (d.kn.n_par, d.kn.n_res);
        let o = nr * n_par * i;
        out[o..o + nr * n_par].iter_mut().for_each(|e| *e = 0.0);
        j.resize(nr * m, 0.0);
        d.kn.jac_into(d.x, d.kc, &mut j);
        // over the tangent columns and the line's ends: the row's Jacobian where each moves one
        for row in 0..nr {
            for c in 0..m {
                let g = j[row * m + c];
                match d.mask[c] as usize {
                    comp @ 1..=3 => {
                        out[o + row * n_par + 2 * m + 3 + comp - 1] += g;
                        out[o + row * n_par + 2 * m + comp - 1] -= g;
                    }
                    TANGENT => out[o + row * n_par + m + c] = g,
                    _ => {}
                }
            }
        }
        // over the row's columns: the Hessian along `ẋ`, by polarisation of the second order —
        // none where the row is affine
        if crate::taylor::is_affine(d.kid) {
            continue;
        }
        d.xdot(&mut w);
        let s = w.iter().map(|x| x * x).sum::<f64>().sqrt().max(1.0);
        plus.resize(nr, Jet::default());
        minus.resize(nr, Jet::default());
        for c in 0..m {
            let at = w[c];
            w[c] = at + s;
            let ok = d.along(&w, &mut path, &mut plus, &mut jrow);
            w[c] = at - s;
            let ok = ok && d.along(&w, &mut path, &mut minus, &mut jrow);
            w[c] = at;
            for row in 0..nr {
                out[o + row * n_par + c] =
                    if ok { (plus[row].0[2] - minus[row].0[2]) / (2.0 * s) } else { f64::NAN };
            }
        }
    }
}

/// The contact for a definition whose body is solved rather than run (`p − C(u) = 0`, the same
/// columns `(px, py, u, θ…)` as `curve_kernel`): `C` and its gradient from the family's block
/// (`locus::eval_flat`, a trace), its tool under its motion (`generate.rs`, an envelope), or the
/// shape its energy makes (`extremal.rs`, a free curve).  The body rides in the constants, so this
/// is still a plain `fn` and `System` still knows nothing about curves.  One per definition.
pub fn point_on_body_kernel(n_theta: usize, n_const: usize, body: u8) -> Kernel {
    let (name, res, jac): (&'static str, KernelFn, KernelFn) = match body {
        ENVELOPE if wide(n_theta) => ("point_on_envelope", point_on_body_res::<ENVELOPE>, point_on_body_jac::<ENVELOPE, WIDE>),
        ENVELOPE => ("point_on_envelope", point_on_body_res::<ENVELOPE>, point_on_body_jac::<ENVELOPE, NARROW>),
        EXTREMAL => ("point_on_extremal", point_on_body_res::<EXTREMAL>, point_on_body_jac::<EXTREMAL, NARROW>),
        DEVELOPED => ("point_on_developed", point_on_body_res::<DEVELOPED>, point_on_body_jac::<DEVELOPED, NARROW>),
        _ => ("point_on_trace", point_on_body_res::<TRACE>, point_on_body_jac::<TRACE, NARROW>),
    };
    Kernel { name, n_res: 2, n_par: 3 + n_theta, n_const, degree: 1, res, jac, const_jac: None, form: None }
}

/// The view's numbers a point on an extrusion reads before its contact's (`extrusion_kernel`):
/// its plane's basis `(u, v, o)`.
pub const EXTRUSION_FRAME: usize = 9;

/// A point in space on the surface a curve of a view stands for (`CKind::PointOnExtrusion`,
/// issue #70): `(x, y, z, t, θ…)`, the point's lift, the curve's parameter and its columns, over
/// the constants `EXTRUSION_FRAME` and then the contact's.  The point read into its plane's
/// coordinates, less `C(t)`: `point_on_envelope`'s rows with the point's place in the view for
/// its coordinates.  Only a generated profile stands for a surface, so any other body is
/// `refused`.  One per definition.
pub fn extrusion_kernel(n_theta: usize, n_const: usize, body: u8) -> Kernel {
    let (res, jac): (KernelFn, KernelFn) = match body {
        ENVELOPE if wide(n_theta) => (point_on_extrusion_res, point_on_extrusion_jac::<WIDE>),
        ENVELOPE => (point_on_extrusion_res, point_on_extrusion_jac::<NARROW>),
        _ => (refused_res, refused_jac),
    };
    Kernel {
        name: "point_on_extrusion",
        n_res: 2,
        n_par: 4 + n_theta,
        n_const: EXTRUSION_FRAME + n_const,
        degree: 1,
        res,
        jac,
        const_jac: None,
        form: None,
    }
}

/// A line tangent to a curve written in the language: `(u, θ…, ax, ay, bx, by)` — the same two
/// rows as `spline_tangent_line`, with `C` and `C'` from the definition's tapes (a formula) or
/// its block (a trace).  One kernel per definition, as the contact's is.
pub fn curve_tangent_kernel(n_theta: usize, n_const: usize, body: u8) -> Kernel {
    let (name, res, jac): (&'static str, KernelFn, KernelFn) = match body {
        TRACE => ("trace_tangent_line", curve_tangent_res::<TRACE>, curve_tangent_jac::<TRACE, NARROW>),
        ENVELOPE if wide(n_theta) => ("envelope_tangent_line", curve_tangent_res::<ENVELOPE>, curve_tangent_jac::<ENVELOPE, WIDE>),
        ENVELOPE => ("envelope_tangent_line", curve_tangent_res::<ENVELOPE>, curve_tangent_jac::<ENVELOPE, NARROW>),
        EXTREMAL => ("extremal_tangent_line", curve_tangent_res::<EXTREMAL>, curve_tangent_jac::<EXTREMAL, NARROW>),
        DEVELOPED => ("developed_tangent_line", curve_tangent_res::<DEVELOPED>, curve_tangent_jac::<DEVELOPED, NARROW>),
        _ => ("curve_tangent_line", curve_tangent_res::<FORMULA>, curve_tangent_jac::<FORMULA, NARROW>),
    };
    Kernel { name, n_res: 2, n_par: 1 + n_theta + 4, n_const, degree: 1, res, jac, const_jac: None, form: None }
}


/// A kernel's residual or Jacobian, as the table holds it.
pub(crate) type KernelFn = fn(usize, &[f64], &[f64], &mut [f64]);

/// A spline's whole length (`length(L) s`, #121): `(c0x, c0y, …, c(n−1)x, c(n−1)y[, a])` over
/// the constants `integral::length_consts` — what it states, then the spline's quadrature nodes —
/// `Σ w |C'| − L` by Gauss–Legendre per span (`integral.rs`), or `− (m·a + c)` where an unknown
/// sets the length.  Every control point is a column, so the kernel is built per count, as a curve
/// family's is per definition.  A signed length, so degree 1.
pub fn spline_length_kernel(n: usize, free: bool) -> Kernel {
    let stated = if free { 2 } else { 1 };
    Kernel {
        name: "spline_length",
        n_res: 1,
        n_par: 2 * n + free as usize,
        n_const: stated + crate::integral::NODE_W * crate::integral::most_nodes(n),
        degree: 1,
        res: spline_length_res,
        jac: spline_length_jac,
        const_jac: None,
        form: None,
    }
}

fn spline_length_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    let (m, free) = crate::integral::length_widths(n_par);
    for i in 0..n {
        let (v, k) = (&v[n_par * i..n_par * (i + 1)], &k[n_const * i..n_const * (i + 1)]);
        let (stated, nodes) = crate::integral::length_parts(free, k);
        let target = if free { stated[0] * v[2 * m] + stated[1] } else { stated[0] };
        r[i] = crate::integral::length(&nodes, &v[..2 * m]) - target;
    }
}

fn spline_length_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    let (m, free) = crate::integral::length_widths(n_par);
    for i in 0..n {
        let (v, k) = (&v[n_par * i..n_par * (i + 1)], &k[n_const * i..n_const * (i + 1)]);
        let row = &mut j[n_par * i..n_par * (i + 1)];
        row.fill(0.0);
        let (stated, nodes) = crate::integral::length_parts(free, k);
        crate::integral::length_grad(&nodes, &v[..2 * m], 1.0, &mut row[..2 * m]);
        if free {
            row[2 * m] = -stated[0];
        }
    }
}

/// A circle osculating a curve written in the language: `(u, θ…, cx, cy, r)` — the three rows
/// of `spline_curvature`, with `C`, `C'`, `C''` and `C'''` from the definition's tapes, or from
/// its block's Taylor orders (`locus::higher_orders`).  A trace whose block has a row with no
/// Taylor form has no second derivative to give, so its slot is `refused`.
pub fn curve_curvature_kernel(n_theta: usize, n_const: usize, body: u8, formed: bool) -> Kernel {
    let (name, res, jac): (&'static str, KernelFn, KernelFn) = match body {
        TRACE => ("trace_curvature", curve_curvature_res::<TRACE>, curve_curvature_jac::<TRACE, NARROW>),
        ENVELOPE if wide(n_theta) => ("envelope_curvature", curve_curvature_res::<ENVELOPE>, curve_curvature_jac::<ENVELOPE, WIDE>),
        ENVELOPE => ("envelope_curvature", curve_curvature_res::<ENVELOPE>, curve_curvature_jac::<ENVELOPE, NARROW>),
        EXTREMAL => ("extremal_curvature", curve_curvature_res::<EXTREMAL>, curve_curvature_jac::<EXTREMAL, NARROW>),
        DEVELOPED => ("developed_curvature", curve_curvature_res::<DEVELOPED>, curve_curvature_jac::<DEVELOPED, NARROW>),
        _ => ("curve_curvature", curve_curvature_res::<FORMULA>, curve_curvature_jac::<FORMULA, NARROW>),
    };
    let (res, jac): (KernelFn, KernelFn) = if formed { (res, jac) } else { (refused_res, refused_jac) };
    Kernel {
        name,
        n_res: 3,
        n_par: 1 + n_theta + 3,
        n_const,
        degree: 1,
        res,
        jac,
        const_jac: None,
        form: None,
    }
}

/* -- linear kernels: r = J v with a constant J ----------------------------- */

fn lin_res(n: usize, v: &[f64], j: &'static [f64], n_res: usize, n_par: usize, r: &mut [f64]) {
    for i in 0..n {
        let vv = &v[i * n_par..(i + 1) * n_par];
        for t in 0..n_res {
            let mut s = 0.0;
            for c in 0..n_par {
                s += j[t * n_par + c] * vv[c];
            }
            r[i * n_res + t] = s;
        }
    }
}

fn lin_jac(n: usize, j: &'static [f64], out: &mut [f64]) {
    let sz = j.len();
    for i in 0..n {
        out[i * sz..(i + 1) * sz].copy_from_slice(j);
    }
}

/// A line's length, floored.  A line whose endpoints have collapsed has no direction; dividing
/// by its length would put a NaN in the residual vector, and a NaN reads as "no error" at every
/// max we take downstream — the sketch would be reported solved on iteration zero.  The floor
/// keeps the residual finite (a degenerate line is at distance 0 from everything, so the error is
/// the whole target) and the Jacobian large, which is what pushes the endpoints back apart.
pub const MIN_LINE_LEN: f64 = 1e-12;

pub(crate) fn line_len(dx: f64, dy: f64) -> f64 {
    dx.dhypot(dy).max(MIN_LINE_LEN)
}

/// Jacobian of C/L from dC and dL — the quotient rule, shared by the signed distance-to-a-line
/// kernels.
fn ratio_jac(dc: &[f64], dl: &[f64], l: f64, c: f64, j: &mut [f64]) {
    let f = c / (l * l);
    for t in 0..dc.len() {
        j[t] = dc[t] / l - f * dl[t];
    }
}

/// `r = J v` with a compile-time constant J: the residual, the Jacobian and the shapes all
/// derive from J, exactly as in the reference `linear_kernel`.
macro_rules! linear_kernel {
    ($name:ident, $nres:expr, $npar:expr, [$($x:expr),*]) => {
        pub mod $name {
            pub const J: &[f64] = &[$($x as f64),*];
            pub fn res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
                super::lin_res(n, v, J, $nres, $npar, r)
            }
            pub fn jac(n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
                super::lin_jac(n, J, j)
            }
        }
    };
}

// (px,py,qx,qy)
linear_kernel!(coincident, 2, 4, [1, 0, -1, 0, 0, 1, 0, -1]);
// (px,py,ax,ay,bx,by)
linear_kernel!(midpoint, 2, 6, [2, 0, -1, 0, -1, 0, 0, 2, 0, -1, 0, -1]);
// (ax,ay,bx,by): ay - by
linear_kernel!(horizontal, 1, 4, [0, 1, 0, -1]);
// (ax,ay,bx,by): ax - bx
linear_kernel!(vertical, 1, 4, [1, 0, -1, 0]);
// (r1,r2)
linear_kernel!(equal_radius, 1, 2, [1, -1]);

/* -- point / point --------------------------------------------------------- */

/* The geometry each dimension measures, written once for the two forms that measure it: the
 * number it is compared against may be stated (a constant) or free (a column), and that is the
 * only difference between a kernel and its free twin — see `expr::Free`. */

/// |p-q|², from (px,py,qx,qy).
#[inline]
fn dist_sq(v: &[f64]) -> f64 {
    let (dx, dy) = (v[0] - v[2], v[1] - v[3]);
    dx * dx + dy * dy
}

/// Its gradient in those four columns.
#[inline]
fn dist_sq_jac(v: &[f64], j: &mut [f64]) {
    let dx = 2.0 * (v[0] - v[2]);
    let dy = 2.0 * (v[1] - v[3]);
    j[0] = dx;
    j[1] = dy;
    j[2] = -dx;
    j[3] = -dy;
}

/// (px,py,qx,qy), K = (d): |p-q|² - d²
fn distance_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = dist_sq(&v[4 * i..]) - k[i] * k[i];
    }
}

fn distance_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 4 * i;
        dist_sq_jac(&v[o..], &mut j[o..o + 4]);
    }
}

/// (px,py,qx,qy), K = (d): the run from p to q across the page, signed — (qx - px) - d.
/// Nothing is squared and nothing is divided, so the Jacobian below is a constant: this is the
/// best-conditioned row in the system, and it stays that way with the two points one directly
/// above the other, which is exactly the pose someone reaches for a horizontal dimension in.
/// The sign is the price: negating `d` moves the second point across, as it does for the other
/// dimensions written as a signed distance.
fn ordinate_u_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 4 * i;
        r[i] = v[o + 2] - v[o] - k[i];
    }
}

/// And the rise: (qy - py) - d.
fn ordinate_v_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 4 * i;
        r[i] = v[o + 3] - v[o + 1] - k[i];
    }
}

static ORDINATE_U_J: &[f64] = &[-1.0, 0.0, 1.0, 0.0];
static ORDINATE_V_J: &[f64] = &[0.0, -1.0, 0.0, 1.0];

fn ordinate_u_jac(n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
    lin_jac(n, ORDINATE_U_J, j)
}

fn ordinate_v_jac(n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
    lin_jac(n, ORDINATE_V_J, j)
}

/// (px,py), K = (tx,ty,w): the soft drag target
fn drag_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let (o, ko) = (2 * i, 3 * i);
        r[2 * i] = k[ko + 2] * (v[o] - k[ko]);
        r[2 * i + 1] = k[ko + 2] * (v[o + 1] - k[ko + 1]);
    }
}

fn drag_jac(n: usize, _v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let w = k[3 * i + 2];
        let o = 4 * i;
        j[o] = w;
        j[o + 1] = 0.0;
        j[o + 2] = 0.0;
        j[o + 3] = w;
    }
}

/// (x,y,z), K = (tx,ty,w, right, up, out, depth): the soft drag target of a point in space, which
/// the eye sees at (right·X, up·X), and a third row `SEEN_DEPTH` as weak holding it at the depth
/// along the line of sight it was taken hold at.  Free, it keeps that depth outright — as a lone
/// point's minimum-norm step would, and a plane's origin's, tied to its axes, would not; held to
/// a line or a sphere, it slides, the two rows across the picture plane outweighing the third.
fn drag_seen_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let (x, k) = (&v[3 * i..3 * i + 3], &k[13 * i..13 * i + 13]);
        let (right, up, out) = (&k[3..6], &k[6..9], &k[9..12]);
        let dot = |d: &[f64]| d[0] * x[0] + d[1] * x[1] + d[2] * x[2];
        r[3 * i] = k[2] * (dot(right) - k[0]);
        r[3 * i + 1] = k[2] * (dot(up) - k[1]);
        r[3 * i + 2] = SEEN_DEPTH * k[2] * (dot(out) - k[12]);
    }
}

fn drag_seen_jac(n: usize, _v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let k = &k[13 * i..13 * i + 13];
        for c in 0..3 {
            j[9 * i + c] = k[2] * k[3 + c];
            j[9 * i + 3 + c] = k[2] * k[6 + c];
            j[9 * i + 6 + c] = SEEN_DEPTH * k[2] * k[9 + c];
        }
    }
}

/// How weakly a point dragged where it is seen is held at its depth, against the two rows that
/// put it under the pointer.
const SEEN_DEPTH: f64 = 1e-3;

/* -- line orientation ------------------------------------------------------ */
/* (a1x,a1y,b1x,b1y,a2x,a2y,b2x,b2y) */

#[inline]
fn dirs(v: &[f64]) -> (f64, f64, f64, f64) {
    (v[2] - v[0], v[3] - v[1], v[6] - v[4], v[7] - v[5])
}

/// The two lines' unit directions, `â` and `b̂`, and the floored lengths they were divided by.
#[inline]
fn units(v: &[f64]) -> ([f64; 2], [f64; 2], f64, f64) {
    let (d1x, d1y, d2x, d2y) = dirs(v);
    let (la, lb) = (line_len(d1x, d1y), line_len(d2x, d2y));
    ([d1x / la, d1y / la], [d2x / lb, d2y / lb], la, lb)
}

/// The sine of the angle from the first line's direction to the second's, `â × b̂`, and its
/// gradient in (a1, b1, a2, b2): `cos3`'s rationale in the sheet.  **Read by direction, never
/// by length** (#479): the raw `a × b` holds wherever either line has no length, so a side of a
/// figure shrunk to a point satisfied every `parallel` on it; `â × b̂` is the sine whatever the
/// lengths, and a shrinking line is no nearer a root.  Degree 0.  Each half of the gradient is
/// `∂(â × b̂)/∂â` taken across `â` (the unit's derivative is `(I − â âᵀ)/|a|`), so a line's
/// gradient carries 1/its length and none along itself.
fn sin2(v: &[f64], j: &mut [f64]) -> f64 {
    let (ah, bh, la, lb) = units(v);
    let sn = ah[0] * bh[1] - ah[1] * bh[0];
    let ga = [(bh[1] - sn * ah[0]) / la, (-bh[0] - sn * ah[1]) / la];
    let gb = [(-ah[1] - sn * bh[0]) / lb, (ah[0] - sn * bh[1]) / lb];
    spread(ga, gb, j);
    sn
}

/// The cosine of the angle between the two lines' directions, `â · b̂`, and its gradient:
/// `cos3` in the sheet, and `sin2`'s rationale.  Degree 0.
fn cos2(v: &[f64], j: &mut [f64]) -> f64 {
    let (ah, bh, la, lb) = units(v);
    let cs = ah[0] * bh[0] + ah[1] * bh[1];
    let ga = [(bh[0] - cs * ah[0]) / la, (bh[1] - cs * ah[1]) / la];
    let gb = [(ah[0] - cs * bh[0]) / lb, (ah[1] - cs * bh[1]) / lb];
    spread(ga, gb, j);
    cs
}

/// A row's gradient in each line's direction laid over its eight columns: each line's first
/// end carries the negation of its second.
#[inline]
fn spread(ga: [f64; 2], gb: [f64; 2], j: &mut [f64]) {
    j[..8].copy_from_slice(&[-ga[0], -ga[1], ga[0], ga[1], -gb[0], -gb[1], gb[0], gb[1]]);
}

/// `â × b̂ = 0` (`sin2`).
fn parallel_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 8];
    for i in 0..n {
        r[i] = sin2(&v[8 * i..], &mut g);
    }
}

fn parallel_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        sin2(&v[o..], &mut j[o..o + 8]);
    }
}

/// `â · b̂ = 0` (`cos2`).
fn perpendicular_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 8];
    for i in 0..n {
        r[i] = cos2(&v[8 * i..], &mut g);
    }
}

fn perpendicular_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        cos2(&v[o..], &mut j[o..o + 8]);
    }
}

/// The dot and the cross of the two directions — the two components an angle is read from.
#[inline]
fn dot_cross(v: &[f64]) -> (f64, f64) {
    let (d1x, d1y, d2x, d2y) = dirs(v);
    (d1x * d2x + d1y * d2y, d1x * d2y - d1y * d2x)
}

/// An angle difference brought back to within half a turn: the gap between two bearings, with no
/// lap in it.
///
/// Subtracting the nearest whole turn, rather than taking a remainder and folding it: `rem_euclid`
/// is `fmod`, whose argument reduction costs more the further out the angle is, and a stated
/// dimension is under no obligation to be within one lap of the pose (`u + phase` over a cycle of
/// teeth is several).  This is flat at any magnitude.
///
/// At exactly half a turn `round` goes away from zero, so this is odd there — `+π ↦ −π` and
/// `−π ↦ +π` — where folding a remainder would answer `+π` to both.  It is the one input whose
/// sign is not determined by the arithmetic that produced it, and it is the pose farthest from
/// the solution: the magnitude is π either way, both directions out of it are equally good, and
/// nothing downstream reads the sign for anything but which way to turn first.  Worth knowing
/// before assuming this and a placement wrap (`callout::wrap`) may be exchanged: they agree
/// everywhere else and disagree here.
#[inline]
fn wrap_turn(a: f64) -> f64 {
    const TURN: f64 = 2.0 * std::f64::consts::PI;
    a - TURN * (a * (1.0 / TURN)).round()
}

/// `wrap(atan2(cross, dot) − θ)`: zero exactly when the angle from l1's direction to l2's is θ,
/// on the full turn and not merely mod half of one — see `CKind::Angle` for why that is the
/// statement.
///
/// The residual is the angular gap itself, so it carries no power of length at all: degree 0,
/// judged in absolute radians, and its gradient carries 1/length — which is exactly what
/// `extent^(degree − 1)` says of it.  The wrap's cut sits at the pose farthest from the
/// solution, where the residual is at its largest, so a descent runs away from it rather than
/// across it.
#[inline]
fn angle_gap(v: &[f64], theta: f64) -> f64 {
    let (dot, cross) = dot_cross(v);
    wrap_turn(cross.datan2(dot) - theta)
}

/// Its gradient in the eight direction columns.
///
/// The gap is a *difference* of two bearings — `atan2(d2) − atan2(d1)` — so each line's four
/// columns see only its own direction: `∂/∂d1 = (d1y, −d1x)/|d1|²` and `∂/∂d2 = (−d2y, d2x)/|d2|²`,
/// with each line's first endpoint carrying the negation of its second.  Written as one quotient
/// over `dot² + cross²` the two lengths appear to be coupled and every slot needs a division;
/// they are not, and `|d2|²` cancels out of the first four slots as `|d1|²` does out of the last
/// four.  So the eight entries are four numbers and their negations, at two reciprocals.
///
/// Each `|dᵢ|²` is floored at `MIN_LINE_LEN` *squared*, so it gives out at exactly the line
/// length `line_len` gives out at and for the same reason: a collapsed line would otherwise put a
/// NaN where the solver reads "no error".  Both halves of that matter.  Flooring the two lines
/// separately is what makes the guard a statement about a line at all — one floor over the
/// product clamps `|d1|²|d2|²`, a length to the *fourth* power, and so bites at a line a million
/// times longer than `MIN_LINE_LEN` names.  Squaring the constant is the rest of it: below the
/// floor the gradient decays instead of growing, which is the opposite of what `MIN_LINE_LEN` is
/// for, so the floor belongs where the length it is named for actually runs out.
#[inline]
fn angle_gap_jac(v: &[f64], j: &mut [f64]) {
    const MIN_LEN_SQ: f64 = MIN_LINE_LEN * MIN_LINE_LEN;
    let (d1x, d1y, d2x, d2y) = dirs(v);
    let i1 = 1.0 / (d1x * d1x + d1y * d1y).max(MIN_LEN_SQ);
    let i2 = 1.0 / (d2x * d2x + d2y * d2y).max(MIN_LEN_SQ);
    let (ax, ay) = (-d1y * i1, d1x * i1);
    let (bx, by) = (d2y * i2, -d2x * i2);
    j[0] = ax;
    j[1] = ay;
    j[2] = -ax;
    j[3] = -ay;
    j[4] = bx;
    j[5] = by;
    j[6] = -bx;
    j[7] = -by;
}

/// K = (theta): the directed angle from l1 to l2 is theta, mod a full turn
fn angle_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = angle_gap(&v[8 * i..], k[i]);
    }
}

fn angle_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        angle_gap_jac(&v[o..], &mut j[o..o + 8]);
    }
}

fn equal_length_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let (d1x, d1y, d2x, d2y) = dirs(&v[8 * i..8 * i + 8]);
        r[i] = d1x * d1x + d1y * d1y - d2x * d2x - d2y * d2y;
    }
}

fn equal_length_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let (d1x, d1y, d2x, d2y) = dirs(&v[8 * i..8 * i + 8]);
        let o = 8 * i;
        j[o] = -2.0 * d1x;
        j[o + 1] = -2.0 * d1y;
        j[o + 2] = 2.0 * d1x;
        j[o + 3] = 2.0 * d1y;
        j[o + 4] = 2.0 * d2x;
        j[o + 5] = 2.0 * d2y;
        j[o + 6] = -2.0 * d2x;
        j[o + 7] = -2.0 * d2y;
    }
}

/* -- incidence ------------------------------------------------------------- */

/// (px,py,ax,ay,bx,by): `point_line_distance`'s signed distance held at none, degree 1.  **Along
/// the line's unit direction** (#495): the raw `(b − a) × (p − a)` held for every point once the
/// line's ends met, and its gradient shrank with the line, so a solve closed the gap by shrinking
/// the line rather than by carrying the point onto it.
fn point_on_line_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = point_line_gap(&v[6 * i..]);
    }
}

/// (px,py,cx,cy,r): |p-c|² - r²
fn point_on_circle_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        let (ux, uy) = (v[o] - v[o + 2], v[o + 1] - v[o + 3]);
        r[i] = ux * ux + uy * uy - v[o + 4] * v[o + 4];
    }
}

fn point_on_circle_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        let (ux, uy) = (v[o] - v[o + 2], v[o + 1] - v[o + 3]);
        j[o] = 2.0 * ux;
        j[o + 1] = 2.0 * uy;
        j[o + 2] = -2.0 * ux;
        j[o + 3] = -2.0 * uy;
        j[o + 4] = -2.0 * v[o + 4];
    }
}

/* -- radii ----------------------------------------------------------------- */

const RADIUS_J: &[f64] = &[1.0];

fn radius_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = v[i] - k[i];
    }
}

fn radius_jac(n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        j[i] = 1.0;
    }
}

/* -- tangency -------------------------------------------------------------- */

/// The signed gap from the line through a,b to c, positive to its left, from
/// (ax,ay,bx,by,cx,cy,r), and its gradient in those columns (the radius's is nil).
#[inline]
fn line_centre_gap(v: &[f64]) -> (f64, [f64; 7]) {
    let (dx, dy) = (v[2] - v[0], v[3] - v[1]);
    let (wx, wy) = (v[4] - v[0], v[5] - v[1]);
    let l = line_len(dx, dy);
    let c = dx * wy - dy * wx;
    let dc = [dy - wy, wx - dx, wy, -wx, -dy, dx, 0.0];
    let dl = [-dx / l, -dy / l, dx / l, dy / l, 0.0, 0.0, 0.0];
    let mut g = [0.0; 7];
    ratio_jac(&dc, &dl, l, c, &mut g);
    (c / l, g)
}

/// (ax,ay,bx,by,cx,cy,r), K = (side): cross(b-a, c-a)/|b-a| - side*r
fn tangent_line_circle_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        r[i] = line_centre_gap(&v[o..]).0 - k[i] * v[o + 6];
    }
}

fn tangent_line_circle_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        j[o..o + 7].copy_from_slice(&line_centre_gap(&v[o..]).1);
        j[o + 6] = -k[i]; // the radius column is not part of the ratio
    }
}

/// (ax,ay,bx,by,cx,cy,r): |gap| - r, the tangency that names no side — the magnitude form, as
/// `point_line_magnitude` is a distance's: a circle on either side touches, the start says which,
/// and no negative radius does.
fn tangent_line_circle_magnitude_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        r[i] = line_centre_gap(&v[o..]).0.abs() - v[o + 6];
    }
}

fn tangent_line_circle_magnitude_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        let (gap, d) = line_centre_gap(&v[o..]);
        let s = side_of(gap);
        for (x, d) in j[o..o + 7].iter_mut().zip(d) {
            *x = s * d;
        }
        j[o + 6] = -1.0;
    }
}

/// (c1x,c1y,r1,c2x,c2y,r2), K = (sign): +1 external, -1 internal
fn tangent_circle_circle_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 6 * i;
        let (ux, uy) = (v[o] - v[o + 3], v[o + 1] - v[o + 4]);
        let rr = v[o + 2] + k[i] * v[o + 5];
        r[i] = ux * ux + uy * uy - rr * rr;
    }
}

fn tangent_circle_circle_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 6 * i;
        let (ux, uy) = (v[o] - v[o + 3], v[o + 1] - v[o + 4]);
        let rr = v[o + 2] + k[i] * v[o + 5];
        j[o] = 2.0 * ux;
        j[o + 1] = 2.0 * uy;
        j[o + 2] = -2.0 * rr;
        j[o + 3] = -2.0 * ux;
        j[o + 4] = -2.0 * uy;
        j[o + 5] = -2.0 * rr * k[i];
    }
}

/// (px,py,cx,cy,ax,ay,bx,by): `(p − c)·(b − a)/|b − a|`, how far the radius to the contact runs
/// along the line — a signed distance, degree 1.  **Along the line's unit direction** (#479): the
/// unnormalised `(p − c)·(b − a)` held for every contact once the line's ends met, so a run
/// tangent at both ends had a root with both at the crossing of its two rounds; divided by the
/// line's length it is the radius's own component, nil only where the radius is square to the
/// line.
fn tangent_arc_line_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        let (dx, dy) = (v[o + 6] - v[o + 4], v[o + 7] - v[o + 5]);
        r[i] = ((v[o] - v[o + 2]) * dx + (v[o + 1] - v[o + 3]) * dy) / line_len(dx, dy);
    }
}

fn tangent_arc_line_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        let (ux, uy) = (v[o] - v[o + 2], v[o + 1] - v[o + 3]);
        let (dx, dy) = (v[o + 6] - v[o + 4], v[o + 7] - v[o + 5]);
        let l = line_len(dx, dy);
        let dc = [dx, dy, -dx, -dy, -ux, -uy, ux, uy];
        let dl = [0.0, 0.0, 0.0, 0.0, -dx / l, -dy / l, dx / l, dy / l];
        ratio_jac(&dc, &dl, l, ux * dx + uy * dy, &mut j[o..o + 8]);
    }
}

/* -- symmetry -------------------------------------------------------------- */

/// (px,py,qx,qy,ax,ay,bx,by): p and q mirror each other across the line a->b.  Two residuals,
/// read across and along the line's unit direction `û`: the midpoint lies on the line,
/// `û × (p + q − 2a)` (the sum rather than the midpoint, to avoid the halving), and p->q is
/// perpendicular to it, `(q − p) · û`.  Both are lengths, degree 1, as `symmetric3`'s are.  Over
/// the raw `b − a` both held for every pair once the line's ends met (#495).
fn symmetric_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let s = Mirror::of(&v[8 * i..]);
        r[2 * i] = (s.dx * s.my - s.dy * s.mx) / s.l;
        r[2 * i + 1] = (s.ex * s.dx + s.ey * s.dy) / s.l;
    }
}

fn symmetric_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let jo = 16 * i;
        let Mirror { dx, dy, mx, my, ex, ey, l } = Mirror::of(&v[8 * i..]);
        let dl = [0.0, 0.0, 0.0, 0.0, -dx / l, -dy / l, dx / l, dy / l];
        let across = [-dy, dx, -dy, dx, 2.0 * dy - my, mx - 2.0 * dx, my, -mx];
        let along = [-dx, -dy, dx, dy, -ex, -ey, ex, ey];
        ratio_jac(&across, &dl, l, dx * my - dy * mx, &mut j[jo..jo + 8]);
        ratio_jac(&along, &dl, l, ex * dx + ey * dy, &mut j[jo + 8..jo + 16]);
    }
}

/// What `symmetric`'s rows read of its columns: the line's `b − a` and its floored length, twice
/// the midpoint from its first end, and `q − p`.
struct Mirror {
    dx: f64,
    dy: f64,
    mx: f64,
    my: f64,
    ex: f64,
    ey: f64,
    l: f64,
}

impl Mirror {
    #[inline]
    fn of(v: &[f64]) -> Mirror {
        let (dx, dy) = (v[6] - v[4], v[7] - v[5]);
        Mirror {
            dx,
            dy,
            mx: v[0] + v[2] - 2.0 * v[4],
            my: v[1] + v[3] - 2.0 * v[5],
            ex: v[2] - v[0],
            ey: v[3] - v[1],
            l: line_len(dx, dy),
        }
    }
}

/// The signed perpendicular distance from l2's first endpoint to l1's infinite line, from
/// (a1x,a1y,b1x,b1y,a2x,a2y,b2x,b2y).
#[inline]
fn parallel_gap(v: &[f64]) -> f64 {
    let (d1x, d1y) = (v[2] - v[0], v[3] - v[1]);
    let (wx, wy) = (v[4] - v[0], v[5] - v[1]);
    (d1x * wy - d1y * wx) / line_len(d1x, d1y)
}

/// Its gradient in those eight columns.
#[inline]
fn parallel_gap_jac(v: &[f64], j: &mut [f64]) {
    let (d1x, d1y) = (v[2] - v[0], v[3] - v[1]);
    let (wx, wy) = (v[4] - v[0], v[5] - v[1]);
    let l = line_len(d1x, d1y);
    let c = d1x * wy - d1y * wx;
    let dc = [d1y - wy, wx - d1x, wy, -wx, -d1y, d1x, 0.0, 0.0];
    let dl = [-d1x / l, -d1y / l, d1x / l, d1y / l, 0.0, 0.0, 0.0, 0.0];
    ratio_jac(&dc, &dl, l, c, j);
}

/// (a1x,a1y,b1x,b1y,a2x,a2y,b2x,b2y), K = (d): signed perpendicular distance from l2's first
/// endpoint to l1's infinite line.  It does NOT make them parallel.
fn parallel_distance_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = parallel_gap(&v[8 * i..]) - k[i];
    }
}

fn parallel_distance_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        parallel_gap_jac(&v[o..], &mut j[o..o + 8]);
    }
}

/// The signed perpendicular distance from p to the infinite line through a,b, positive to the
/// left of a→b, from (px,py,ax,ay,bx,by).
#[inline]
fn point_line_gap(v: &[f64]) -> f64 {
    let (dx, dy) = (v[4] - v[2], v[5] - v[3]);
    let (wx, wy) = (v[0] - v[2], v[1] - v[3]);
    (dx * wy - dy * wx) / line_len(dx, dy)
}

/// Its gradient in those six columns.
#[inline]
fn point_line_gap_jac(v: &[f64], j: &mut [f64]) {
    let (dx, dy) = (v[4] - v[2], v[5] - v[3]);
    let (wx, wy) = (v[0] - v[2], v[1] - v[3]);
    let l = line_len(dx, dy);
    let c = dx * wy - dy * wx;
    let dc = [-dy, dx, dy - wy, wx - dx, wy, -wx];
    let dl = [0.0, 0.0, -dx / l, -dy / l, dx / l, dy / l];
    ratio_jac(&dc, &dl, l, c, j);
}

/// (px,py,ax,ay,bx,by), K = (d): signed perpendicular distance from p to the infinite line
/// through a,b, positive to the left of a→b.
fn point_line_distance_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = point_line_gap(&v[6 * i..]) - k[i];
    }
}

fn point_line_distance_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 6 * i;
        point_line_gap_jac(&v[o..], &mut j[o..o + 6]);
    }
}

/* -- the magnitude forms ----------------------------------------------------
 *
 * **A distance from a line is a magnitude** (spec §9.2, issue #48, item 4): `p distance(12) l`
 * says p is 12 from l and says nothing about which side, so *both* sides are solutions and the
 * seed picks between them, which is what a seed is for (P3) and what every other sketcher does.
 * The signed kernels above are what a statement that *pins* a side compiles to, the sign coming
 * from the word rather than from a minus somebody had to work out.
 *
 * `|g| − d` and **not** the squared form `g² − d²` that `distance` uses between two points.
 * Squared, the gradient is `2g·∂g` and vanishes where g does — and `distance(0)` from a line is
 * an idiom a drawing writes (a point on the axis, repeated thirty times over in one
 * cylinder), which squared is a double root with no gradient at all: rank deficient, reported
 * over-constrained, a freedom that is not there.  The absolute value keeps the signed form's
 * degree and conditioning — its Jacobian is `±∂g`, a unit-length row wherever the point is — at
 * the price of a crease at g = 0, which is the boundary *between* the two sides and the one
 * place a solve should not be walking through anyway.
 */

/// Which way the gap runs, as a multiplier: at exactly zero it counts as the left, so the
/// gradient never vanishes and a point seeded on the line still knows which way to move.
#[inline]
fn side_of(g: f64) -> f64 {
    if g < 0.0 {
        -1.0
    } else {
        1.0
    }
}

/// (px,py,ax,ay,bx,by), K = (d): |g| − d, g the perpendicular distance from p to the line.
fn point_line_magnitude_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = point_line_gap(&v[6 * i..]).abs() - k[i];
    }
}

fn point_line_magnitude_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 6 * i;
        let s = side_of(point_line_gap(&v[o..]));
        point_line_gap_jac(&v[o..], &mut j[o..o + 6]);
        for x in &mut j[o..o + 6] {
            *x *= s;
        }
    }
}

/// (px,py,ax,ay,bx,by,a), K = (m,c): |g| − d, d = m*a + c
fn point_line_magnitude_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        r[i] = point_line_gap(&v[o..]).abs() - free_dim(v, k, i, o + 6).0;
    }
}

fn point_line_magnitude_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        let s = side_of(point_line_gap(&v[o..]));
        point_line_gap_jac(&v[o..], &mut j[o..o + 6]);
        for x in &mut j[o..o + 6] {
            *x *= s;
        }
        j[o + 6] = -k[2 * i];
    }
}

/// (a1x,a1y,b1x,b1y,a2x,a2y,b2x,b2y), K = (d): |g| − d, g the gap from l2's first endpoint to
/// l1's infinite line.  It does NOT make them parallel, any more than the signed form does.
fn parallel_magnitude_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = parallel_gap(&v[8 * i..]).abs() - k[i];
    }
}

fn parallel_magnitude_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        let s = side_of(parallel_gap(&v[o..]));
        parallel_gap_jac(&v[o..], &mut j[o..o + 8]);
        for x in &mut j[o..o + 8] {
            *x *= s;
        }
    }
}

/// (a1x,a1y,b1x,b1y,a2x,a2y,b2x,b2y,a), K = (m,c): |g| − d, d = m*a + c
fn parallel_magnitude_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        r[i] = parallel_gap(&v[o..]).abs() - free_dim(v, k, i, o + 8).0;
    }
}

fn parallel_magnitude_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        let s = side_of(parallel_gap(&v[o..]));
        parallel_gap_jac(&v[o..], &mut j[o..o + 8]);
        for x in &mut j[o..o + 8] {
            *x *= s;
        }
        j[o + 8] = -k[2 * i];
    }
}

/// (r1,r2), K = (d): r2 - r1 - d, the radial gap between two concentric circles.
const ANNULAR_DISTANCE_J: &[f64] = &[-1.0, 1.0];

fn annular_distance_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = v[2 * i + 1] - v[2 * i] - k[i];
    }
}

fn annular_distance_jac(n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
    lin_jac(n, ANNULAR_DISTANCE_J, j)
}

/* -- parametric curves ----------------------------------------------------- */
/*
 * The two contact kernels.  Both are written against the basis alone — the values `b`, the
 * first derivatives `d` and the second derivatives `dd` of the `SPAN_N` functions that are
 * non-zero at t — so they say nothing about the curve beyond that it is a linear combination of
 * its control points.  Their column counts are sized from `SPAN_N`, so a second degree costs a
 * kernel pair and a `CKind` that selects it; a second curve family of the same degree costs
 * neither.
 *
 * The curve's columns are one span's control points, `SPAN_N` of them, whichever span t is in;
 * the span itself is chosen at compile time and carried in `Sketch::topology_key`.  The local
 * knot window and its control points' weights (`curve::weigh`) are the constants.
 */

use crate::curve::{self, SPAN_C, SPAN_K, SPAN_N};

/// One span evaluated at t: the basis, and the curve point and derivatives its control points
/// give.  Both kernels' residual and Jacobian need some part of this, and they differ only in
/// where their columns put t and the control points — which is the whole of what makes them two
/// kernels rather than one.
struct Span {
    b: [f64; SPAN_N],
    d: [f64; SPAN_N],
    dd: [f64; SPAN_N],
    d3: [f64; SPAN_N],
    p: (f64, f64),
    d1: (f64, f64),
    d2: (f64, f64),
    d3v: (f64, f64),
}

/// `v` is one instance's columns; `t` and `ctrl` are the offsets into it of the parameter and of
/// the first control point.
fn span_frame(v: &[f64], t: usize, ctrl: usize, k: &[f64; SPAN_C]) -> Span {
    let mut f = Span {
        b: [0.0; SPAN_N],
        d: [0.0; SPAN_N],
        dd: [0.0; SPAN_N],
        d3: [0.0; SPAN_N],
        p: (0.0, 0.0),
        d1: (0.0, 0.0),
        d2: (0.0, 0.0),
        d3v: (0.0, 0.0),
    };
    let (knots, weights) = k.split_at(SPAN_K);
    curve::basis(v[t], knots.try_into().unwrap(), &mut f.b, &mut f.d, &mut f.dd, &mut f.d3);
    curve::weigh(weights.try_into().unwrap(), &mut f.b, &mut f.d, &mut f.dd, &mut f.d3);
    for a in 0..SPAN_N {
        let (x, y) = (v[ctrl + 2 * a], v[ctrl + 2 * a + 1]);
        f.p.0 += f.b[a] * x;
        f.p.1 += f.b[a] * y;
        f.d1.0 += f.d[a] * x;
        f.d1.1 += f.d[a] * y;
        f.d2.0 += f.dd[a] * x;
        f.d2.1 += f.dd[a] * y;
        f.d3v.0 += f.d3[a] * x;
        f.d3v.1 += f.d3[a] * y;
    }
    f
}

/// The i-th instance's local knot window and weights out of a block's constants.
#[inline]
fn span_knots(k: &[f64], i: usize) -> &[f64; SPAN_C] {
    k[SPAN_C * i..SPAN_C * (i + 1)].try_into().expect("a block's constants are SPAN_C per row")
}

/// Columns of `point_on_spline`: (px, py, t, c0x, c0y, ... c3x, c3y).
pub const N_PAR_ON_SPLINE: usize = 3 + 2 * SPAN_N;
/// Columns of `spline_tangent_line`: (t, c0x, c0y, ... c3x, c3y, ax, ay, bx, by).
pub const N_PAR_SPLINE_LINE: usize = 1 + 2 * SPAN_N + 4;

/// `r = p − C(t)`.  Two residuals against one new unknown: the net one equation a point lying
/// on a curve is worth.  A signed displacement, so degree 1.
fn point_on_spline_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = N_PAR_ON_SPLINE * i;
        let f = span_frame(&v[o..], 2, 3, span_knots(k, i));
        r[2 * i] = v[o] - f.p.0;
        r[2 * i + 1] = v[o + 1] - f.p.1;
    }
}

fn point_on_spline_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = N_PAR_ON_SPLINE * i;
        let jo = 2 * N_PAR_ON_SPLINE * i;
        let row1 = jo + N_PAR_ON_SPLINE;
        let f = span_frame(&v[o..], 2, 3, span_knots(k, i));
        for t in 0..2 * N_PAR_ON_SPLINE {
            j[jo + t] = 0.0;
        }
        j[jo] = 1.0;
        j[row1 + 1] = 1.0;
        j[jo + 2] = -f.d1.0;
        j[row1 + 2] = -f.d1.1;
        for a in 0..SPAN_N {
            j[jo + 3 + 2 * a] = -f.b[a];
            j[row1 + 4 + 2 * a] = -f.b[a];
        }
    }
}

/// Tangency of a curve and an infinite line, as one constraint owning one parameter: the point
/// at t lies on the line, and the curve's direction there is the line's.  Two residuals against
/// one new unknown, so the net one equation a tangency is worth.
///
/// It has to be one constraint.  Split into "a point is on the curve" and "the direction
/// matches" it would be two contacts with two parameters of their own, tangent to each other
/// only if something else made the parameters agree.
///
/// Both rows are divided by the line's length, which is what makes them mean something: row 0 is
/// then the distance from the contact to the line and row 1 is |C'| sin θ, both signed lengths,
/// so the kernel is degree 1.  Without the division a line whose endpoints had collapsed would
/// satisfy the pair exactly — a cross product with a zero vector is zero — and the solver is
/// perfectly happy to find that.  `line_len`'s floor is what keeps the residual finite and the
/// Jacobian large there, exactly as in the line/circle tangency.
///
/// (t, c0x, c0y ... c3x, c3y, ax, ay, bx, by)
fn spline_tangent_line_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = N_PAR_SPLINE_LINE * i;
        let l = o + 1 + 2 * SPAN_N;
        let f = span_frame(&v[o..], 0, 1, span_knots(k, i));
        let (dx, dy) = (v[l + 2] - v[l], v[l + 3] - v[l + 1]);
        let (wx, wy) = (f.p.0 - v[l], f.p.1 - v[l + 1]);
        let len = line_len(dx, dy);
        r[2 * i] = (dx * wy - dy * wx) / len;
        r[2 * i + 1] = (f.d1.0 * dy - f.d1.1 * dx) / len;
    }
}

fn spline_tangent_line_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let mut dc = [0.0f64; N_PAR_SPLINE_LINE];
    let mut dl = [0.0f64; N_PAR_SPLINE_LINE];
    for i in 0..n {
        let o = N_PAR_SPLINE_LINE * i;
        let l = o + 1 + 2 * SPAN_N;
        let jo = 2 * N_PAR_SPLINE_LINE * i;
        let row1 = jo + N_PAR_SPLINE_LINE;
        let f = span_frame(&v[o..], 0, 1, span_knots(k, i));
        let (tx, ty) = f.d1;
        let (dx, dy) = (v[l + 2] - v[l], v[l + 3] - v[l + 1]);
        let (wx, wy) = (f.p.0 - v[l], f.p.1 - v[l + 1]);
        let len = line_len(dx, dy);
        let ll = l - o; // first line column
        // |b - a| moves with the line's endpoints only
        for t in 0..N_PAR_SPLINE_LINE {
            dl[t] = 0.0;
        }
        dl[ll] = -dx / len;
        dl[ll + 1] = -dy / len;
        dl[ll + 2] = dx / len;
        dl[ll + 3] = dy / len;

        // row 0: cross(b - a, C(t) - a)
        for t in 0..N_PAR_SPLINE_LINE {
            dc[t] = 0.0;
        }
        dc[0] = dx * ty - dy * tx;
        for a in 0..SPAN_N {
            dc[1 + 2 * a] = -dy * f.b[a];
            dc[2 + 2 * a] = dx * f.b[a];
        }
        dc[ll] = dy - wy;
        dc[ll + 1] = wx - dx;
        dc[ll + 2] = wy;
        dc[ll + 3] = -wx;
        ratio_jac(&dc, &dl, len, dx * wy - dy * wx, &mut j[jo..jo + N_PAR_SPLINE_LINE]);

        // row 1: cross(C'(t), b - a)
        for t in 0..N_PAR_SPLINE_LINE {
            dc[t] = 0.0;
        }
        dc[0] = f.d2.0 * dy - f.d2.1 * dx;
        for a in 0..SPAN_N {
            dc[1 + 2 * a] = f.d[a] * dy;
            dc[2 + 2 * a] = -f.d[a] * dx;
        }
        dc[ll] = ty;
        dc[ll + 1] = -tx;
        dc[ll + 2] = -ty;
        dc[ll + 3] = tx;
        ratio_jac(&dc, &dl, len, tx * dy - ty * dx, &mut j[row1..row1 + N_PAR_SPLINE_LINE]);
    }
}


/// Columns of `spline_curvature`: (t, c0x, c0y ... c3x, c3y, cx, cy, r).
pub const N_PAR_SPLINE_CURVE: usize = 1 + 2 * SPAN_N + 3;

/// `cross(C', C'')`, floored.  It is the curve's turning, and the osculating circle's centre is
/// a whole `(C'·C')/turn` away along the normal — so where the curve does not turn there is no
/// finite circle to be had, and the floor keeps that as a very large residual rather than an
/// infinity.  Same bargain as `MIN_LINE_LEN`, for the same reason.
const MIN_TURN: f64 = 1e-12;

pub(crate) fn turn(k: f64) -> f64 {
    if k.abs() < MIN_TURN {
        MIN_TURN.copysign(if k == 0.0 { 1.0 } else { k })
    } else {
        k
    }
}

/// A circle that osculates the curve: it touches, shares the tangent, and bends by the same
/// amount — the circle a draughtsman would call the radius *of* the curve there.
///
/// Written as "the centre is the centre of curvature", which says all three at once and leaves
/// no branch to choose: that centre is `C + ((C'·C')/cross(C',C'')) · perp(C')`, and the first
/// two rows are the two components of `centre − C` minus that offset.  Placing the centre
/// exactly is what makes a `side` argument unnecessary — the sign of the turning already says
/// which way the curve bends.  The third row is the radius, so all three are signed lengths and
/// the kernel is degree 1.
///
/// Dividing by the turning rather than multiplying by it is load-bearing.  Multiplied through,
/// every row would vanish as `C'` did, and the solver could satisfy the constraint by bunching
/// the control points until the parameterisation collapsed instead of by bending the curve —
/// which it promptly does, given the freedom.  Divided, a collapsing curve leaves `centre − C`
/// standing at nearly the whole radius, and the residual pushes back.
///
/// Three residuals against one new unknown: net two, which is what an osculating circle costs.
/// It keeps the one degree of freedom it should — it can slide along the curve.
fn spline_curvature_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = N_PAR_SPLINE_CURVE * i;
        let c = o + 1 + 2 * SPAN_N;
        let f = span_frame(&v[o..], 0, 1, span_knots(k, i));
        let (tx, ty) = f.d1;
        let (dx, dy) = (v[c] - f.p.0, v[c + 1] - f.p.1);
        let g = (tx * tx + ty * ty) / turn(tx * f.d2.1 - ty * f.d2.0);
        r[3 * i] = dx + g * ty;
        r[3 * i + 1] = dy - g * tx;
        r[3 * i + 2] = line_len(dx, dy) - v[c + 2];
    }
}

fn spline_curvature_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = N_PAR_SPLINE_CURVE * i;
        let c = o + 1 + 2 * SPAN_N;
        let cc = c - o; // first circle column, relative to this instance
        let jo = 3 * N_PAR_SPLINE_CURVE * i;
        let (row1, row2) = (jo + N_PAR_SPLINE_CURVE, jo + 2 * N_PAR_SPLINE_CURVE);
        let f = span_frame(&v[o..], 0, 1, span_knots(k, i));
        let (tx, ty) = f.d1;
        let (sx, sy) = f.d2;
        let (ux, uy) = f.d3v;
        let (dx, dy) = (v[c] - f.p.0, v[c + 1] - f.p.1);
        let q = tx * tx + ty * ty;
        let kk = turn(tx * sy - ty * sx);
        let g = q / kk;
        let len = line_len(dx, dy);
        for s in 0..3 * N_PAR_SPLINE_CURVE {
            j[jo + s] = 0.0;
        }

        // t: C moves along C', C' along C'', and the turning along cross(C', C''')
        let dq = 2.0 * (tx * sx + ty * sy);
        let dg = (dq * kk - q * (tx * uy - ty * ux)) / (kk * kk);
        j[jo] = -tx + dg * ty + g * sy;
        j[row1] = -ty - dg * tx - g * sx;
        j[row2] = (dx * -tx + dy * -ty) / len;

        for a in 0..SPAN_N {
            // a control point moves C, C' and C'' at once, each by its own basis function
            let dgx = (2.0 * tx * f.d[a] * kk - q * (f.d[a] * sy - ty * f.dd[a])) / (kk * kk);
            let dgy = (2.0 * ty * f.d[a] * kk - q * (tx * f.dd[a] - f.d[a] * sx)) / (kk * kk);
            j[jo + 1 + 2 * a] = -f.b[a] + dgx * ty;
            j[jo + 2 + 2 * a] = dgy * ty + g * f.d[a];
            j[row1 + 1 + 2 * a] = -dgx * tx - g * f.d[a];
            j[row1 + 2 + 2 * a] = -f.b[a] - dgy * tx;
            j[row2 + 1 + 2 * a] = -dx * f.b[a] / len;
            j[row2 + 2 + 2 * a] = -dy * f.b[a] / len;
        }

        j[jo + cc] = 1.0;
        j[row1 + cc + 1] = 1.0;
        j[row2 + cc] = dx / len;
        j[row2 + cc + 1] = dy / len;
        j[row2 + cc + 2] = -1.0;
    }
}

/* -- dimensions written in terms of a free variable ------------------------ */
/*
 * A dimension whose number is not stated but *shared* — `a` on two of them, `a / 2` on a third —
 * has an unknown where its constant was.  These are the same kernels again with that one change:
 * the value comes off the end of the columns as `m * a + c` rather than out of the constants, and
 * `m` and `c` are what the constants now hold.  See `expr::Free` for why the tie is affine: one
 * column and two constants is the whole of what a fixed-width block can carry, and it is enough
 * for everything a draughtsman writes — the same length again, half of it, ten more than it.
 *
 * The free column always comes last, so `Constraint::params_on` appends it and needs to know
 * nothing else about which kernel it is feeding.
 */

/// The value the free column stands for, and how fast it moves with it.
#[inline]
fn free_dim(v: &[f64], k: &[f64], i: usize, at: usize) -> (f64, f64) {
    let (m, c) = (k[2 * i], k[2 * i + 1]);
    (m * v[at] + c, m)
}

/// (px,py,qx,qy,a), K = (m,c): |p-q|² - d², d = m*a + c.  A traced body's, whose `d` is given at
/// each reading: a sketch's, whose `d` is to be found, is `distance_found`.
fn distance_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        let (d, _) = free_dim(v, k, i, o + 4);
        r[i] = dist_sq(&v[o..]) - d * d;
    }
}

fn distance_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        let (d, m) = free_dim(v, k, i, o + 4);
        dist_sq_jac(&v[o..], &mut j[o..o + 4]);
        j[o + 4] = -2.0 * d * m;
    }
}

/// (px,py,qx,qy,a), K = (m,c): |p-q| - d, d = m*a + c, `d` the drawing's to find.  **Not**
/// squared: `|p-q|² = d²` holds at `-d` too, and no two points stand less than nothing apart.
/// Coincident, the points have no direction to part along, and `a` alone answers the row.
fn distance_found_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        r[i] = dist_sq(&v[o..]).sqrt() - free_dim(v, k, i, o + 4).0;
    }
}

fn distance_found_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        let half = 0.5 / dist_sq(&v[o..]).sqrt().max(MIN_LINE_LEN);
        dist_sq_jac(&v[o..], &mut j[o..o + 4]);
        for x in &mut j[o..o + 4] {
            *x *= half;
        }
        j[o + 4] = -k[2 * i];
    }
}

/// (px,py,qx,qy,a), K = (m,c): (qx - px) - (m*a + c)
fn ordinate_u_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        r[i] = v[o + 2] - v[o] - free_dim(v, k, i, o + 4).0;
    }
}

fn ordinate_u_free_jac(n: usize, _v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        j[o..o + 4].copy_from_slice(ORDINATE_U_J);
        j[o + 4] = -k[2 * i];
    }
}

/// (px,py,qx,qy,a), K = (m,c): (qy - py) - (m*a + c)
fn ordinate_v_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        r[i] = v[o + 3] - v[o + 1] - free_dim(v, k, i, o + 4).0;
    }
}

fn ordinate_v_free_jac(n: usize, _v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 5 * i;
        j[o..o + 4].copy_from_slice(ORDINATE_V_J);
        j[o + 4] = -k[2 * i];
    }
}

/// (a1x,a1y,b1x,b1y,a2x,a2y,b2x,b2y,a), K = (m,c): wrap(atan2(cross, dot) − θ), θ = m*a + c
fn angle_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        r[i] = angle_gap(&v[o..], free_dim(v, k, i, o + 8).0);
    }
}

fn angle_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        angle_gap_jac(&v[o..], &mut j[o..o + 8]);
        j[o + 8] = -k[2 * i];
    }
}

/// (a1x,a1y,b1x,b1y,a2x,a2y,b2x,b2y,a), K = (m,c): the signed gap, less m*a + c
fn parallel_distance_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        r[i] = parallel_gap(&v[o..]) - free_dim(v, k, i, o + 8).0;
    }
}

fn parallel_distance_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        parallel_gap_jac(&v[o..], &mut j[o..o + 8]);
        j[o + 8] = -k[2 * i];
    }
}

/// (px,py,ax,ay,bx,by,a), K = (m,c): the signed distance to the line, less m*a + c
fn point_line_distance_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        r[i] = point_line_gap(&v[o..]) - free_dim(v, k, i, o + 6).0;
    }
}

fn point_line_distance_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        point_line_gap_jac(&v[o..], &mut j[o..o + 6]);
        j[o + 6] = -k[2 * i];
    }
}

/// (r1,r2,a), K = (m,c): r2 - r1 - (m*a + c)
fn annular_distance_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 3 * i;
        r[i] = v[o + 1] - v[o] - free_dim(v, k, i, o + 2).0;
    }
}

fn annular_distance_free_jac(n: usize, _v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 3 * i;
        j[o..o + 2].copy_from_slice(ANNULAR_DISTANCE_J);
        j[o + 2] = -k[2 * i];
    }
}

/// (r,a), K = (m,c): r - (m*a + c)
fn radius_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 2 * i;
        r[i] = v[o] - free_dim(v, k, i, o + 1).0;
    }
}

fn radius_free_jac(n: usize, _v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 2 * i;
        j[o..o + 1].copy_from_slice(RADIUS_J);
        j[o + 1] = -k[2 * i];
    }
}

/* -- registry (order == kernel id, shared with the bindings) --------------- */

/* -- curves written in the language ------------------------------------------------
 *
 * One point on one curve: `p - C(u) = 0`, two residuals against the one parameter the contact
 * owns — the same bargain `point_on_spline` strikes, and the same net one equation.
 *
 * What differs is where `C` comes from.  A spline has a basis the kernel knows; a curve written
 * in the language is a pair of *expressions*, so the compiled tapes ride in the constraint's
 * constants and `tape::eval_flat` runs them.  The gradient that comes back is already in the
 * kernel's column order — the parameter, then every scalar the curve's arguments contribute —
 * because `Sketch::curve_vars` and `Constraint::params_on` are written against the same order.
 * So the tape's gradient *is* the Jacobian row, with nothing to rearrange.
 *
 * The constants are `[n_vars, len_x, len_y, x…, y…, values…]`: two tapes and whatever numbers
 * the instance was given, which the expressions read as constants and whose gradients are
 * computed and ignored.
 */

thread_local! {
    /// Scratch the tapes run in.  A kernel is a `fn` and cannot own state, and allocating per
    /// residual is the one thing the compile-to-plan seam exists to prevent.
    static CURVE_SCRATCH: std::cell::RefCell<crate::tape::Scratch> =
        std::cell::RefCell::new(crate::tape::Scratch::new());
}

/// Split a curve contact's constants into its two tapes and the numbers it was given.
fn curve_parts(k: &[f64]) -> (usize, &[f64], &[f64], &[f64]) {
    let n_vars = k[0] as usize;
    let (lx, ly) = (k[1] as usize, k[2] as usize);
    let x = &k[3..3 + lx];
    let y = &k[3 + lx..3 + lx + ly];
    (n_vars, x, y, &k[3 + lx + ly..])
}

/// The variable vector a tape is evaluated at: the parameter, then the curve's coordinates, then
/// its given numbers — the definition's own order.
fn curve_x(u: f64, theta: &[f64], values: &[f64], out: &mut [f64]) -> usize {
    out[0] = u;
    out[1..1 + theta.len()].copy_from_slice(theta);
    out[1 + theta.len()..1 + theta.len() + values.len()].copy_from_slice(values);
    1 + theta.len() + values.len()
}

/// A curve's **frame** at a contact, whichever way the definition places it: the point and its
/// first three derivatives in the parameter, and the gradient of the first three orders in the
/// outer columns `[u, θ…]`.  A formula gives all of it exactly (`tape::Series`); a trace gives
/// `C` to `C'''` exactly when asked for its higher orders (`locus::higher_orders`, over the
/// kernels' Taylor forms) and the gradients along θ by difference (`locus::kernel_frame`) —
/// without them, `C''` on are NaN, and a curvature is not stated (`constraints::validate`).
///
/// A **residual** reads only the derivatives (`curve_value`), never the gradient: a rejected
/// trust-region step evaluates residuals without ever asking for a Jacobian, and for a trace the
/// gradient is a sweep of block solves — the `EllFrame` bargain, kept here for the same reason.
struct CurveFrame<const W: usize> {
    /// `c[k]` is `dᵏC/duᵏ` for `k` in 0..4, as (x, y).
    c: [[f64; 2]; 4],
    /// `g[k][j]` is `∂c[k]/∂outer[j]` for `k` in 0..3, as (x, y).
    g: [[[f64; W]; 2]; 3],
}

/// Which body a curve kernel's constants hold — a formula's two tapes, a trace's block, or a
/// generated profile's tool and motion (`generate.rs`).  A const parameter of the kernels, so
/// each body is its own monomorphised `fn` and the table stays `fn`-pointered.
pub const FORMULA: u8 = 0;
pub const TRACE: u8 = 1;
pub const ENVELOPE: u8 = 2;
/// A free curve's: its energy's Lagrangian and its pegs, its shape solved (`extremal.rs`).
pub const EXTREMAL: u8 = 3;
/// A panel's rail laid flat (#645): the rails, the layer and the home point, the panel built and
/// laid from them (`developable.rs`).
pub const DEVELOPED: u8 = 4;

/// **A spline's rate at its parameter** (#365): `C′(t)` over one span's columns `[t, x₀, y₀, …]`,
/// its knots and weights `k`, and — where `grad` — how it moves with each column: `C″` with `t`,
/// a control point's basis derivative with its own coordinates.  `None` where the columns or the
/// constants are not one span's.
pub(crate) fn spline_rate(cols: &[f64], k: &[f64], grad: bool) -> Option<([f64; 2], Vec<[f64; 2]>)> {
    let knots: &[f64; SPAN_C] = k.try_into().ok()?;
    if cols.len() != 1 + 2 * SPAN_N {
        return None;
    }
    let f = span_frame(cols, 0, 1, knots);
    let mut partial = Vec::new();
    if grad {
        partial.push([f.d2.0, f.d2.1]);
        for a in 0..SPAN_N {
            partial.push([f.d[a], 0.0]);
            partial.push([0.0, f.d[a]]);
        }
    }
    Some(([f.d1.0, f.d1.1], partial))
}

/// **A curve's rate at its parameter** (#365): `C′(u)` of a curve written in the language over
/// its columns `[u, θ…]`, its body `body` (`FORMULA`, `TRACE`, `ENVELOPE`, `EXTREMAL`) and
/// constants `k`, and — where `grad` — how it moves with each column, exact.
pub(crate) fn curve_rate(body: u8, k: &[f64], cols: &[f64], grad: bool)
    -> Option<([f64; 2], Vec<[f64; 2]>)> {
    let (&u, theta) = cols.split_first()?;
    if theta.len() >= if body == ENVELOPE { WIDE } else { NARROW } || k.len() < 2 {
        return None;
    }
    if !grad {
        let c = match body {
            TRACE => curve_value::<TRACE>(k, u, theta, 1),
            ENVELOPE => curve_value::<ENVELOPE>(k, u, theta, 1),
            EXTREMAL => curve_value::<EXTREMAL>(k, u, theta, 1),
            DEVELOPED => curve_value::<DEVELOPED>(k, u, theta, 1),
            _ => curve_value::<FORMULA>(k, u, theta, 1),
        };
        return Some((c[1], Vec::new()));
    }
    fn read<const W: usize>(f: CurveFrame<W>, n: usize) -> ([f64; 2], Vec<[f64; 2]>) {
        (f.c[1], (0..n).map(|c| [f.g[1][0][c], f.g[1][1][c]]).collect())
    }
    if body == ENVELOPE && wide(theta.len()) {
        return Some(read(curve_frame::<ENVELOPE, WIDE>(k, u, theta, 2), cols.len()));
    }
    let f = match body {
        TRACE => curve_frame::<TRACE, NARROW>(k, u, theta, 2),
        ENVELOPE => curve_frame::<ENVELOPE, NARROW>(k, u, theta, 2),
        EXTREMAL => curve_frame::<EXTREMAL, NARROW>(k, u, theta, 2),
        DEVELOPED => curve_frame::<DEVELOPED, NARROW>(k, u, theta, 2),
        _ => curve_frame::<FORMULA, NARROW>(k, u, theta, 2),
    };
    Some(read(f, cols.len()))
}

/// `C` and its derivatives in the parameter, for a residual.  `BODY` says which body the
/// constants hold — a formula's two tapes, a trace's block, a generated profile's tool and
/// motion; `need` how many orders a trace or a profile is to work out (a formula gives all).
fn curve_value<const BODY: u8>(k: &[f64], u: f64, theta: &[f64], need: u8) -> [[f64; 2]; 4] {
    if BODY != FORMULA {
        let val = body_val::<BODY>(k, u, theta, need);
        return [[val.x, val.y], [val.dx[0], val.dy[0]], val.d2, val.d3];
    }
    CURVE_SCRATCH.with(|sc| {
        let sc = &mut *sc.borrow_mut();
        let (n_vars, tx, ty, values) = curve_parts(k);
        let mut x = [0.0f64; crate::tape::MAX_VARS];
        curve_x(u, theta, values, &mut x);
        let sx = crate::tape::eval_series_flat(tx, n_vars, &x, sc);
        let sy = crate::tape::eval_series_flat(ty, n_vars, &x, sc);
        std::array::from_fn(|k| [sx.c[k], sy.c[k]])
    })
}

/// How wide a contact's gradient is over a body whose columns fit a tape's, `[u, θ…]`: every body's
/// but a generated profile's under a wide tool.
const NARROW: usize = crate::tape::MAX_VARS;
/// And over a generated profile past that (#70), a spline tool's: its own instance of each Jacobian,
/// so the rest carry none of its width.
const WIDE: usize = crate::generate::WIDE;

/// Whether a generated profile of `n_theta` columns is a wide one.
fn wide(n_theta: usize) -> bool {
    1 + n_theta > NARROW
}

/// A gradient a body gave at a tape's width, at the width its Jacobian reads.
fn widened<const W: usize>(g: [f64; NARROW]) -> [f64; W] {
    let mut out = [0.0; W];
    let n = W.min(NARROW);
    out[..n].copy_from_slice(&g[..n]);
    out
}

/// A trace's or a generated profile's evaluation, orders to `need`, for a residual: no gradient
/// is asked (a trace's always has it).
fn body_val<const BODY: u8>(k: &[f64], u: f64, theta: &[f64], need: u8) -> crate::locus::Val {
    match BODY {
        ENVELOPE => crate::generate::kernel_eval(k, u, theta, need, false),
        EXTREMAL => crate::extremal::kernel_eval(k, u, theta, need, false),
        DEVELOPED => crate::developable::kernel_eval(k, u, theta, need, false),
        _ => crate::locus::kernel_eval_to(k, u, theta, need),
    }
}

/// The evaluation's first gradient along `[u, θ…]`, for a contact's Jacobian, `W` wide.
fn body_grad<const BODY: u8, const W: usize>(k: &[f64], u: f64, theta: &[f64]) -> [[f64; W]; 2] {
    let v = match BODY {
        ENVELOPE => {
            let v = crate::generate::kernel_grad::<W>(k, u, theta, 1);
            return [v.dx, v.dy];
        }
        EXTREMAL => crate::extremal::kernel_eval(k, u, theta, 1, true),
        DEVELOPED => crate::developable::kernel_eval(k, u, theta, 1, true),
        _ => crate::locus::kernel_eval_to(k, u, theta, 1),
    };
    [widened(v.dx), widened(v.dy)]
}

/// The whole frame, for a Jacobian: orders to `need`, and the gradients of one fewer.
fn curve_frame<const BODY: u8, const W: usize>(k: &[f64], u: f64, theta: &[f64], need: u8) -> CurveFrame<W> {
    if BODY == ENVELOPE {
        let fr = crate::generate::kernel_frame::<W>(k, u, theta, need);
        let v = fr.val;
        return CurveFrame {
            c: [[v.x, v.y], [v.dx[0], v.dy[0]], v.d2, v.d3],
            g: [[v.dx, v.dy], fr.d1, fr.d2],
        };
    }
    if BODY != FORMULA {
        let fr = match BODY {
            EXTREMAL => crate::extremal::kernel_frame(k, u, theta, need),
            DEVELOPED => crate::developable::kernel_frame(k, u, theta, need),
            _ => crate::locus::kernel_frame(k, u, theta, need),
        };
        let v = fr.val;
        return CurveFrame {
            c: [[v.x, v.y], [v.dx[0], v.dy[0]], v.d2, v.d3],
            g: [[widened(v.dx), widened(v.dy)], fr.d1.map(widened), fr.d2.map(widened)],
        };
    }
    CURVE_SCRATCH.with(|sc| {
        let sc = &mut *sc.borrow_mut();
        let (n_vars, tx, ty, values) = curve_parts(k);
        let mut x = [0.0f64; crate::tape::MAX_VARS];
        curve_x(u, theta, values, &mut x);
        let sx = crate::tape::eval_series_flat(tx, n_vars, &x, sc);
        let sy = crate::tape::eval_series_flat(ty, n_vars, &x, sc);
        CurveFrame {
            c: std::array::from_fn(|k| [sx.c[k], sy.c[k]]),
            g: std::array::from_fn(|k| [widened(sx.g[k]), widened(sy.g[k])]),
        }
    })
}

/* -- a line tangent to a curve: (u, θ…, ax, ay, bx, by) ----------------------------------- */

/// Rows: `cross(b − a, C − a) / |b − a|` and `cross(C', b − a) / |b − a|` — the spline
/// tangency's, over the curve's own frame.
fn curve_tangent_res<const BODY: u8>(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 5 || n_const < 2 {
        return;
    }
    let n_theta = n_par - 5;
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let c = curve_value::<BODY>(&k[ko..ko + n_const], v[o], &v[o + 1..o + 1 + n_theta], 1);
        let l = o + 1 + n_theta;
        let (dx, dy) = (v[l + 2] - v[l], v[l + 3] - v[l + 1]);
        let (wx, wy) = (c[0][0] - v[l], c[0][1] - v[l + 1]);
        let len = line_len(dx, dy);
        r[2 * i] = (dx * wy - dy * wx) / len;
        r[2 * i + 1] = (c[1][0] * dy - c[1][1] * dx) / len;
    }
}

fn curve_tangent_jac<const BODY: u8, const W: usize>(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 5 || n_const < 2 || n_par > W + 4 {
        return;
    }
    let n_theta = n_par - 5;
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let f = curve_frame::<BODY, W>(&k[ko..ko + n_const], v[o], &v[o + 1..o + 1 + n_theta], 2);
        let l = o + 1 + n_theta;
        let ll = l - o;
        let jo = 2 * n_par * i;
        let row1 = jo + n_par;
        let (dx, dy) = (v[l + 2] - v[l], v[l + 3] - v[l + 1]);
        let (wx, wy) = (f.c[0][0] - v[l], f.c[0][1] - v[l + 1]);
        let (tx, ty) = (f.c[1][0], f.c[1][1]);
        let len = line_len(dx, dy);
        // |b − a| moves with the line's ends only, so a curve's column is its own over it
        let dl = [-dx / len, -dy / len, dx / len, dy / len];
        // row 0: cross(b − a, C − a) — the curve's columns move C, the line's move both ends
        for c in 0..1 + n_theta {
            j[jo + c] = (dx * f.g[0][1][c] - dy * f.g[0][0][c]) / len;
        }
        ratio_jac(&[dy - wy, wx - dx, wy, -wx], &dl, len, dx * wy - dy * wx, &mut j[jo + ll..jo + n_par]);
        // row 1: cross(C', b − a) — the curve's columns move C'
        for c in 0..1 + n_theta {
            j[row1 + c] = (f.g[1][0][c] * dy - f.g[1][1][c] * dx) / len;
        }
        ratio_jac(&[ty, -tx, -ty, tx], &dl, len, tx * dy - ty * dx, &mut j[row1 + ll..row1 + n_par]);
    }
}


/* -- a circle osculating a curve: (u, θ…, cx, cy, r) ------------------------------------- */

/// Rows: the spline curvature's — the centre is the centre of curvature, and the radius is the
/// distance to it — over a formula's frame or a trace's (its higher orders exact, over the
/// kernels' Taylor forms).  The u column and every θ column go through one formula, since
/// `g[k][·][0]` is `c[k + 1]`: a column moves C, C' and C'' by its own three gradients, and for
/// `u` those are C', C'' and C'''.
fn curve_curvature_res<const BODY: u8>(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 4 || n_const < 2 {
        return;
    }
    let n_theta = n_par - 4;
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let f = curve_value::<BODY>(&k[ko..ko + n_const], v[o], &v[o + 1..o + 1 + n_theta], 2);
        let c = o + 1 + n_theta;
        let ([tx, ty], [sx, sy]) = (f[1], f[2]);
        let (dx, dy) = (v[c] - f[0][0], v[c + 1] - f[0][1]);
        let g = (tx * tx + ty * ty) / turn(tx * sy - ty * sx);
        r[3 * i] = dx + g * ty;
        r[3 * i + 1] = dy - g * tx;
        r[3 * i + 2] = line_len(dx, dy) - v[c + 2];
    }
}

fn curve_curvature_jac<const BODY: u8, const W: usize>(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 4 || n_const < 2 {
        return;
    }
    let n_theta = n_par - 4;
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let f = curve_frame::<BODY, W>(&k[ko..ko + n_const], v[o], &v[o + 1..o + 1 + n_theta], 3);
        let c = o + 1 + n_theta;
        let cc = c - o;
        let jo = 3 * n_par * i;
        let (row1, row2) = (jo + n_par, jo + 2 * n_par);
        let ([tx, ty], [sx, sy]) = (f.c[1], f.c[2]);
        let (dx, dy) = (v[c] - f.c[0][0], v[c + 1] - f.c[0][1]);
        let q = tx * tx + ty * ty;
        let kk = turn(tx * sy - ty * sx);
        let g = q / kk;
        let len = line_len(dx, dy);
        j[jo..jo + 3 * n_par].fill(0.0);
        for col in 0..1 + n_theta {
            let [ax, ay] = [f.g[0][0][col], f.g[0][1][col]];
            let [bx, by] = [f.g[1][0][col], f.g[1][1][col]];
            let [ex, ey] = [f.g[2][0][col], f.g[2][1][col]];
            let dq = 2.0 * (tx * bx + ty * by);
            let dkk = bx * sy + tx * ey - by * sx - ty * ex;
            let dg = (dq * kk - q * dkk) / (kk * kk);
            j[jo + col] = -ax + dg * ty + g * by;
            j[row1 + col] = -ay - dg * tx - g * bx;
            j[row2 + col] = (dx * -ax + dy * -ay) / len;
        }
        j[jo + cc] = 1.0;
        j[row1 + cc + 1] = 1.0;
        j[row2 + cc] = dx / len;
        j[row2 + cc + 1] = dy / len;
        j[row2 + cc + 2] = -1.0;
    }
}

/// A slot in the kernel table for a constraint a body cannot serve — a curvature against a
/// traced curve — filled so the table keeps its stride and `kernel_id_in` stays a function of
/// the kind and the definition.  `constraints::validate` refuses the constraint before it is
/// compiled; if one is compiled all the same, every row is NaN, which `System` reads as
/// "not converged" and never as "no error".
fn refused_res(_n: usize, _v: &[f64], _k: &[f64], r: &mut [f64]) {
    r.fill(f64::NAN);
}
fn refused_jac(_n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
    j.fill(f64::NAN);
}

/// The block's widths, read off the slices it was handed.
///
/// A kernel `fn` is not told its own `n_par` and `n_const` — every other kernel knows them as
/// constants of its own type.  A curve kernel's are per *definition*, so they are recovered here
/// from the lengths the block passed, which are `count * n_par` and `count * n_const` exactly.
pub(crate) fn curve_widths(n: usize, v: &[f64], k: &[f64]) -> (usize, usize) {
    if n == 0 {
        return (0, 0);
    }
    (v.len() / n, k.len() / n)
}

fn point_on_curve_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 3 || n_const < 3 {
        return;
    }
    CURVE_SCRATCH.with(|sc| {
        let mut sc = sc.borrow_mut();
        let mut x = [0.0f64; crate::tape::MAX_VARS];
        for i in 0..n {
            let (o, ko) = (n_par * i, n_const * i);
            let (n_vars, tx, ty, values) = curve_parts(&k[ko..ko + n_const]);
            curve_x(v[o + 2], &v[o + 3..o + n_par], values, &mut x);
            let cx = crate::tape::eval_flat(tx, n_vars, &x, &mut sc);
            let cy = crate::tape::eval_flat(ty, n_vars, &x, &mut sc);
            r[2 * i] = v[o] - cx.v;
            r[2 * i + 1] = v[o + 1] - cy.v;
        }
    });
}

fn point_on_curve_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 3 || n_const < 3 {
        return;
    }
    CURVE_SCRATCH.with(|sc| {
        let mut sc = sc.borrow_mut();
        let mut x = [0.0f64; crate::tape::MAX_VARS];
        for i in 0..n {
            let (o, ko) = (n_par * i, n_const * i);
            let jo = 2 * n_par * i;
            let row1 = jo + n_par;
            let (n_vars, tx, ty, values) = curve_parts(&k[ko..ko + n_const]);
            curve_x(v[o + 2], &v[o + 3..o + n_par], values, &mut x);
            let cx = crate::tape::eval_flat(tx, n_vars, &x, &mut sc);
            let cy = crate::tape::eval_flat(ty, n_vars, &x, &mut sc);
            for t in 0..2 * n_par {
                j[jo + t] = 0.0;
            }
            j[jo] = 1.0;
            j[row1 + 1] = 1.0;
            // the parameter, then every coordinate the curve reads — the tape's own order
            for c in 0..n_par - 2 {
                j[jo + 2 + c] = -cx.d[c];
                j[row1 + 2 + c] = -cy.d[c];
            }
        }
    });
}

/// A point on a trace's or a generated profile's curve: `p − C(u) = 0`, with `C` and its
/// gradient along the columns from the body.
fn point_on_body_res<const BODY: u8>(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 3 || n_const < 2 {
        return;
    }
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let c = body_val::<BODY>(&k[ko..ko + n_const], v[o + 2], &v[o + 3..o + n_par], 1);
        r[2 * i] = v[o] - c.x;
        r[2 * i + 1] = v[o + 1] - c.y;
    }
}

fn point_on_body_jac<const BODY: u8, const W: usize>(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 3 || n_const < 2 {
        return;
    }
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let jo = 2 * n_par * i;
        let row1 = jo + n_par;
        let c = body_grad::<BODY, W>(&k[ko..ko + n_const], v[o + 2], &v[o + 3..o + n_par]);
        for t in 0..2 * n_par {
            j[jo + t] = 0.0;
        }
        j[jo] = 1.0;
        j[row1 + 1] = 1.0;
        // the parameter, then every coordinate the curve reads — the block's own order, which
        // is the tape order, which is the column order
        for t in 0..n_par - 2 {
            j[jo + 2 + t] = -c[0][t];
            j[row1 + 2 + t] = -c[1][t];
        }
    }
}

/// A point's lift read into its plane's coordinates, and the gradient of that place along the
/// lift: `k` is `EXTRUSION_FRAME`'s numbers, the plane's `u`, `v` and `o`.
fn extrusion_place(p: &[f64], k: &[f64]) -> ([f64; 2], [[f64; 3]; 2]) {
    let (u, w, o) = (&k[0..3], &k[3..6], &k[6..9]);
    let d = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
    let (a, b) = (d[0] * u[0] + d[1] * u[1] + d[2] * u[2], d[0] * w[0] + d[1] * w[1] + d[2] * w[2]);
    let grad = [std::array::from_fn(|i| u[i]), std::array::from_fn(|i| w[i])];
    ([a, b], grad)
}

fn point_on_extrusion_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 4 || n_const < EXTRUSION_FRAME + 2 {
        return;
    }
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let (place, _) = extrusion_place(&v[o..o + 3], &k[ko..ko + EXTRUSION_FRAME]);
        let c = body_val::<ENVELOPE>(&k[ko + EXTRUSION_FRAME..ko + n_const], v[o + 3], &v[o + 4..o + n_par], 1);
        r[2 * i] = place[0] - c.x;
        r[2 * i + 1] = place[1] - c.y;
    }
}

fn point_on_extrusion_jac<const W: usize>(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = curve_widths(n, v, k);
    if n_par < 4 || n_const < EXTRUSION_FRAME + 2 {
        return;
    }
    for i in 0..n {
        let (o, ko) = (n_par * i, n_const * i);
        let (jo, row1) = (2 * n_par * i, 2 * n_par * i + n_par);
        let (_, grad) = extrusion_place(&v[o..o + 3], &k[ko..ko + EXTRUSION_FRAME]);
        let c = body_grad::<ENVELOPE, W>(&k[ko + EXTRUSION_FRAME..ko + n_const], v[o + 3], &v[o + 4..o + n_par]);
        for t in 0..3 {
            j[jo + t] = grad[0][t];
            j[row1 + t] = grad[1][t];
        }
        // the parameter, then every coordinate the curve reads, as the contact's
        for t in 0..n_par - 3 {
            j[jo + 3 + t] = -c[0][t];
            j[row1 + 3 + t] = -c[1][t];
        }
    }
}

/* -- relations in space ------------------------------------------------------
 *
 * What a relation between two views says (`docs/spatial-constraints-plan.md`).  Every one
 * reads the **hidden points** a view point lifts to (`model::LiftE`), three columns each, and
 * never a view's attitude — the `lift` rows are where a drawn point and its place in space are
 * tied together, so a relation here is plain vector algebra over points in space.  Those that
 * read a *plane* rather than points (a point or a line on a plane, the plane row of a circle)
 * read its origin and its two axes' directions (`dframe`), as `lift` does; a plane a `fix`
 * holds is the same kernel with those columns held.
 */

use crate::space::{cross as cross3, dot as dot3, norm as norm3, sub as sub3};

#[inline]
fn at3(v: &[f64], o: usize) -> [f64; 3] {
    [v[o], v[o + 1], v[o + 2]]
}

/// Columns of `coincident3`: (X, Y) — two hidden points.  `X − Y = 0`: three signed
/// displacements, degree 1.  The same point in space, whatever views its two images are in.
fn coincident3_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 6 * i;
        for t in 0..3 {
            r[3 * i + t] = v[o + t] - v[o + 3 + t];
        }
    }
}

fn coincident3_jac(n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let jo = 18 * i;
        j[jo..jo + 18].fill(0.0);
        for t in 0..3 {
            j[jo + 6 * t + t] = 1.0;
            j[jo + 6 * t + 3 + t] = -1.0;
        }
    }
}

/// `|X − Y|²` and its gradient in (X, Y).
#[inline]
fn dist3_sq(v: &[f64], j: &mut [f64]) -> f64 {
    let d = sub3(at3(v, 0), at3(v, 3));
    for t in 0..3 {
        j[t] = 2.0 * d[t];
        j[3 + t] = -2.0 * d[t];
    }
    dot3(d, d)
}

/// Columns of `distance3`: (X, Y), K = (d).  `|X − Y|² − d²` — the true length between two
/// points drawn in different views, `distance`'s form one dimension up: degree 2.
fn distance3_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 6];
    for i in 0..n {
        r[i] = dist3_sq(&v[6 * i..], &mut g) - k[i] * k[i];
    }
}

fn distance3_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 6 * i;
        dist3_sq(&v[o..], &mut j[o..o + 6]);
    }
}

/// (X, Y, a), K = (m, c): `|X − Y|² − d²`, d = m·a + c.
fn distance3_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 6];
    for i in 0..n {
        let o = 7 * i;
        let (d, _) = free_dim(v, k, i, o + 6);
        r[i] = dist3_sq(&v[o..], &mut g) - d * d;
    }
}

fn distance3_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        let (d, m) = free_dim(v, k, i, o + 6);
        dist3_sq(&v[o..], &mut j[o..o + 6]);
        j[o + 6] = -2.0 * d * m;
    }
}

/// (X, Y, a), K = (m, c): `|X − Y| − d`, `distance_found` one dimension up.
fn distance3_found_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 6];
    for i in 0..n {
        let o = 7 * i;
        r[i] = dist3_sq(&v[o..], &mut g).sqrt() - free_dim(v, k, i, o + 6).0;
    }
}

fn distance3_found_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        let half = 0.5 / dist3_sq(&v[o..], &mut j[o..o + 6]).sqrt().max(MIN_LINE_LEN);
        for x in &mut j[o..o + 6] {
            *x *= half;
        }
        j[o + 6] = -k[2 * i];
    }
}

/// How far the hidden point X stands from the infinite line through A and B, and its gradient in
/// (X, A, B): `|(X − A) × (B − A)| / |B − A|`.  A magnitude — in space a point has no side of a
/// line to be on — so the gradient is taken as zero exactly on the line, where the norm has none:
/// "on the line" is two equations, and one row cannot say it (that is `coincident`'s business).
fn point_line3_gap(v: &[f64], j: &mut [f64]) -> f64 {
    let (x, a, b) = (at3(v, 0), at3(v, 3), at3(v, 6));
    let (w, e) = (sub3(x, a), sub3(b, a));
    let c = cross3(w, e);
    let (lc, le) = (norm3(c), norm3(e).max(MIN_LINE_LEN));
    let g = lc / le;
    let ch = if lc > 0.0 { c.map(|t| t / lc) } else { [0.0; 3] };
    // ∂|c|/∂w = e × ĉ and ∂|c|/∂e = ĉ × w, with w = X − A and e = B − A
    let (gw, ce) = (cross3(e, ch), cross3(ch, w));
    for t in 0..3 {
        let gw = gw[t] / le;
        let ge = ce[t] / le - g * e[t] / (le * le);
        j[t] = gw;
        j[3 + t] = -gw - ge;
        j[6 + t] = ge;
    }
    g
}

/// Columns of `point_line3`: (X, A, B), K = (d).  The distance from a point to a line drawn in
/// another view, `|(X − A) × (B − A)| / |B − A| − d`: a length, degree 1.
fn point_line3_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 9];
    for i in 0..n {
        r[i] = point_line3_gap(&v[9 * i..], &mut g) - k[i];
    }
}

fn point_line3_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        point_line3_gap(&v[o..], &mut j[o..o + 9]);
    }
}

/// (X, A, B, a), K = (m, c): the same, d = m·a + c.
fn point_line3_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 9];
    for i in 0..n {
        let o = 10 * i;
        r[i] = point_line3_gap(&v[o..], &mut g) - free_dim(v, k, i, o + 9).0;
    }
}

fn point_line3_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 10 * i;
        point_line3_gap(&v[o..], &mut j[o..o + 9]);
        j[o + 9] = -k[2 * i];
    }
}

/// The **signed** common-perpendicular distance between two lines in space and its gradient in
/// (A, B, C, D): `(e₁ × e₂)·(C − A) / |e₁ × e₂|`, e₁ = B − A and e₂ = D − C.  Signed, and not
/// its magnitude, because the magnitude has a crease where the lines meet, which is exactly where
/// a skew distance of zero asks a solve to go; which sign is the constraint's, read off the seed
/// when it was stated and folded into the number it compares against (`Constraint::consts_on`).
/// Parallel lines have no common perpendicular, which is refused where it is stated.
fn skew_gap(v: &[f64], j: &mut [f64]) -> f64 {
    let (a, b, c, d) = (at3(v, 0), at3(v, 3), at3(v, 6), at3(v, 9));
    let (e1, e2, w) = (sub3(b, a), sub3(d, c), sub3(c, a));
    let m = cross3(e1, e2);
    let l = norm3(m).max(MIN_LINE_LEN * MIN_LINE_LEN);
    let mh = m.map(|t| t / l);
    let s = dot3(m, w) / l;
    // s = N/L: ∂N/∂e₁ = e₂ × w, ∂N/∂e₂ = w × e₁, ∂N/∂w = m; ∂L/∂e₁ = e₂ × m̂, ∂L/∂e₂ = m̂ × e₁
    let (n1, l1, n2, l2) = (cross3(e2, w), cross3(e2, mh), cross3(w, e1), cross3(mh, e1));
    for t in 0..3 {
        let g1 = (n1[t] - s * l1[t]) / l;
        let g2 = (n2[t] - s * l2[t]) / l;
        j[t] = -g1 - mh[t];
        j[3 + t] = g1;
        j[6 + t] = -g2 + mh[t];
        j[9 + t] = g2;
    }
    s
}

/// Columns of `line_line3`: (A, B, C, D) — two lines' hidden endpoints — K = (d, pinned): the
/// common perpendicular's length, a magnitude, `|s| − d` (#217), both sides of the first line
/// roots and a bound or the seed choosing; or, `pinned` 1, `s − d` with `d` turned to the side
/// a `sign:` names.  A length, degree 1.
fn line_line3_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 12];
    for i in 0..n {
        r[i] = skew_read(&v[12 * i..], &mut g, k[2 * i + 1]) - k[2 * i];
    }
}

fn line_line3_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        skew_read(&v[o..], &mut j[o..o + 12], k[2 * i + 1]);
    }
}

/// (A, B, C, D, a), K = (m, c, pinned): `|s| − (m·a + c)`, or where pinned `s − (m·a + c)`, the
/// sign folded into m and c.
fn line_line3_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 12];
    for i in 0..n {
        let o = 13 * i;
        let (m, c, pinned) = (k[3 * i], k[3 * i + 1], k[3 * i + 2]);
        r[i] = skew_read(&v[o..], &mut g, pinned) - (m * v[o + 12] + c);
    }
}

fn line_line3_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 13 * i;
        skew_read(&v[o..], &mut j[o..o + 12], k[3 * i + 2]);
        j[o + 12] = -k[3 * i];
    }
}

/// The skew gap as a skew distance reads it, its gradient in `g`: signed where its side is
/// `pinned` (non-zero), else its magnitude (#217) — `skew_reading`'s rule, over `f64`.
fn skew_read(v: &[f64], g: &mut [f64], pinned: f64) -> f64 {
    let s = skew_gap(v, g);
    if pinned != 0.0 || s >= 0.0 {
        return s;
    }
    for x in &mut g[..12] {
        *x = -*x;
    }
    -s
}

/// The cosine of the angle between two lines' directions in space, `â·b̂` with a = B − A and
/// b = D − C, and its gradient in (A, B, C, D).  Directed by each line's p1 → p2, so it runs
/// through the whole half turn and says nothing about a sense: in space there is no side of the
/// page to turn toward.
fn cos3(v: &[f64], j: &mut [f64]) -> f64 {
    let (a, b) = (sub3(at3(v, 3), at3(v, 0)), sub3(at3(v, 9), at3(v, 6)));
    let (la, lb) = (norm3(a).max(MIN_LINE_LEN), norm3(b).max(MIN_LINE_LEN));
    let (ah, bh) = (a.map(|t| t / la), b.map(|t| t / lb));
    let cs = dot3(ah, bh);
    for t in 0..3 {
        let ga = (bh[t] - cs * ah[t]) / la;
        let gb = (ah[t] - cs * bh[t]) / lb;
        j[t] = -ga;
        j[3 + t] = ga;
        j[6 + t] = -gb;
        j[9 + t] = gb;
    }
    cs
}

/// Columns of `angle3`: (A, B, C, D), K = (θ) in radians.  `â·b̂ − cos θ`: the unsigned angle,
/// 0 to half a turn, stated by its cosine — dimensionless, degree 0, `angle`'s rationale.  Its
/// gradient in θ vanishes at 0 and half a turn, where the lines are parallel and an angle
/// between them is better said as `parallel3`.
fn angle3_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 12];
    for i in 0..n {
        r[i] = cos3(&v[12 * i..], &mut g) - k[i].dcos();
    }
}

fn angle3_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        cos3(&v[o..], &mut j[o..o + 12]);
    }
}

/// (A, B, C, D, a), K = (m, c): `â·b̂ − cos(m·a + c)`.
fn angle3_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 12];
    for i in 0..n {
        let o = 13 * i;
        r[i] = cos3(&v[o..], &mut g) - free_dim(v, k, i, o + 12).0.dcos();
    }
}

fn angle3_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 13 * i;
        cos3(&v[o..], &mut j[o..o + 12]);
        let (th, m) = free_dim(v, k, i, o + 12);
        j[o + 12] = th.dsin() * m;
    }
}

/// Columns of `perpendicular3`: (A, B, C, D).  `â·b̂ = 0`, normalised so a long line and a short
/// one weigh alike: degree 0.
fn perpendicular3_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    let mut g = [0.0; 12];
    for i in 0..n {
        r[i] = cos3(&v[12 * i..], &mut g);
    }
}

fn perpendicular3_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        cos3(&v[o..], &mut j[o..o + 12]);
    }
}

/// Columns of `parallel3`: (A, B, C, D), K = (e₁, e₂) — two unit vectors perpendicular to the
/// first line's direction as it stood when the system was compiled or last refreshed.
///
/// Two lines in space are parallel when `â × b̂ = 0`, which is three rows of rank two: the cross
/// product is perpendicular to a, so it has only two components to lose.  Stating all three
/// would be a dependent row at every solution; stating two fixed components would be singular
/// wherever a turns onto one of them.  So the two are taken *across* a, as constants
/// (`Constraint::consts_on`, re-read by `System::refresh_consts`): `(â × b̂)·e_k = 0`.  Near a
/// solution â × b̂ lies in the plane of e₁ and e₂, and the rows are regular there.  Degree 0.
fn parallel3_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        let (a, b) = (sub3(at3(v, o + 3), at3(v, o)), sub3(at3(v, o + 9), at3(v, o + 6)));
        let p = norm3(a).max(MIN_LINE_LEN) * norm3(b).max(MIN_LINE_LEN);
        let x = cross3(a, b);
        for t in 0..2 {
            r[2 * i + t] = dot3(x, at3(k, 6 * i + 3 * t)) / p;
        }
    }
}

fn parallel3_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        let (a, b) = (sub3(at3(v, o + 3), at3(v, o)), sub3(at3(v, o + 9), at3(v, o + 6)));
        let (la, lb) = (norm3(a).max(MIN_LINE_LEN), norm3(b).max(MIN_LINE_LEN));
        let p = la * lb;
        let x = cross3(a, b);
        for t in 0..2 {
            let e = at3(k, 6 * i + 3 * t);
            let r = dot3(x, e) / p;
            // N = (a × b)·e: ∂N/∂a = b × e, ∂N/∂b = e × a; P = |a||b|
            let (na, nb) = (cross3(b, e), cross3(e, a));
            let row = &mut j[24 * i + 12 * t..24 * i + 12 * (t + 1)];
            for s in 0..3 {
                let ga = na[s] / p - r * a[s] / (la * la);
                let gb = nb[s] / p - r * b[s] / (lb * lb);
                row[s] = -ga;
                row[3 + s] = ga;
                row[6 + s] = -gb;
                row[9 + s] = gb;
            }
        }
    }
}

/* -- the rest of the spatial words --------------------------------------------------------------
 *
 * A point on a line in space, two lines of equal true length, and a point's signed distance from
 * a plane (`distance(along: n)`). */

/// Columns of `axis_unit`: (dx, dy, dz).  `|d|² − 1`: a direction held to the unit sphere,
/// dimensionless, degree 0.
fn axis_unit_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let d = at3(v, 3 * i);
        r[i] = dot3(d, d) - 1.0;
    }
}

fn axis_unit_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 3 * i;
        for t in 0..3 {
            j[o + t] = 2.0 * v[o + t];
        }
    }
}

/// Columns of `axis_foot`: (a, d).  `a·d`: the axis's point is the foot of the perpendicular from
/// the origin, so it cannot slide along the axis.  A length, degree 1.
fn axis_foot_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        r[i] = dot3(at3(v, 6 * i), at3(v, 6 * i + 3));
    }
}

fn axis_foot_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 6 * i;
        for t in 0..3 {
            j[o + t] = v[o + 3 + t];
            j[o + 3 + t] = v[o + t];
        }
    }
}

/// Columns of `point_on_axis`: (X, a, d), K = (e₁, e₂) — `point_on_line3` over an axis, whose
/// direction is `d` itself rather than `B − A`: `((X − a) × d)·e_k / |d| = 0`.  Degree 1.
fn point_on_axis_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        let (w, e) = (sub3(at3(v, o), at3(v, o + 3)), at3(v, o + 6));
        let le = norm3(e).max(MIN_LINE_LEN);
        let c = cross3(w, e);
        for t in 0..2 {
            r[2 * i + t] = dot3(c, at3(k, 6 * i + 3 * t)) / le;
        }
    }
}

fn point_on_axis_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        let (w, e) = (sub3(at3(v, o), at3(v, o + 3)), at3(v, o + 6));
        let le = norm3(e).max(MIN_LINE_LEN);
        let c = cross3(w, e);
        for t in 0..2 {
            let kk = at3(k, 6 * i + 3 * t);
            let r = dot3(c, kk) / le;
            // N = (w × e)·k = w·(e × k) = e·(k × w)
            let (gw, ge) = (cross3(e, kk), cross3(kk, w));
            let row = &mut j[18 * i + 9 * t..18 * i + 9 * (t + 1)];
            for s in 0..3 {
                let gw = gw[s] / le;
                row[s] = gw;
                row[3 + s] = -gw;
                row[6 + s] = ge[s] / le - r * e[s] / (le * le);
            }
        }
    }
}

/// Columns of `point_on_line3`: (X, A, B), K = (e₁, e₂) — two unit vectors across the line as it
/// stood when the system was compiled or last refreshed (`parallel3`'s device).  "On the line"
/// is two equations, and the magnitude `|w × e|/|e|` has no gradient where it holds, so the two
/// are stated as components: `((X − A) × (B − A))·e_k / |B − A| = 0`.  Degree 1.
fn point_on_line3_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        let (w, e) = (sub3(at3(v, o), at3(v, o + 3)), sub3(at3(v, o + 6), at3(v, o + 3)));
        let le = norm3(e).max(MIN_LINE_LEN);
        let c = cross3(w, e);
        for t in 0..2 {
            r[2 * i + t] = dot3(c, at3(k, 6 * i + 3 * t)) / le;
        }
    }
}

fn point_on_line3_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        let (w, e) = (sub3(at3(v, o), at3(v, o + 3)), sub3(at3(v, o + 6), at3(v, o + 3)));
        let le = norm3(e).max(MIN_LINE_LEN);
        let c = cross3(w, e);
        for t in 0..2 {
            let kk = at3(k, 6 * i + 3 * t);
            let r = dot3(c, kk) / le;
            // N = (w × e)·k = w·(e × k) = e·(k × w)
            let (gw, ge) = (cross3(e, kk), cross3(kk, w));
            let row = &mut j[18 * i + 9 * t..18 * i + 9 * (t + 1)];
            for s in 0..3 {
                let gw = gw[s] / le;
                let ge = ge[s] / le - r * e[s] / (le * le);
                row[s] = gw;
                row[3 + s] = -gw - ge;
                row[6 + s] = ge;
            }
        }
    }
}

/// Columns of `equal_length3`: (A, B, C, D).  `|B − A|² − |D − C|²`, the true lengths of two
/// lines drawn in different views; degree 2, `equal_length`'s form one dimension up.
fn equal_length3_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        let (a, b) = (sub3(at3(v, o + 3), at3(v, o)), sub3(at3(v, o + 9), at3(v, o + 6)));
        r[i] = dot3(a, a) - dot3(b, b);
    }
}

fn equal_length3_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        let (a, b) = (sub3(at3(v, o + 3), at3(v, o)), sub3(at3(v, o + 9), at3(v, o + 6)));
        let row = &mut j[o..o + 12];
        for s in 0..3 {
            row[s] = -2.0 * a[s];
            row[3 + s] = 2.0 * a[s];
            row[6 + s] = 2.0 * b[s];
            row[9 + s] = -2.0 * b[s];
        }
    }
}

/* -- the midpoint and the mirror in space ----------------------------------------------------- */

/// Columns of `midpoint3`: (X, A, B).  `X − (A + B)/2`, three rows, degree 1 — a point drawn in
/// one view the midpoint of a line drawn in another, in space.
fn midpoint3_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 9 * i;
        for t in 0..3 {
            r[3 * i + t] = v[o + t] - 0.5 * (v[o + 3 + t] + v[o + 6 + t]);
        }
    }
}

fn midpoint3_jac(n: usize, _v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let jo = 27 * i;
        j[jo..jo + 27].fill(0.0);
        for t in 0..3 {
            j[jo + 9 * t + t] = 1.0;
            j[jo + 9 * t + 3 + t] = -0.5;
            j[jo + 9 * t + 6 + t] = -0.5;
        }
    }
}

/// Columns of `symmetric3`: (P, Q, A, B).  `Q + P − 2F`, F the foot of P on the line through A
/// and B: Q is P turned half way round the line, which in the plane of the page is its mirror in
/// it.  Three rows, degree 1, a unit gradient in Q.
fn symmetric3_res(n: usize, v: &[f64], _k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        let (p, q, a, b) = (at3(v, o), at3(v, o + 3), at3(v, o + 6), at3(v, o + 9));
        let e = sub3(b, a);
        let le = norm3(e);
        if le == 0.0 {
            r[3 * i..3 * i + 3].fill(f64::NAN);
            continue;
        }
        let eh = e.map(|t| t / le);
        let s = dot3(sub3(p, a), eh);
        for t in 0..3 {
            r[3 * i + t] = q[t] + p[t] - 2.0 * a[t] - 2.0 * s * eh[t];
        }
    }
}

fn symmetric3_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 12 * i;
        let jo = 36 * i;
        let (p, a, b) = (at3(v, o), at3(v, o + 6), at3(v, o + 9));
        let e = sub3(b, a);
        let le = norm3(e);
        if le == 0.0 {
            j[jo..jo + 36].fill(f64::NAN);
            continue;
        }
        let eh = e.map(|t| t / le);
        let w = sub3(p, a);
        let s = dot3(w, eh);
        // d(s ê) = ê êᵀ dw + (ê wᵀ + s I) P de / |e|, P = I − ê êᵀ; G = (ê wᵀ + s I) P / |e|
        let proj = |x: usize, y: usize| (if x == y { 1.0 } else { 0.0 }) - eh[x] * eh[y];
        let g = |x: usize, y: usize| -> f64 {
            (0..3).map(|z| (eh[x] * w[z] + if x == z { s } else { 0.0 }) * proj(z, y)).sum::<f64>() / le
        };
        for x in 0..3 {
            let row = &mut j[jo + 12 * x..jo + 12 * x + 12];
            for y in 0..3 {
                let id = if x == y { 1.0 } else { 0.0 };
                let ee = eh[x] * eh[y];
                let gxy = g(x, y);
                row[y] = id - 2.0 * ee;
                row[3 + y] = id;
                row[6 + y] = -2.0 * id + 2.0 * ee + 2.0 * gxy;
                row[9 + y] = -2.0 * gxy;
            }
        }
    }
}

/* -- forward-mode derivatives -----------------------------------------------------------------
 *
 * The kernels below take their derivatives by `Dual`, a forward-mode number carrying the gradient
 * in every column of the block — exact, and one expression for the residual and its row, where
 * the hand-derived chains of the kernels above would be a page of vector calculus to get wrong. */

/// A number and its gradient in the `N` columns of one block.
#[derive(Clone, Copy)]
pub(crate) struct Dual<const N: usize> {
    pub(crate) v: f64,
    pub(crate) g: [f64; N],
}

impl<const N: usize> Dual<N> {
    pub(crate) fn var(v: f64, i: usize) -> Self {
        let mut g = [0.0; N];
        g[i] = 1.0;
        Dual { v, g }
    }
    fn map(self, v: f64, d: f64) -> Self {
        Dual { v, g: self.g.map(|x| x * d) }
    }
    fn sqrt(self) -> Self {
        let s = self.v.max(0.0).sqrt();
        // no gradient where the root is zero: a caller asking there is on a degenerate figure
        self.map(s, if s > 0.0 { 0.5 / s } else { 0.0 })
    }
}

impl<const N: usize> std::ops::Add for Dual<N> {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        let mut g = self.g;
        for (a, b) in g.iter_mut().zip(o.g) {
            *a += b;
        }
        Dual { v: self.v + o.v, g }
    }
}

impl<const N: usize> std::ops::Sub for Dual<N> {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        let mut g = self.g;
        for (a, b) in g.iter_mut().zip(o.g) {
            *a -= b;
        }
        Dual { v: self.v - o.v, g }
    }
}

impl<const N: usize> std::ops::Mul for Dual<N> {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        let mut g = [0.0; N];
        for k in 0..N {
            g[k] = self.g[k] * o.v + self.v * o.g[k];
        }
        Dual { v: self.v * o.v, g }
    }
}

impl<const N: usize> std::ops::Div for Dual<N> {
    type Output = Self;
    fn div(self, o: Self) -> Self {
        let q = self.v / o.v;
        let mut g = [0.0; N];
        for k in 0..N {
            g[k] = (self.g[k] - q * o.g[k]) / o.v;
        }
        Dual { v: q, g }
    }
}

/// A number a kernel written once is read over: a `Dual` for its residual and its row, a
/// Taylor `Jet` for its form (`taylor.rs`), so the form and the kernel are one expression.
pub(crate) trait Num:
    Copy
    + std::ops::Add<Output = Self>
    + std::ops::Sub<Output = Self>
    + std::ops::Mul<Output = Self>
    + std::ops::Div<Output = Self>
{
    /// A constant.
    fn cst(v: f64) -> Self;
    /// The value, where a branch reads it.
    fn val(self) -> f64;
    /// The root, its derivatives taken as zero where it is zero.
    fn sqrt(self) -> Self;
    fn cos(self) -> Self {
        self.sin_cos().1
    }
    /// `(sin a, cos a)`, read together.
    fn sin_cos(self) -> (Self, Self);
    /// The bearing of `(x, y)`, on (−π, π].
    fn atan2(y: Self, x: Self) -> Self;
    /// Its product by the constant `k`.
    fn scaled(self, k: f64) -> Self {
        self * Self::cst(k)
    }
    /// Whether it carries a derivative: a plain number has none, nor has a `Dual` held still, so
    /// what is read over one may skip working them out (a traced flank's frame, #326).
    fn moves(self) -> bool {
        true
    }
}

impl<const N: usize> Num for Dual<N> {
    fn cst(v: f64) -> Self {
        Dual { v, g: [0.0; N] }
    }
    fn val(self) -> f64 {
        self.v
    }
    fn sqrt(self) -> Self {
        Dual::sqrt(self)
    }
    fn cos(self) -> Self {
        self.map(self.v.dcos(), -self.v.dsin())
    }
    fn sin_cos(self) -> (Self, Self) {
        let (s, c) = (self.v.dsin(), self.v.dcos());
        (self.map(s, c), self.map(c, -s))
    }
    /// Its gradient floored as `arc_sweep`'s is, at a radius vector shorter than a line may be.
    fn atan2(y: Self, x: Self) -> Self {
        let q = (x.v * x.v + y.v * y.v).max(MIN_LINE_LEN * MIN_LINE_LEN);
        let mut g = [0.0; N];
        for k in 0..N {
            g[k] = (x.v * y.g[k] - y.v * x.g[k]) / q;
        }
        Dual { v: y.v.datan2(x.v), g }
    }
    fn moves(self) -> bool {
        self.g.iter().any(|&g| g != 0.0)
    }
}

impl Num for Jet {
    fn cst(v: f64) -> Self {
        Jet::constant(v)
    }
    fn val(self) -> f64 {
        self.0[0]
    }
    fn sqrt(self) -> Self {
        if self.0[0] > 0.0 { Jet::sqrt(self) } else { Jet::constant(0.0) }
    }
    fn scaled(self, k: f64) -> Self {
        self * k
    }
    fn sin_cos(self) -> (Self, Self) {
        Jet::sin_cos(self)
    }
    fn atan2(y: Self, x: Self) -> Self {
        Jet::atan2(y, x)
    }
}

pub(crate) type V3<T> = [T; 3];

/// Columns `at..at + 3` as a vector.
fn vec3<T: Row>(v: &[T], at: usize) -> V3<T> {
    [v[at], v[at + 1], v[at + 2]]
}

fn vsub<T: Row>(a: V3<T>, b: V3<T>) -> V3<T> {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn vdot<T: Row>(a: V3<T>, b: V3<T>) -> T {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn vcross<T: Row>(a: V3<T>, b: V3<T>) -> V3<T> {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// The unit vector along `a`; a vector shorter than `MIN_LINE_LEN` is divided by that instead,
/// as every kernel above guards a degenerate line.
fn vunit<T: Row>(a: V3<T>) -> V3<T> {
    let l = vlen(a, MIN_LINE_LEN);
    a.map(|x| x / l)
}

/// `|a|`, floored as the kernels floor a line's length.
fn vlen<T: Row>(a: V3<T>, floor: f64) -> T {
    vdot(a, a).sqrt().floored(floor)
}

/// The free twin's number `m·a + c`, from its column and constants (m, c).
fn free_num<T: Row>(a: T, k: &[f64]) -> T {
    a * T::cst(k[0]) + T::cst(k[1])
}

/* -- planes over axes (`docs/planes-plan.md`) ------------------------------------------------
 *
 * A plane is two axes and an origin: right along the first axis's direction `du`, up along what
 * is left of the second's `dv` once its component along `du` is removed, out along their cross
 * product, standing at `o`.  Every kernel that reads a plane reads those nine numbers as columns
 * — held ones drop out of the Jacobian, so one kernel serves a plane a `fix` holds and one a
 * solve turns — and takes its derivatives by `Dual`, since the frame's are a page of vector
 * calculus to get wrong.
 */

/// The frame of a plane over its axes: `û` along `du`, `v̂` what is left of `dv`, `n̂ = û × v̂`.
fn frame<T: Row>(du: V3<T>, dv: V3<T>) -> (V3<T>, V3<T>, V3<T>) {
    let u = vunit(du);
    let a = vdot(dv, u);
    let v = vunit(vsub(dv, u.map(|t| t * a)));
    let n = vcross(u, v);
    (u, v, n)
}

/// Three constants from `k[at..at + 3]`, a vector with no gradient.
fn cst3<T: Row>(k: &[f64], at: usize) -> V3<T> {
    [T::cst(k[at]), T::cst(k[at + 1]), T::cst(k[at + 2])]
}

/// One instance's columns, each a variable of the block.
fn seeded<const N: usize>(v: &[f64]) -> [Dual<N>; N] {
    std::array::from_fn(|c| Dual::var(v[c], c))
}

/// The values of a kernel written once over `Dual`s, `R` rows of `N` columns and `C` constants
/// each.
fn dual_res<const N: usize, const R: usize, const C: usize>(
    n: usize,
    v: &[f64],
    k: &[f64],
    r: &mut [f64],
    f: fn(&[Dual<N>], &[f64]) -> [Dual<N>; R],
) {
    for i in 0..n {
        let rows = f(&seeded(&v[N * i..N * (i + 1)]), &k[C * i..C * (i + 1)]);
        for t in 0..R {
            r[R * i + t] = rows[t].v;
        }
    }
}

/// The same kernel's rows of the Jacobian.
fn dual_jac<const N: usize, const R: usize, const C: usize>(
    n: usize,
    v: &[f64],
    k: &[f64],
    j: &mut [f64],
    f: fn(&[Dual<N>], &[f64]) -> [Dual<N>; R],
) {
    for i in 0..n {
        let rows = f(&seeded(&v[N * i..N * (i + 1)]), &k[C * i..C * (i + 1)]);
        for t in 0..R {
            j[(R * i + t) * N..(R * i + t + 1) * N].copy_from_slice(&rows[t].g);
        }
    }
}

/// Columns of `lift`: (X, p, o, du, dv) — a hidden point, the point it lifts as drawn in its
/// plane, and the plane.  `X − (o + p.x·û + p.y·v̂)`: three rows over the hidden point's three
/// Params, so net nothing.  Degree 1.
fn lift_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 3] {
    let x = vec3(v, 0);
    let (a, b) = (v[3], v[4]);
    let o = vec3(v, 5);
    let (u, w, _) = frame(vec3(v, 8), vec3(v, 11));
    [0, 1, 2].map(|t| x[t] - (o[t] + a * u[t] + b * w[t]))
}

/// Columns of `chart_lift` (#383): (X, p, o, du, dv) — a hidden point, the point it lifts as
/// drawn in a spatial frame's three coordinates, and the frame's chart.  `X − (o + p.x·û +
/// p.y·up + p.z·out)`, up and out read off the two axes as a plane's are: three rows over the
/// hidden point's three Params, so net nothing.  Degree 1.
fn chart_lift_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 3] {
    let x = vec3(v, 0);
    let (a, b, c) = (v[3], v[4], v[5]);
    let o = vec3(v, 6);
    let (u, w, n) = frame(vec3(v, 9), vec3(v, 12));
    [0, 1, 2].map(|t| x[t] - (o[t] + a * u[t] + b * w[t] + c * n[t]))
}

/// Columns of `point_on_plane`: (X, o, du, dv).  `(X − o)·n̂`: a point on a plane in space.
fn point_on_plane_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let (_, _, n) = frame(vec3(v, 6), vec3(v, 9));
    [vdot(vsub(vec3(v, 0), vec3(v, 3)), n)]
}

/// Columns of `line_on_plane`: (A, B, o, du, dv).  Both ends on the plane: two rows.
fn line_on_plane_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let o = vec3(v, 6);
    let (_, _, n) = frame(vec3(v, 9), vec3(v, 12));
    [vdot(vsub(vec3(v, 0), o), n), vdot(vsub(vec3(v, 3), o), n)]
}

/// Columns of `point_on_circle3`: (X, C, r, du, dv) — a hidden point, a circle's centre lifted
/// and its radius, and the plane it is drawn in.  `|X − C| − r` and `n̂·(X − C)`: on the sphere
/// of the circle's radius about its centre, and on its plane.  The radius row is the magnitude
/// form, a length like the plane row.  Both degree 1.
fn point_on_circle3_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let d = vsub(vec3(v, 0), vec3(v, 3));
    let (_, _, n) = frame(vec3(v, 7), vec3(v, 10));
    [vdot(d, d).sqrt() - v[6], vdot(n, d)]
}

/// Columns of `project_solved`: (X_A, X_B, du_A, dv_A, du_B, dv_B) — two images' hidden points
/// and their planes.  `(n̂_A × n̂_B)·(X_A − X_B)`: the projector rule in space, the two images on
/// one line square to the fold.  Degree 1.
fn project_solved_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let (_, _, na) = frame(vec3(v, 6), vec3(v, 9));
    let (_, _, nb) = frame(vec3(v, 12), vec3(v, 15));
    [vdot(vcross(na, nb), vsub(vec3(v, 0), vec3(v, 3)))]
}

/// Columns of `project`: (p, q) — two images drawn in two fixed planes — K = (d_A, d_B, k), the
/// fold line in each plane's coordinates and `d·(o_A − o_B)` (`plane::fold_line`,
/// `plane::fold_offset`).  `d_A·p − d_B·q + k`: one row, linear, degree 1.
fn project_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let (o, c) = (4 * i, 5 * i);
        r[i] = k[c] * v[o] + k[c + 1] * v[o + 1] - k[c + 2] * v[o + 2] - k[c + 3] * v[o + 3] + k[c + 4];
    }
}

fn project_jac(n: usize, _v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let c = 5 * i;
        j[4 * i..4 * i + 4].copy_from_slice(&[k[c], k[c + 1], -k[c + 2], -k[c + 3]]);
    }
}

/* -- ordinates (`docs/ordinate-plan.md`) ------------------------------------------------------
 *
 * How far `q` stands from `p` along a directed line, `(q − p)·t̂ − D`: degree 1, and linear in the
 * points.  The run and the rise are its form along a view's own axes (`ordinate_u`/`_v`, above);
 * these read a direction that is not one: a line drawn in the points' view, a line or an axis in
 * space (an axis handed over as the segment from the origin to its direction, as the direction
 * relations take one), and a plane's own frame from its origin.  Each has its free twin, the
 * number `m·a + c`.
 */

/// Columns of `ordinate_line`: (p, q, a, b) in one view, K = (D).  `(q − p)·(b − a)/|b − a| − D`:
/// along the line `a → b` drawn where the points are.
fn ordinate_line_gap<T: Row>(v: &[T]) -> T {
    let (px, py, qx, qy) = (v[0], v[1], v[2], v[3]);
    let (ax, ay, bx, by) = (v[4], v[5], v[6], v[7]);
    let t = vunit([bx - ax, by - ay, T::cst(0.0)]);
    (qx - px) * t[0] + (qy - py) * t[1]
}

fn ordinate_line_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [ordinate_line_gap(v) - T::cst(k[0])]
}

/// The free twin's columns: (p, q, a, b, n), K = (m, c) — the number `m·n + c`.
fn ordinate_line_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [ordinate_line_gap(v) - free_num(v[8], k)]
}

/// Columns of `ordinate_space`: (X, Y, A, B), K = (D).  `(Y − X)·(B − A)/|B − A| − D`: how far
/// `Y` stands from `X` along the line `A → B` in space — a drawn line's lifted ends, or an axis
/// as the segment from the origin to its direction.
fn ordinate_space_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let t = vunit(vsub(vec3(v, 9), vec3(v, 6)));
    [vdot(vsub(vec3(v, 3), vec3(v, 0)), t) - T::cst(k[0])]
}

/// (X, Y, A, B, n), K = (m, c).
fn ordinate_space_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let t = vunit(vsub(vec3(v, 9), vec3(v, 6)));
    let d = free_num(v[12], k);
    [vdot(vsub(vec3(v, 3), vec3(v, 0)), t) - d]
}

/// Columns of `ordinate_frame_u`: (X, o, du, dv), K = (D).  `(X − o)·û − D`: how far a point
/// stands from a plane's origin along the plane's `û` — `q distance(d, along: u) P` with `q` drawn
/// in no plane of `P`'s — and `_v` along its `v̂`, `_n` along its normal `n̂`.  Over the plane's
/// own columns, so its frame is the one its points are drawn in (`dframe`).
fn ordinate_frame_rows<T: Row>(v: &[T], k: &[f64], axis: usize) -> [T; 1] {
    let (u, w, n) = frame(vec3(v, 6), vec3(v, 9));
    let t = [u, w, n][axis];
    [vdot(vsub(vec3(v, 0), vec3(v, 3)), t) - T::cst(k[0])]
}

fn ordinate_frame_u_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    ordinate_frame_rows(v, k, 0)
}

fn ordinate_frame_v_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    ordinate_frame_rows(v, k, 1)
}

fn ordinate_frame_n_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    ordinate_frame_rows(v, k, 2)
}

/// (X, o, du, dv, a), K = (m, c): the number `m·a + c`.
fn ordinate_frame_free_rows<T: Row>(v: &[T], k: &[f64], axis: usize) -> [T; 1] {
    let (u, w, n) = frame(vec3(v, 6), vec3(v, 9));
    let t = [u, w, n][axis];
    let d = free_num(v[12], k);
    [vdot(vsub(vec3(v, 0), vec3(v, 3)), t) - d]
}

fn ordinate_frame_u_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    ordinate_frame_free_rows(v, k, 0)
}

fn ordinate_frame_v_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    ordinate_frame_free_rows(v, k, 1)
}

fn ordinate_frame_n_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    ordinate_frame_free_rows(v, k, 2)
}

/// Columns of `axis_on_plane`: (a, d, o, du, dv), K = (L) — an axis's place and direction, and the
/// plane.  `(a − o)·n̂` and `(a + L·d − o)·n̂`: two points on the axis a drawing's extent `L` apart,
/// each on the plane, so both rows are lengths and weigh alike.  Degree 1.
fn axis_on_plane_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (a, d, o) = (vec3(v, 0), vec3(v, 3), vec3(v, 6));
    let (_, _, n) = frame(vec3(v, 9), vec3(v, 12));
    let l = T::cst(k[0]);
    let far = [a[0] + d[0] * l, a[1] + d[1] * l, a[2] + d[2] * l];
    [vdot(vsub(a, o), n), vdot(vsub(far, o), n)]
}

/// Columns of `axis_coincident`: (a₁, d₁, a₂, d₂), K = (e₁, e₂, L) — two directions across the
/// first axis's as it stood when compiled or refreshed, and a drawing's extent.  One line, either
/// way: `L·(d̂₂ × d̂₁)·e_k`, the second running along the first (the sense free, as `parallel3`'s),
/// and `((a₂ − a₁) × d̂₁)·e_k`, the second's place on the first.  All four lengths.  Degree 1.
fn axis_coincident_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 4] {
    let (a1, d1, a2, d2) = (vec3(v, 0), vunit(vec3(v, 3)), vec3(v, 6), vunit(vec3(v, 9)));
    let e = |t: usize| cst3(k, 3 * t);
    let l = T::cst(k[6]);
    let along = vcross(d2, d1);
    let off = vcross(vsub(a2, a1), d1);
    [vdot(along, e(0)) * l, vdot(along, e(1)) * l, vdot(off, e(0)), vdot(off, e(1))]
}

/// Columns of `line_on_axis`: (A, B, a, d), K = (e₁, e₂) — two directions across the axis as it
/// stood when compiled or refreshed.  Both ends on the axis's line, `point_on_axis`'s two rows
/// for each: `((X − a) × d̂)·e_k`.  A line of no length is still on it.  Degree 1.
fn line_on_axis_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 4] {
    let (p, q, a, d) = (vec3(v, 0), vec3(v, 3), vec3(v, 6), vunit(vec3(v, 9)));
    let e = |t: usize| cst3(k, 3 * t);
    let (wp, wq) = (vcross(vsub(p, a), d), vcross(vsub(q, a), d));
    [vdot(wp, e(0)), vdot(wp, e(1)), vdot(wq, e(0)), vdot(wq, e(1))]
}

/* -- a direction that runs the way another does (#535) ------------------------------------------
 *
 * `parallel3`'s rows, and the direction rows of `axis_coincident` and `line_on_axis`, vanish
 * where the two directions run alike and where they run apart: the sense is the seed's.  A smooth
 * residual of two rows over the sphere of directions has an even number of roots, so one root
 * takes a residual with a seam; these read the turn carrying the first direction onto the second
 * — its axis times its angle — whose size is the angle between them, π where they run apart, so
 * the turned-round pose is never a root.  Near the root it is `â × b̂` to second order, the rows
 * the unsensed kernels state.  The constant `s` (±1) turns the second round: `sense: opposite`. */

/// The turn carrying `a` onto `s·b` (`s` ±1): `atan2(|a × b|, a·b)·(a × b)/|a × b|`, which reads
/// only their directions, so neither need be a unit.  Near the root it is read by its series,
/// `(a × b)·g(t)/(a·b)` with `t = |a × b|²/(a·b)²` and `g(t) = atan(√t)/√t`, so no root is taken
/// where its gradient is wanted and a jet takes none at zero.  Exactly the other way round no axis
/// is defined: there it is π along `e₁` less `(a × b)/(|a||b|)`, the residual and a gradient a
/// step leaves that pose by — never a root.
fn turn_onto<T: Row>(a: V3<T>, b: V3<T>, s: f64, e1: V3<T>) -> V3<T> {
    let b = b.map(|x| x * T::cst(s));
    let x = vcross(a, b);
    let c = vdot(a, b);
    let s2 = vdot(x, x);
    let c2 = |k: f64| T::cst(k) * c * c;
    let near = match T::cst(0.0).under(c) {
        Some(true) => s2.under(c2(1e-4)),
        told => told,
    };
    let apart = if near == Some(false) { c2(1e-24).under(s2) } else { near };
    let (Some(near), Some(apart)) = (near, apart) else { return [T::unknown(); 3] };
    let f = if near {
        let t = s2 / (c * c);
        let g = T::cst(1.0)
            - t * (T::cst(1.0 / 3.0) - t * (T::cst(1.0 / 5.0) - t * T::cst(1.0 / 7.0)));
        g / c
    } else if apart {
        let r = s2.sqrt();
        T::atan2(r, c) / r
    } else {
        let p = vlen(a, MIN_LINE_LEN) * vlen(b, MIN_LINE_LEN);
        return std::array::from_fn(|i| e1[i] * T::cst(std::f64::consts::PI) - x[i] / p);
    };
    x.map(|xi| xi * f)
}

/* -- the directed angle about an axis (#558) ---------------------------------------------------
 *
 * `angle`'s statement read about any axis: the turn about `â`, by the right-hand rule, carrying
 * the first direction's shadow on the plane square to `â` onto the second's.  About a plane's
 * normal it is `angle_gap` exactly — `â·(d₁ × d₂)` is the plane's cross and the shadows' dot its
 * dot — and only the shadows are read, so neither direction need be square to the axis. */

/// `wrap(atan2(â·(d₁ × d₂), d₁ₚ·d₂ₚ) − θ)` over (A, B, C, D, E, F): the two directions and the
/// axis, each a segment.  The shadows are never built: `d₁ₚ·d₂ₚ = d₁·d₂ − (â·d₁)(â·d₂)`.  One
/// root on the full turn, its cut at θ + π, the pose farthest from it, as in the plane.  A
/// direction along the axis casts no shadow: each shadow's `|dₚ|² = |d|² − (â·d)²` is floored at
/// `MIN_LINE_LEN` squared, as `angle_gap_jac` floors `|d|²`, and under it the row reads the half
/// turn — a residual, never a NaN.
fn angle_about_gap<T: Row>(v: &[T], theta: T) -> T {
    let (d1, d2) = two_dirs(v);
    let a = vunit(vsub(vec3(v, 15), vec3(v, 12)));
    let (h1, h2) = (vdot(d1, a), vdot(d2, a));
    let floor = T::cst(MIN_LINE_LEN * MIN_LINE_LEN);
    let none = |d: V3<T>, h: T| (vdot(d, d) - h * h).under(floor);
    match (none(d1, h1), none(d2, h2)) {
        (Some(false), Some(false)) => {}
        (Some(true), _) | (_, Some(true)) => return T::cst(std::f64::consts::PI),
        _ => return T::unknown(),
    }
    (T::bearing(vdot(a, vcross(d1, d2)), vdot(d1, d2) - h1 * h2) - theta).wrapped()
}

/// Columns of `angle_about`: (A, B, C, D, E, F), K = (θ) — the turn, its sense applied
/// (`Constraint::consts_on`), a quarter for the sided `perpendicular`.  Degree 0.
fn angle_about_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [angle_about_gap(v, T::cst(k[0]))]
}

/// (A, B, C, D, E, F, a), K = (m, c): the same, θ = m·a + c.
fn angle_about_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [angle_about_gap(v, free_num(v[18], k))]
}

/// Columns of `parallel3_sensed`: (A, B, C, D), K = (e₁, e₂, s) — `parallel3`'s, and the sense.
/// `turn(a, s·b)·e_k`: the angle from the first direction to the second, run the way `s` says,
/// across the first.  Degree 0.
fn parallel3_sensed_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (a, b) = two_dirs(v);
    let w = turn_onto(a, b, k[6], cst3(k, 0));
    [vdot(w, cst3(k, 0)), vdot(w, cst3(k, 3))]
}

/// Columns of `axis_coincident_sensed`: (a₁, d₁, a₂, d₂), K = (e₁, e₂, L, s) —
/// `axis_coincident`'s, and the sense.  Its turn rows are `L·turn(d₁, s·d₂)·e_k`, its offset
/// rows `axis_coincident`'s.  All four lengths.  Degree 1.
fn axis_coincident_sensed_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 4] {
    let (a1, d1, a2, d2) = (vec3(v, 0), vunit(vec3(v, 3)), vec3(v, 6), vec3(v, 9));
    let e = |t: usize| cst3(k, 3 * t);
    let l = T::cst(k[6]);
    let turn = turn_onto(d1, d2, k[7], e(0));
    let off = vcross(vsub(a2, a1), d1);
    [vdot(turn, e(0)) * l, vdot(turn, e(1)) * l, vdot(off, e(0)), vdot(off, e(1))]
}

/// Columns of `line_on_axis_sensed`: (A, B, a, d), K = (e₁, e₂, s) — `line_on_axis`'s, and the
/// sense.  `A` on the axis, `point_on_axis`'s two rows, and the line running along it the way `s`
/// says, `|B − A|·turn(d, s·(B − A))·e_k`: where `B` is on the axis that is `B`'s two rows to
/// first order, and a line of no length is still on it.  Degree 1.
fn line_on_axis_sensed_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 4] {
    let (p, q, a, d) = (vec3(v, 0), vec3(v, 3), vec3(v, 6), vec3(v, 9));
    let [r0, r1] = across(vsub(p, a), d, k);
    let run = vsub(q, p);
    let turn = turn_onto(d, run, k[6], cst3(k, 0));
    let l = vlen(run, 0.0);
    [r0, r1, vdot(turn, cst3(k, 0)) * l, vdot(turn, cst3(k, 3)) * l]
}

/* -- a point at a fraction of a line's run and of an arc's turn (#248) ------------------------
 *
 * The contact owns its place `t`, as a spline's does: unpinned it is the point's own unknown, two
 * rows against one column; pinned (`t == 0.25`) it states where along.  A line's runs from `p1`
 * (0) to `p2` (1) and on past either, as `coincident` on a line means its whole extension; an
 * arc's from `start` to `end` by angle, counter-clockwise, over the sweep `arc_length` reads. */

/// Columns of `point_along_line` (`D` = 2) and `point_along_line3` (`D` = 3, hidden points):
/// (p, a, b, t).  `p − (a + t·(b − a))`.  Degree 1.
fn point_along_line_rows<T: Row, const D: usize>(v: &[T], _k: &[f64]) -> [T; D] {
    let t = v[3 * D];
    std::array::from_fn(|c| v[c] - (v[D + c] + t * (v[2 * D + c] - v[D + c])))
}

/// An arc's start bearing about its centre and its sweep counter-clockwise to its end, in
/// (0, 2π] — the reading `Sketch::arc_angles` takes — from its centre, start and end, six
/// columns.  The arc's length (`taylor.rs`) and a fraction of its turn read it so.
pub(crate) fn arc_bearings<T: Row>(v: &[T]) -> (T, T) {
    let a = T::bearing(v[3] - v[1], v[2] - v[0]);
    let sweep = T::bearing(v[5] - v[1], v[4] - v[0]) - a;
    (a, sweep.swept())
}

/// `r·(cos φ, sin φ)`, φ the bearing `t` of the way round the arc whose centre, start and end are
/// `v`'s six columns — from its end where `back` is 1: an arc said to turn clockwise is drawn
/// from its end (`Sketch::reversed`, #573), and its fraction runs from the start written.
fn along_arc<T: Row>(v: &[T], r: T, t: T, back: f64) -> (T, T) {
    let (a, sweep) = arc_bearings(v);
    let t = if back != 0.0 { T::cst(1.0) - t } else { t };
    let (s, c) = (a + t * sweep).sin_cos();
    (r * c, r * s)
}

/// Columns of `point_along_arc`: (p, c, s, e, r, t), K = (back) — the point, the arc's centre,
/// start and end, its radius, and the fraction, read from the end where `back` is 1.  `p − (c +
/// r·(cos φ, sin φ))`, φ the bearing `t` of the way round.  Degree 1.
fn point_along_arc_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (x, y) = along_arc(&v[2..8], v[8], v[9], k[0]);
    [v[0] - (v[2] + x), v[1] - (v[3] + y)]
}

/* -- a line and an arc over one basis (#243, [0.379]) -------------------------------------------
 *
 * An arc turning `2h` is the rational cubic of weights `1, c/3, c/3, 1`, `c = 1 + 2 cos h`, its
 * inner control points `κ` radii along the tangents at its ends, `κ = 2 sin h / c`: its rational
 * quadratic raised a degree, and finite at half a turn, where the quadratic's middle point is not.
 * A straight run over the same weights has its own at `λ` and `1 − λ` along it, `λ = cos h / c`.
 * Both run out at `c = 0`, a turn of 240°, and `λ` is behind the line's end past 180°
 * (`curve::Beside::refusal`). */

/// `κ` and `λ` of the arc whose centre, start and end are `v`'s six columns.
fn pole_places<T: Row>(v: &[T]) -> [T; 2] {
    let (sn, cs) = (arc_bearings(v).1 * T::cst(0.5)).sin_cos();
    let c = T::cst(1.0) + T::cst(2.0) * cs;
    [T::cst(2.0) * sn / c, cs / c]
}

/// Columns of `arc_pole`: (p, c, s, e), K = (end) — the control point, then the arc's centre,
/// start and end: `p − (s + κ (s − c)⊥)`, or with `end` at 1 `p − (e − κ (e − c)⊥)`.  Degree 1.
fn arc_pole_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let [far, _] = pole_places(&v[2..8]);
    let (q, far) = if k[0] != 0.0 { (6, T::cst(0.0) - far) } else { (4, far) };
    let (x, y) = (v[q] - v[2], v[q + 1] - v[3]);
    [v[0] - (v[q] - far * y), v[1] - (v[q + 1] + far * x)]
}

/// Columns of `line_pole`: (p, a, b, c, s, e) — the control point, the line's end it is next to
/// and its other, then the arc's centre, start and end as drawn in the arc's own plane:
/// `p − (a + λ (b − a))`.  Degree 1.
fn line_pole_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let [_, far] = pole_places(&v[6..12]);
    [0, 1].map(|c| v[c] - (v[2 + c] + far * (v[4 + c] - v[2 + c])))
}

fn point_along_line_2<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    point_along_line_rows::<T, 2>(v, k)
}

fn point_along_line_3<T: Row>(v: &[T], k: &[f64]) -> [T; 3] {
    point_along_line_rows::<T, 3>(v, k)
}

/// Columns of `point_along_arc3`: (X, C, r, du, dv, c, s, e, t), K = (back) — the point's hidden
/// point, the centre's, the radius, the arc's plane's axes, then the centre, start and end as
/// drawn in it and the fraction.  `X − (C + r·(cos φ û + sin φ v̂))`, φ read in the plane as
/// `point_along_arc` reads it.  Degree 1.
fn point_along_arc3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 3] {
    let (x, c3) = (vec3(v, 0), vec3(v, 3));
    let (u, w, _) = frame(vec3(v, 7), vec3(v, 10));
    let (cs, sn) = along_arc(&v[13..19], v[6], v[19], k[0]);
    [0, 1, 2].map(|t| x[t] - (c3[t] + cs * u[t] + sn * w[t]))
}

/// Columns of `tangent_circle_at3`: (P, C, A, B, du, dv) — the point of contact's hidden point,
/// the round's centre's, the line's ends', and the round's plane's axes (#363 S4).  `r̂·d̂`
/// and `n̂·d̂`, `r̂` the unit radius to the point, `d̂ = (B − A)/|B − A|` the line's unit
/// direction (floored at `MIN_LINE_LEN`), and `n̂` the plane's normal: the line runs square to
/// the radius there and in the round's plane — a line in space touching a circle or an arc, its
/// ends drawn anywhere (#521).  Degree 0.
fn tangent_circle_at3_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let r = vunit(vsub(vec3(v, 0), vec3(v, 3)));
    let d = vunit(vsub(vec3(v, 9), vec3(v, 6)));
    let (_, _, n) = frame(vec3(v, 12), vec3(v, 15));
    [vdot(r, d), vdot(n, d)]
}

/// `tangent_circle_at3`'s columns, K = (s): the turn about `n̂` from the way the arc goes round at
/// the point, `n̂ × r̂`, onto `s` times the line's `d̂`, and `n̂·d̂`.  `s` (`runs_along`) is the
/// line's sense where a walk leaves one in the direction it enters the other, so the turn is nil
/// there and half a turn where it doubles back, its cut (`tangent_arcs_at`).  Degree 0.
fn runs_on3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let r = vunit(vsub(vec3(v, 0), vec3(v, 3)));
    let run = vsub(vec3(v, 9), vec3(v, 6));
    let d = vunit(run);
    let (_, _, n) = frame(vec3(v, 12), vec3(v, 15));
    [turn_along(vdot(r, d), vdot(vcross(n, r), d), k[0], vlen(run, 0.0)), vdot(n, d)]
}

/// The turn from the way an arc goes round at a point of it onto `s` times a line's direction,
/// `out` and `along` that direction's shares outward along the radius and along the arc, `len`
/// the line's length.  Read by its direction as `tangent_arc_line` is, floored as that is: a line
/// shorter than `MIN_LINE_LEN` turns by its share of it and one of no length not at all, so a
/// section whose flat vanishes at its end is solved there too (`direction_lines`).
fn turn_along<T: Row>(out: T, along: T, s: f64, len: T) -> T {
    if out.nought() && along.nought() {
        return out;
    }
    let turn = T::atan2(T::cst(s) * out, T::cst(s) * along);
    match len.under(T::cst(MIN_LINE_LEN)) {
        Some(true) => turn * len / T::cst(MIN_LINE_LEN),
        Some(false) => turn,
        None => T::unknown(),
    }
}

/// Columns of `runs_on`: (P, C, A, B), K = (s) — `tangent_arc_line`'s: the point a line and an arc
/// share, the arc's centre and the line's ends.  `runs_on3`'s turn, in the plane, along the arc:
/// nil where a walk leaves one in the direction it enters the other, half a turn where it doubles
/// back, its cut (`tangent_arcs_at`).  **The turn times the radius**, a length as
/// `tangent_arc_line`'s is, so it closes with the arc: as an angle, a corner round vanishing at a
/// section's end asked its point to be placed closer than a coordinate's rounding, and a station
/// there that Newton had solved was refused and solved again somewhere else (#373).  Degree 1.
fn runs_on_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let (r, d) = (sub2(vec2(v, 0), vec2(v, 2)), sub2(vec2(v, 6), vec2(v, 4)));
    let len = dot2(d, d).sqrt();
    let turn = turn_along(dot2(r, d), r[0] * d[1] - r[1] * d[0], k[0], len);
    // (a point at the centre, or a line of no length: no turn to read)
    if dot2(r, r).nought() || len.nought() {
        return [turn];
    }
    [turn * dot2(r, r).sqrt()]
}

/// Columns of `tangent_line_circle3`: (A, B, C, r, du, dv), K = (side) — the line's ends' hidden
/// points, the round's centre's, its radius and its plane's axes.  `n̂·(A − C)` and `n̂·(B − C)`,
/// the line in the round's plane, then `((B − A) × (C − A))·n̂ / |B − A| − side·r`: the centre a
/// radius from the line, on the side `side` names looking down `n̂` — `tangent_line_circle` in the
/// round's own plane, wherever the line's ends are drawn.  Degree 1.
fn tangent_line_circle3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 3] {
    let ([a, b], gap) = line_round_gap(v);
    [a, b, gap - v[9] * T::cst(k[0])]
}

/// Columns of `tangent_line_circle3_magnitude`: `tangent_line_circle3`'s with no side named, the
/// centre a radius from the line on whichever side it stands.  Degree 1.
fn tangent_line_circle3_magnitude_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 3] {
    let ([a, b], gap) = line_round_gap(v);
    [a, b, gap.magnitude() - v[9]]
}

/// How far each end of the line is off the round's plane, and the signed gap in it from the line to
/// the round's centre, over `tangent_line_circle3`'s columns.
fn line_round_gap<T: Row>(v: &[T]) -> ([T; 2], T) {
    let (a, b, c) = (vec3(v, 0), vec3(v, 3), vec3(v, 6));
    let (_, _, n) = frame(vec3(v, 10), vec3(v, 13));
    let d = vsub(b, a);
    let gap = vdot(vcross(d, vsub(c, a)), n) / vlen(d, MIN_LINE_LEN);
    ([vdot(n, vsub(a, c)), vdot(n, vsub(b, c))], gap)
}

/// Columns of `developed_length`: (f, g), the home ruling's ends drawn in the plane a
/// development is laid in, K = (L), the panel's home ruling's length as the drawing stands
/// (#645).  `|g − f| − L`: the image as long as the ruling.  Degree 1.
fn developed_length_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let (dx, dy) = (v[2] - v[0], v[3] - v[1]);
    [(dx * dx + dy * dy).sqrt() - T::cst(k[0])]
}

/// Columns of `plane_tangent_line`: (M, A, B, O, du, dv) — the point of contact's hidden point,
/// the line's ends', the plane's origin and axes (#645).  `(M − O)·n̂` and `n̂·(B − A)`: the
/// plane through the point holding the line's direction — a plane touching a straight path, at
/// any point of it or its end.  Degree 1.
fn plane_tangent_line_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let (_, _, n) = frame(vec3(v, 12), vec3(v, 15));
    let (m, o) = (vec3(v, 0), vec3(v, 9));
    [vdot(vsub(m, o), n), vdot(n, vsub(vec3(v, 6), vec3(v, 3)))]
}

/// Columns of `plane_tangent_round`: (M, C, O, du, dv, ku, kv) — the point of contact's hidden
/// point, the round's centre's, the plane's origin and axes, the round's plane's axes (#645).
/// `(M − O)·n̂` and `n̂·(k̂ × (M − C))`: the plane through the point holding the round's tangent
/// there, square to its radius in its own plane.  Degree 1.
fn plane_tangent_round_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let (_, _, n) = frame(vec3(v, 9), vec3(v, 12));
    let (_, _, k) = frame(vec3(v, 15), vec3(v, 18));
    let (m, c, o) = (vec3(v, 0), vec3(v, 3), vec3(v, 6));
    [vdot(vsub(m, o), n), vdot(n, vcross(k, vsub(m, c)))]
}

/// Columns of `plane_supports_corner`: (J, A, B, O, du, dv, λ) — the corner's hidden point, the
/// far ends of the link into it and the link out of it, the plane's origin and axes, and how far
/// between the two links' directions the plane lies (#645).  `(J − O)·n̂` and `n̂·((1 − λ)·â +
/// λ·b̂)·ℓ`, `â` along the link in, `b̂` along the link out, `ℓ` their mean length: a plane through
/// the corner holding a direction between its two one-sided tangents — it *supports* the path
/// there.  Degree 1.
fn plane_supports_corner_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let (_, _, n) = frame(vec3(v, 12), vec3(v, 15));
    let (j, a, b, o, lam) = (vec3(v, 0), vec3(v, 3), vec3(v, 6), vec3(v, 9), v[18]);
    let (into, out) = (vsub(j, a), vsub(b, j));
    let len = (vdot(into, into).sqrt() + vdot(out, out).sqrt()) * T::cst(0.5);
    let (ai, bo) = (vunit(into), vunit(out));
    let t = [0, 1, 2].map(|q| (T::cst(1.0) - lam) * ai[q] + lam * bo[q]);
    [vdot(vsub(j, o), n), vdot(n, t) * len]
}

/// Columns of `line_fraction`: (P, A, B) — a point's hidden point and a line's ends', K = (c)
/// (#645).  `(P − A)·(B − A) / |B − A|² − c`: where the point stands along the line, a fraction
/// of its run — what a contact over an interval (`coincident(t in (0, 1))`) bounds.  Degree 0.
fn line_fraction_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let (p, a, b) = (vec3(v, 0), vec3(v, 3), vec3(v, 6));
    let d = vsub(b, a);
    let l = vlen(d, MIN_LINE_LEN);
    [vdot(vsub(p, a), d) / (l * l) - T::cst(k[0])]
}

/// Columns of `line_fraction_free`: (P, A, B, a), K = (m, c): `line_fraction` against `m·a + c`.
fn line_fraction_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let [r] = line_fraction_rows(&v[..9], &[0.0]);
    [r - free_num(v[9], k)]
}

/// Columns of `arc_fraction`: (P, C, S, E, du, dv) — a point's hidden point, an arc's centre's,
/// start's and end's, and its plane's axes, K = (c) (#109).  Where the point's bearing about
/// the centre stands in the arc's turn, less `c`: 0 at its start and 1 at its end, off the arc
/// running on past the end it is nearer to the point opposite the arc's middle — what a contact
/// over an interval of an arc (`coincident(t in (0, 1))`) bounds.  An arc drawn from its end
/// (`along_arc`'s `back`) is read from the other side of its plane: its ends change places, and
/// its axes.  Degree 0.
fn arc_fraction_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let (u, w, _) = frame(vec3(v, 12), vec3(v, 15));
    let c = vec3(v, 3);
    let seen = |i: usize| {
        let d = vsub(vec3(v, i), c);
        (vdot(d, u), vdot(d, w))
    };
    let ((px, py), (sx, sy), (ex, ey)) = (seen(0), seen(6), seen(9));
    let o = T::cst(0.0);
    let (a, sweep) = arc_bearings(&[o, o, sx, sy, ex, ey]);
    let off = (T::bearing(py, px) - (a + T::cst(0.5) * sweep)).wrapped();
    [off / sweep + T::cst(0.5) - T::cst(k[0])]
}

/// Columns of `arc_fraction_free`: `arc_fraction`'s and the unknown, K = (m, c).
fn arc_fraction_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let [r] = arc_fraction_rows(&v[..18], &[0.0]);
    [r - free_num(v[18], k)]
}

/// Columns of `curve_place`: (t), K = (c) — where a contact stands along its curve, in the curve's
/// own parameter (#109).  Degree 0.
fn curve_place_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [v[0] - T::cst(k[0])]
}

/// Columns of `curve_place_free`: (t, a), K = (m, c).
fn curve_place_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [v[0] - free_num(v[1], k)]
}

/// How far a point stands out from the axis through `a` along the unit `u`, as a vector square to
/// it, and how far along it.
fn about_axis<T: Row>(p: V3<T>, a: V3<T>, u: V3<T>) -> (V3<T>, T) {
    let x = vsub(p, a);
    let h = vdot(x, u);
    ([0, 1, 2].map(|k| x[k] - h * u[k]), h)
}

/// Columns of `point_on_turned_line`: (P, A, D₀, D₁, Q₁, Q₂) — the point, a place on the axis and
/// two points its direction runs between, the edge's ends (#373).  With ρ a point's distance from
/// the axis and h how far along it, `((ρ − ρ₁)(h₂ − h₁) − (h − h₁)(ρ₂ − ρ₁)) / L`: how far the
/// point stands off the line the edge is, read in the half plane through the axis and the point —
/// a cone, a cylinder where the edge runs along the axis, a plane where it is square to it.  The
/// ends' ρ is read along the direction the edge stands out in, so an end on the axis (a cone's
/// tip) moves as any other does.  Degree 1.
fn point_on_turned_line_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let u = vunit(vsub(vec3(v, 9), vec3(v, 6)));
    let a = vec3(v, 3);
    let (p, h) = about_axis(vec3(v, 0), a, u);
    let ((q1, h1), (q2, h2)) = (about_axis(vec3(v, 12), a, u), about_axis(vec3(v, 15), a, u));
    let out = vunit([0, 1, 2].map(|k| q1[k] + q2[k]));
    let (r, r1, r2) = (vlen(p, 0.0), vdot(q1, out), vdot(q2, out));
    let l = vlen(vsub(vec3(v, 15), vec3(v, 12)), MIN_LINE_LEN);
    [((r - r1) * (h2 - h1) - (h - h1) * (r2 - r1)) / l]
}

/// Columns of `point_on_turned_round`: (P, A, D₀, D₁, C, r) — the point, the axis as
/// `point_on_turned_line` reads it, the round's centre and its radius (#373).
/// `√((ρ − ρ_c)² + (h − h_c)²) − r`: a torus, a sphere where the centre is on the axis.  Degree 1.
fn point_on_turned_round_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let u = vunit(vsub(vec3(v, 9), vec3(v, 6)));
    let a = vec3(v, 3);
    let ((p, h), (c, hc)) = (about_axis(vec3(v, 0), a, u), about_axis(vec3(v, 12), a, u));
    let (x, y) = (vlen(p, 0.0) - vlen(c, 0.0), h - hc);
    [(x * x + y * y).sqrt() - v[15]]
}

/// Columns of `axis_parallel_plane`: (d, du, dv).  `d̂·n̂`: square to the plane's normal.  Degree 0.
fn axis_parallel_plane_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let (_, _, n) = frame(vec3(v, 3), vec3(v, 6));
    [vdot(vunit(vec3(v, 0)), n)]
}

/// Columns of `axis_perpendicular_plane`: (d, du, dv), K = (e₁, e₂) — two directions across the
/// plane's normal as it stood when compiled or refreshed, `parallel3`'s device.
/// `(d̂ × n̂)·e_k`: along the normal, either way.  Degree 0.
fn axis_perpendicular_plane_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (_, _, n) = frame(vec3(v, 3), vec3(v, 6));
    let x = vcross(vunit(vec3(v, 0)), n);
    let e = |t: usize| cst3(k, 3 * t);
    [vdot(x, e(0)), vdot(x, e(1))]
}

/// Columns of `line_perpendicular_plane`: (A, B, du, dv), K = (e₁, e₂) — the line's ends' hidden
/// points, the plane's axes, and `axis_perpendicular_plane`'s two directions across its normal.
/// `((B − A)^ × n̂)·e_k`: the line along the normal, either way.  Degree 0.
fn line_perpendicular_plane_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (_, _, n) = frame(vec3(v, 6), vec3(v, 9));
    let x = vcross(vunit(vsub(vec3(v, 3), vec3(v, 0))), n);
    let e = |t: usize| cst3(k, 3 * t);
    [vdot(x, e(0)), vdot(x, e(1))]
}

/// Columns of `plane_parallel`: (du_P, dv_P, du_Q, dv_Q), K = (e₁, e₂), two directions across
/// `P`'s normal as it stood when compiled or refreshed.  `(n̂_Q × n̂_P)·e_k`: the normals alike,
/// either way.  Degree 0.
fn plane_parallel_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (_, _, np) = frame(vec3(v, 0), vec3(v, 3));
    let (_, _, nq) = frame(vec3(v, 6), vec3(v, 9));
    let x = vcross(nq, np);
    let e = |t: usize| cst3(k, 3 * t);
    [vdot(x, e(0)), vdot(x, e(1))]
}

/// Columns of `plane_distance`: (o_P, du_P, dv_P, o_Q), K = (D).  `(o_Q − o_P)·n̂_P − D`: how far
/// `Q`'s origin stands along `P`'s normal.  Degree 1.
fn plane_distance_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let (_, _, n) = frame(vec3(v, 3), vec3(v, 6));
    [vdot(vsub(vec3(v, 9), vec3(v, 0)), n) - T::cst(k[0])]
}

/// (o_P, du_P, dv_P, o_Q, a), K = (m, c): the gap `m·a + c`.
fn plane_distance_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let (_, _, n) = frame(vec3(v, 3), vec3(v, 6));
    let d = free_num(v[12], k);
    [vdot(vsub(vec3(v, 9), vec3(v, 0)), n) - d]
}

/* -- the hand-written kernels in space, read over `Num` --------------------------------------
 *
 * The kernels above whose rows were derived by hand keep their `f64` code; each is written again
 * here over `Num`, once, as the Taylor form a body's derivative row reads (`taylor.rs`,
 * `kernels::dual_kernel`).  `tests/taylor.rs` holds every form to its kernel. */

fn distance3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let d = vsub(vec3(v, 0), vec3(v, 3));
    [vdot(d, d) - T::cst(k[0]) * T::cst(k[0])]
}

fn distance3_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let d = vsub(vec3(v, 0), vec3(v, 3));
    let n = free_num(v[6], k);
    [vdot(d, d) - n * n]
}

fn distance3_found_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let d = vsub(vec3(v, 0), vec3(v, 3));
    [vlen(d, 0.0) - free_num(v[6], k)]
}

fn point_line3_gap_of<T: Row>(v: &[T]) -> T {
    let (w, e) = (vsub(vec3(v, 0), vec3(v, 3)), vsub(vec3(v, 6), vec3(v, 3)));
    vlen(vcross(w, e), 0.0) / vlen(e, MIN_LINE_LEN)
}

fn point_line3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [point_line3_gap_of(v) - T::cst(k[0])]
}

fn point_line3_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [point_line3_gap_of(v) - free_num(v[9], k)]
}

fn skew_gap_of<T: Row>(v: &[T]) -> T {
    let (a, b, c, d) = (vec3(v, 0), vec3(v, 3), vec3(v, 6), vec3(v, 9));
    let m = vcross(vsub(b, a), vsub(d, c));
    vdot(m, vsub(c, a)) / vlen(m, MIN_LINE_LEN * MIN_LINE_LEN)
}

/// The gap a skew distance compares: signed where `pinned`, its magnitude where not.
fn skew_reading<T: Row>(v: &[T], pinned: f64) -> T {
    let s = skew_gap_of(v);
    if pinned == 0.0 { s.magnitude() } else { s }
}

fn line_line3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [skew_reading(v, k[1]) - T::cst(k[0])]
}

fn line_line3_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [skew_reading(v, k[2]) - free_num(v[12], k)]
}

/// The two lines' directions, (B − A, D − C).
fn two_dirs<T: Row>(v: &[T]) -> (V3<T>, V3<T>) {
    (vsub(vec3(v, 3), vec3(v, 0)), vsub(vec3(v, 9), vec3(v, 6)))
}

fn cos3_of<T: Row>(v: &[T]) -> T {
    let (a, b) = two_dirs(v);
    vdot(a, b) / (vlen(a, MIN_LINE_LEN) * vlen(b, MIN_LINE_LEN))
}

fn angle3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [cos3_of(v) - T::cst(k[0]).cos()]
}

fn angle3_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [cos3_of(v) - free_num(v[12], k).cos()]
}

fn perpendicular3_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    [cos3_of(v)]
}

fn parallel3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (a, b) = two_dirs(v);
    let p = vlen(a, MIN_LINE_LEN) * vlen(b, MIN_LINE_LEN);
    let x = vcross(a, b);
    [vdot(x, cst3(k, 0)) / p, vdot(x, cst3(k, 3)) / p]
}

fn axis_unit_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let d = vec3(v, 0);
    [vdot(d, d) - T::cst(1.0)]
}

fn axis_foot_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    [vdot(vec3(v, 0), vec3(v, 3))]
}

/// `((X − a) × e)·e_k / |e|`, the two components across a line of a point on it.
fn across<T: Row>(w: V3<T>, e: V3<T>, k: &[f64]) -> [T; 2] {
    let le = vlen(e, MIN_LINE_LEN);
    let c = vcross(w, e);
    [vdot(c, cst3(k, 0)) / le, vdot(c, cst3(k, 3)) / le]
}

/// Columns of `point_axis_distance`: (X, a, d), K = (r): `point_line3` over an axis, whose direction
/// is `d` itself and not `B − A`: `|(X − a) × d| / |d| − r`, a length, degree 1.
fn point_axis_distance_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [point_axis_gap(v) - T::cst(k[0])]
}

/// (X, a, d, b), K = (m, c): the same, r = m·b + c.
fn point_axis_distance_free_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    [point_axis_gap(v) - free_num(v[9], k)]
}

fn point_axis_gap<T: Row>(v: &[T]) -> T {
    let (w, e) = (vsub(vec3(v, 0), vec3(v, 3)), vec3(v, 6));
    vlen(vcross(w, e), 0.0) / vlen(e, MIN_LINE_LEN)
}

fn point_on_axis_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    across(vsub(vec3(v, 0), vec3(v, 3)), vec3(v, 6), k)
}

fn point_on_line3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    across(vsub(vec3(v, 0), vec3(v, 3)), vsub(vec3(v, 6), vec3(v, 3)), k)
}

/// Columns of `line_on_line`: (A, B, P, Q), two numbers each: how far each end of the second line
/// stands from the first's infinite extension, `point_on_line`'s row for each.
fn line_on_line_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let at = |i: usize| [v[2 * i], v[2 * i + 1], T::cst(0.0)];
    let e = vsub(at(1), at(0));
    let le = vlen(e, MIN_LINE_LEN);
    [2, 3].map(|i| vcross(e, vsub(at(i), at(0)))[2] / le)
}

/// Columns of `line_on_line3`: (A, B, P, Q), K = (e₁, e₂) across the first line as it stood when
/// compiled or refreshed: `point_on_line3`'s two rows for each end of the second.
fn line_on_line3_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 4] {
    let (a, e) = (vec3(v, 0), vsub(vec3(v, 3), vec3(v, 0)));
    let [p0, p1] = across(vsub(vec3(v, 6), a), e, k);
    let [q0, q1] = across(vsub(vec3(v, 9), a), e, k);
    [p0, p1, q0, q1]
}

fn equal_length3_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let (a, b) = two_dirs(v);
    [vdot(a, a) - vdot(b, b)]
}

/// `Q + P − 2F`, `F` the foot of `P` on the line through `a` along `e`: `Q` is `P` turned half
/// way round the line.  No line where `e` is zero.
fn half_turn<T: Row>(p: V3<T>, q: V3<T>, a: V3<T>, e: V3<T>) -> [T; 3] {
    let le = vdot(e, e).sqrt();
    if le.nought() {
        return [T::unknown(); 3];
    }
    let eh = e.map(|t| t / le);
    let s = vdot(vsub(p, a), eh);
    let two = T::cst(2.0);
    [0, 1, 2].map(|t| q[t] + p[t] - two * a[t] - two * s * eh[t])
}

fn symmetric3_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 3] {
    let a = vec3(v, 6);
    half_turn(vec3(v, 0), vec3(v, 3), a, vsub(vec3(v, 9), a))
}

/// Columns of `symmetric_axis`: (P, Q, a, d) — `symmetric3` over an axis, whose line is its place
/// `a` and direction `d` rather than a drawn line's ends.  Three rows, degree 1.
fn symmetric_axis_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 3] {
    half_turn(vec3(v, 0), vec3(v, 3), vec3(v, 6), vec3(v, 9))
}

/// Columns of `tangent_circles_at`: (p, a, b) — a point on two rounds, and their centres (#962).
/// `(p − a) × (p − b) / |p − b|`: how far the radius of the first to `p` runs along the second's
/// tangent there, `tangent_arc_line`'s statement with the other round's tangent for the line — a
/// signed distance, nil where the two centres and `p` are on one line, inside or out.  Degree 1.
fn tangent_circles_at_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 1] {
    let (p, a, b) = (vec2(v, 0), vec2(v, 2), vec2(v, 4));
    let (u, w) = (sub2(p, a), sub2(p, b));
    let l = dot2(w, w).sqrt().floored(MIN_LINE_LEN);
    [(u[0] * w[1] - u[1] * w[0]) / l]
}

/// Columns of `tangent_arcs_at`: (p, a, b), K = (s) — the point two arcs share, and their centres.
/// The turn from the first's radius to `p` onto `s` times the second's, `s` +1 where one arc ends
/// at `p` and the other starts there, −1 where both do the same: nil where a walk leaves one arc
/// in the direction it enters the other, and half a turn where it doubles back, which
/// `tangent_circles_at` cannot tell apart.  Its cut stands at that cusp, the pose farthest from
/// the solution, so a descent runs away from it (`wrap_turn`).  Degree 0, radians.
fn tangent_arcs_at_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 1] {
    let (p, a, b) = (vec2(v, 0), vec2(v, 2), vec2(v, 4));
    let (u, w) = (sub2(p, a), sub2(p, b));
    let s = T::cst(k[0]);
    [T::atan2(s * (u[0] * w[1] - u[1] * w[0]), s * dot2(u, w))]
}

/* -- a point carried by a map (#357) --------------------------------------------------------
 *
 * `q mapped(from -> a, to -> b, third -> c) p`: `q = a + i·(b − a) + j·(c − a)`, with `(i, j)`
 * the place of `p` in the source frame, `p = from + i·(to − from) + j·(third − from)`.  The
 * source points are columns, so the place is a quotient of them and the rows are rational: exact
 * derivatives wherever the source frame stands, held or solved.  Each side is read in its own
 * plane — the targets in theirs, the source in its — so a profile drawn in one view is carried
 * into another.  Two pairs are the similarity keeping the turn (`mirror: true` reversing it),
 * whose third pair is the second turned a quarter about the first on each side.
 */

/// The 2D cross product `a × b`.
fn cross2<T: Row>(a: [T; 2], b: [T; 2]) -> T {
    a[0] * b[1] - a[1] * b[0]
}

/// Columns `at..at + 2` as a point of a page.
fn vec2<T: Row>(v: &[T], at: usize) -> [T; 2] {
    [v[at], v[at + 1]]
}

fn sub2<T: Row>(a: [T; 2], b: [T; 2]) -> [T; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

fn dot2<T: Row>(a: [T; 2], b: [T; 2]) -> T {
    a[0] * b[0] + a[1] * b[1]
}

/// `q − (a + i·(b − a) + j·(c − a))`, the two rows a mapped point leaves, `e` and `f` the target
/// frame's sides.
fn mapped_gap<T: Row>(q: [T; 2], a: [T; 2], e: [T; 2], f: [T; 2], i: T, j: T) -> [T; 2] {
    [q[0] - (a[0] + i * e[0] + j * f[0]), q[1] - (a[1] + i * e[1] + j * f[1])]
}

/// Columns of `mapped`: (q, p, from, a, to, b, third, c), each a point of its page.  `(i, j)` by
/// Cramer's rule in the source frame, `det = (to − from) × (third − from)`; a frame standing in a
/// line has none, and its rows read NaN (refused where it is stated, `Constraint::validate`).
/// Degree 1.
fn mapped_rows<T: Row>(v: &[T], _k: &[f64]) -> [T; 2] {
    let (q, p, f) = (vec2(v, 0), vec2(v, 2), vec2(v, 4));
    let (a, t, b, h, c) = (vec2(v, 6), vec2(v, 8), vec2(v, 10), vec2(v, 12), vec2(v, 14));
    let (w, d1, d2) = (sub2(p, f), sub2(t, f), sub2(h, f));
    let det = cross2(d1, d2);
    if det.nought() {
        return [T::unknown(); 2];
    }
    let (i, j) = (cross2(w, d2) / det, cross2(d1, w) / det);
    mapped_gap(q, a, sub2(b, a), sub2(c, a), i, j)
}

/// Columns of `mapped_similar`: (q, p, from, a, to, b), K = (s).  `(i, j)` the place of `p` along
/// `to − from` and a quarter turn from it, over `|to − from|²`, and the target frame `b − a` and
/// it turned a quarter counter-clockwise, `s` times: `s = −1` is the mirror.  Degree 1.
fn mapped_similar_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 2] {
    let (q, p, f) = (vec2(v, 0), vec2(v, 2), vec2(v, 4));
    let (a, t, b) = (vec2(v, 6), vec2(v, 8), vec2(v, 10));
    let (w, d) = (sub2(p, f), sub2(t, f));
    let l2 = dot2(d, d);
    if l2.nought() {
        return [T::unknown(); 2];
    }
    let (i, j) = (dot2(w, d) / l2, cross2(d, w) / l2);
    let e = sub2(b, a);
    let s = T::cst(k[0]);
    mapped_gap(q, a, e, [T::cst(0.0) - s * e[1], s * e[0]], i, j)
}

/// Columns of `mapped_circle`: (c₂, r₂, c, r, from, a, to, b), K = (s) — the image circle's
/// centre and radius, the source's, then the two pairs.  The centre as `mapped_similar` carries a
/// point, and the radius scaled as the similarity scales every length, `r₂ − r·|b − a| / |to −
/// from|`.  Under an affine map of three pairs a circle is an ellipse, so there is no such row.
/// Degree 1.
fn mapped_circle_rows<T: Row>(v: &[T], k: &[f64]) -> [T; 3] {
    let centre = [v[0], v[1], v[3], v[4], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13]];
    let [x, y] = mapped_similar_rows(&centre, k);
    let (f, a, t, b) = (vec2(v, 6), vec2(v, 8), vec2(v, 10), vec2(v, 12));
    let (e, d) = (sub2(b, a), sub2(t, f));
    let scale = (dot2(e, e) / dot2(d, d)).sqrt();
    [x, y, v[2] - v[5] * scale]
}

/// The form of a kernel written once over `Row` (`Kernel::form`): its rows read over `Jet`s, and
/// over `Ranged`s.
macro_rules! num_form {
    ($rows:ident) => {
        Some(Form::Rows(
            |v: &[Jet], k: &[f64], r: &mut [Jet]| r.copy_from_slice(&$rows(v, k)),
            Some(|v: &[Ranged], k: &[f64], r: &mut [Ranged]| r.copy_from_slice(&$rows(v, k))),
        ))
    };
}

/// A table entry for a kernel written once over `Num` and read over `Dual`s: its values
/// (`dual_res`) and Jacobian (`dual_jac`) at the sizes stated once, and its form: its rows read
/// over `Jet`s unless another is given.
macro_rules! num_kernel {
    ($name:literal, $rows:ident, n_res: $r:literal, n_par: $n:literal, degree: $d:literal,
     n_const: $c:literal) => {
        num_kernel!($name, $rows, n_res: $r, n_par: $n, degree: $d, n_const: $c,
                    form: num_form!($rows))
    };
    // a kernel whose form is written out over `Jet`s apart from its rows (`taylor.rs`)
    ($name:literal, $rows:ident, n_res: $r:literal, n_par: $n:literal, degree: $d:literal,
     n_const: $c:literal, form: $form:expr) => {
        Kernel {
            name: $name,
            n_res: $r,
            n_par: $n,
            degree: $d,
            n_const: $c,
            res: |n, v, k, r| dual_res::<$n, $r, $c>(n, v, k, r, $rows),
            jac: |n, v, k, j| dual_jac::<$n, $r, $c>(n, v, k, j, $rows),
            const_jac: None,
            form: $form,
        }
    };
}

/// An affine kernel's form (`Kernel::form`): its Jacobian.
const AFFINE: Option<Form> = Some(Form::Affine);

/* -- two directed angles equal, and an arc's length --------------------------------------- */

/// (l1, l2, l3, l4 — each a line's four coordinates), K = (s): `wrap(∠(l1→l2) − s·∠(l3→l4))`.
///
/// Two of `angle`'s bearings-differences and one wrap, so it is `angle`'s statement with the
/// second pair's angle where the number was: directed and on the full turn, degree 0, and the
/// gradient `angle_gap_jac` already writes for each pair — the second pair's scaled by `−s`.  One
/// wrap over the whole difference rather than one per pair, so two angles a lap apart are the
/// same angle, as `angle(30)` and `angle(390)` are.
fn equal_angle_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 16 * i;
        let (d12, c12) = dot_cross(&v[o..]);
        let (d34, c34) = dot_cross(&v[o + 8..]);
        r[i] = wrap_turn(c12.datan2(d12) - k[i] * c34.datan2(d34));
    }
}

fn equal_angle_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 16 * i;
        angle_gap_jac(&v[o..], &mut j[o..o + 8]);
        let mut second = [0.0; 8];
        angle_gap_jac(&v[o + 8..], &mut second);
        for (c, g) in second.iter().enumerate() {
            j[o + 8 + c] = -k[i] * g;
        }
    }
}

/// An arc's sweep counter-clockwise from its start to its end, in (0, 2π] — the reading
/// `Sketch::arc_angles` takes, so the kernel and the drawing agree about which way round the arc
/// runs — and its gradient in the centre's, the start's and the end's columns.
///
/// The sweep is a difference of two bearings about the centre, so, as in `angle_gap_jac`, each
/// end sees only its own radius vector: `∂θ/∂e = (−w_y, w_x)/|w|²` for the end and the negation of
/// the same form for the start, with the centre carrying minus both.  The cut at a full turn is
/// where the arc closes up on itself, which no drawing is solved towards.
fn arc_sweep(v: &[f64]) -> (f64, [f64; 6]) {
    const TURN: f64 = 2.0 * std::f64::consts::PI;
    const MIN_LEN_SQ: f64 = MIN_LINE_LEN * MIN_LINE_LEN;
    let (ux, uy) = (v[2] - v[0], v[3] - v[1]);
    let (wx, wy) = (v[4] - v[0], v[5] - v[1]);
    let mut th = wy.datan2(wx) - uy.datan2(ux);
    if th <= 0.0 {
        th += TURN;
    }
    let iu = 1.0 / (ux * ux + uy * uy).max(MIN_LEN_SQ);
    let iw = 1.0 / (wx * wx + wy * wy).max(MIN_LEN_SQ);
    let (sx, sy) = (uy * iu, -ux * iu);
    let (ex, ey) = (-wy * iw, wx * iw);
    (th, [-(sx + ex), -(sy + ey), sx, sy, ex, ey])
}

/// (cx,cy,sx,sy,ex,ey,r), K = (L): `r·θ − L`, θ the arc's own sweep
fn arc_length_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        r[i] = v[o + 6] * arc_sweep(&v[o..]).0 - k[i];
    }
}

fn arc_length_jac(n: usize, v: &[f64], _k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 7 * i;
        let (th, g) = arc_sweep(&v[o..]);
        for c in 0..6 {
            j[o + c] = v[o + 6] * g[c];
        }
        j[o + 6] = th;
    }
}

/// (cx,cy,sx,sy,ex,ey,r,a), K = (m,c): `r·θ − (m·a + c)`
fn arc_length_free_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        r[i] = v[o + 6] * arc_sweep(&v[o..]).0 - free_dim(v, k, i, o + 7).0;
    }
}

fn arc_length_free_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    for i in 0..n {
        let o = 8 * i;
        let (th, g) = arc_sweep(&v[o..]);
        for c in 0..6 {
            j[o + c] = v[o + 6] * g[c];
        }
        j[o + 6] = th;
        j[o + 7] = -k[2 * i];
    }
}

pub static KERNELS: [Kernel; N_KERNELS] = [
    Kernel { name: "coincident", n_res: 2, n_par: 4, degree: 1, n_const: 0, res: coincident::res, jac: coincident::jac, const_jac: Some(coincident::J), form: AFFINE },
    Kernel { name: "distance", n_res: 1, n_par: 4, degree: 2, n_const: 1, res: distance_res, jac: distance_jac, const_jac: None, form: Some(Form::Rows(taylor::distance::<Jet>, Some(taylor::distance::<Ranged>))) },
    Kernel { name: "midpoint", n_res: 2, n_par: 6, degree: 1, n_const: 0, res: midpoint::res, jac: midpoint::jac, const_jac: Some(midpoint::J), form: AFFINE },
    Kernel { name: "drag", n_res: 2, n_par: 2, degree: 1, n_const: 3, res: drag_res, jac: drag_jac, const_jac: None, form: None },
    Kernel { name: "horizontal", n_res: 1, n_par: 4, degree: 1, n_const: 0, res: horizontal::res, jac: horizontal::jac, const_jac: Some(horizontal::J), form: AFFINE },
    Kernel { name: "vertical", n_res: 1, n_par: 4, degree: 1, n_const: 0, res: vertical::res, jac: vertical::jac, const_jac: Some(vertical::J), form: AFFINE },
    Kernel { name: "parallel", n_res: 1, n_par: 8, degree: 0, n_const: 0, res: parallel_res, jac: parallel_jac, const_jac: None, form: Some(Form::Rows(taylor::parallel::<Jet>, Some(taylor::parallel::<Ranged>))) },
    Kernel { name: "perpendicular", n_res: 1, n_par: 8, degree: 0, n_const: 0, res: perpendicular_res, jac: perpendicular_jac, const_jac: None, form: Some(Form::Rows(taylor::perpendicular::<Jet>, Some(taylor::perpendicular::<Ranged>))) },
    Kernel { name: "angle", n_res: 1, n_par: 8, degree: 0, n_const: 1, res: angle_res, jac: angle_jac, const_jac: None, form: Some(Form::Rows(taylor::angle::<Jet>, Some(taylor::angle::<Ranged>))) },
    Kernel { name: "equal_length", n_res: 1, n_par: 8, degree: 2, n_const: 0, res: equal_length_res, jac: equal_length_jac, const_jac: None, form: Some(Form::Rows(taylor::equal_length::<Jet>, Some(taylor::equal_length::<Ranged>))) },
    Kernel { name: "point_on_line", n_res: 1, n_par: 6, degree: 1, n_const: 0, res: point_on_line_res, jac: point_line_distance_jac, const_jac: None, form: Some(Form::Rows(taylor::point_on_line::<Jet>, Some(taylor::point_on_line::<Ranged>))) },
    Kernel { name: "point_on_circle", n_res: 1, n_par: 5, degree: 2, n_const: 0, res: point_on_circle_res, jac: point_on_circle_jac, const_jac: None, form: Some(Form::Rows(taylor::point_on_circle::<Jet>, Some(taylor::point_on_circle::<Ranged>))) },
    Kernel { name: "radius", n_res: 1, n_par: 1, degree: 1, n_const: 1, res: radius_res, jac: radius_jac, const_jac: Some(RADIUS_J), form: AFFINE },
    Kernel { name: "equal_radius", n_res: 1, n_par: 2, degree: 1, n_const: 0, res: equal_radius::res, jac: equal_radius::jac, const_jac: Some(equal_radius::J), form: AFFINE },
    Kernel { name: "tangent_line_circle", n_res: 1, n_par: 7, degree: 1, n_const: 1, res: tangent_line_circle_res, jac: tangent_line_circle_jac, const_jac: None, form: Some(Form::Rows(taylor::tangent_line_circle::<Jet>, Some(taylor::tangent_line_circle::<Ranged>))) },
    Kernel { name: "tangent_circle_circle", n_res: 1, n_par: 6, degree: 2, n_const: 1, res: tangent_circle_circle_res, jac: tangent_circle_circle_jac, const_jac: None, form: Some(Form::Rows(taylor::tangent_circle_circle::<Jet>, Some(taylor::tangent_circle_circle::<Ranged>))) },
    Kernel { name: "tangent_arc_line", n_res: 1, n_par: 8, degree: 1, n_const: 0, res: tangent_arc_line_res, jac: tangent_arc_line_jac, const_jac: None, form: Some(Form::Rows(taylor::tangent_arc_line::<Jet>, Some(taylor::tangent_arc_line::<Ranged>))) },
    Kernel { name: "symmetric", n_res: 2, n_par: 8, degree: 1, n_const: 0, res: symmetric_res, jac: symmetric_jac, const_jac: None, form: Some(Form::Rows(taylor::symmetric::<Jet>, Some(taylor::symmetric::<Ranged>))) },
    Kernel { name: "parallel_distance", n_res: 1, n_par: 8, degree: 1, n_const: 1, res: parallel_distance_res, jac: parallel_distance_jac, const_jac: None, form: Some(Form::Rows(taylor::parallel_distance::<Jet>, Some(taylor::parallel_distance::<Ranged>))) },
    Kernel { name: "point_line_distance", n_res: 1, n_par: 6, degree: 1, n_const: 1, res: point_line_distance_res, jac: point_line_distance_jac, const_jac: None, form: Some(Form::Rows(taylor::point_line_distance::<Jet>, Some(taylor::point_line_distance::<Ranged>))) },
    Kernel { name: "annular_distance", n_res: 1, n_par: 2, degree: 1, n_const: 1, res: annular_distance_res, jac: annular_distance_jac, const_jac: Some(ANNULAR_DISTANCE_J), form: AFFINE },
    Kernel { name: "point_on_spline", n_res: 2, n_par: N_PAR_ON_SPLINE, degree: 1, n_const: SPAN_C, res: point_on_spline_res, jac: point_on_spline_jac, const_jac: None, form: Some(Form::Rows(taylor::point_on_spline, None)) },
    Kernel { name: "spline_tangent_line", n_res: 2, n_par: N_PAR_SPLINE_LINE, degree: 1, n_const: SPAN_C, res: spline_tangent_line_res, jac: spline_tangent_line_jac, const_jac: None, form: Some(Form::Rows(taylor::spline_tangent_line, None)) },
    Kernel { name: "spline_curvature", n_res: 3, n_par: N_PAR_SPLINE_CURVE, degree: 1, n_const: SPAN_C, res: spline_curvature_res, jac: spline_curvature_jac, const_jac: None, form: Some(Form::Rows(taylor::spline_curvature, None)) },
    Kernel { name: "ordinate_u", n_res: 1, n_par: 4, degree: 1, n_const: 1, res: ordinate_u_res, jac: ordinate_u_jac, const_jac: Some(ORDINATE_U_J), form: AFFINE },
    Kernel { name: "ordinate_v", n_res: 1, n_par: 4, degree: 1, n_const: 1, res: ordinate_v_res, jac: ordinate_v_jac, const_jac: Some(ORDINATE_V_J), form: AFFINE },
    Kernel { name: "distance_free", n_res: 1, n_par: 5, degree: 2, n_const: 2, res: distance_free_res, jac: distance_free_jac, const_jac: None, form: Some(Form::Rows(taylor::distance_free::<Jet>, Some(taylor::distance_free::<Ranged>))) },
    Kernel { name: "angle_free", n_res: 1, n_par: 9, degree: 0, n_const: 2, res: angle_free_res, jac: angle_free_jac, const_jac: None, form: Some(Form::Rows(taylor::angle_free::<Jet>, Some(taylor::angle_free::<Ranged>))) },
    Kernel { name: "radius_free", n_res: 1, n_par: 2, degree: 1, n_const: 2, res: radius_free_res, jac: radius_free_jac, const_jac: None, form: AFFINE },
    Kernel { name: "parallel_distance_free", n_res: 1, n_par: 9, degree: 1, n_const: 2, res: parallel_distance_free_res, jac: parallel_distance_free_jac, const_jac: None, form: Some(Form::Rows(taylor::parallel_distance_free::<Jet>, Some(taylor::parallel_distance_free::<Ranged>))) },
    Kernel { name: "point_line_distance_free", n_res: 1, n_par: 7, degree: 1, n_const: 2, res: point_line_distance_free_res, jac: point_line_distance_free_jac, const_jac: None, form: Some(Form::Rows(taylor::point_line_distance_free::<Jet>, Some(taylor::point_line_distance_free::<Ranged>))) },
    Kernel { name: "annular_distance_free", n_res: 1, n_par: 3, degree: 1, n_const: 2, res: annular_distance_free_res, jac: annular_distance_free_jac, const_jac: None, form: AFFINE },
    Kernel { name: "ordinate_u_free", n_res: 1, n_par: 5, degree: 1, n_const: 2, res: ordinate_u_free_res, jac: ordinate_u_free_jac, const_jac: None, form: AFFINE },
    Kernel { name: "ordinate_v_free", n_res: 1, n_par: 5, degree: 1, n_const: 2, res: ordinate_v_free_res, jac: ordinate_v_free_jac, const_jac: None, form: AFFINE },
    Kernel { name: "project", n_res: 1, n_par: 4, degree: 1, n_const: 5, res: project_res, jac: project_jac, const_jac: None, form: AFFINE },
    Kernel { name: "point_line_magnitude", n_res: 1, n_par: 6, degree: 1, n_const: 1, res: point_line_magnitude_res, jac: point_line_magnitude_jac, const_jac: None, form: Some(Form::Rows(taylor::point_line_magnitude::<Jet>, Some(taylor::point_line_magnitude::<Ranged>))) },
    Kernel { name: "point_line_magnitude_free", n_res: 1, n_par: 7, degree: 1, n_const: 2, res: point_line_magnitude_free_res, jac: point_line_magnitude_free_jac, const_jac: None, form: Some(Form::Rows(taylor::point_line_magnitude_free::<Jet>, Some(taylor::point_line_magnitude_free::<Ranged>))) },
    Kernel { name: "parallel_magnitude", n_res: 1, n_par: 8, degree: 1, n_const: 1, res: parallel_magnitude_res, jac: parallel_magnitude_jac, const_jac: None, form: Some(Form::Rows(taylor::parallel_magnitude::<Jet>, Some(taylor::parallel_magnitude::<Ranged>))) },
    Kernel { name: "parallel_magnitude_free", n_res: 1, n_par: 9, degree: 1, n_const: 2, res: parallel_magnitude_free_res, jac: parallel_magnitude_free_jac, const_jac: None, form: Some(Form::Rows(taylor::parallel_magnitude_free::<Jet>, Some(taylor::parallel_magnitude_free::<Ranged>))) },
    num_kernel!("lift", lift_rows, n_res: 3, n_par: 14, degree: 1, n_const: 0),
    Kernel { name: "coincident3", n_res: 3, n_par: 6, degree: 1, n_const: 0, res: coincident3_res, jac: coincident3_jac, const_jac: None, form: AFFINE },
    Kernel { name: "distance3", n_res: 1, n_par: 6, degree: 2, n_const: 1, res: distance3_res, jac: distance3_jac, const_jac: None, form: num_form!(distance3_rows) },
    Kernel { name: "distance3_free", n_res: 1, n_par: 7, degree: 2, n_const: 2, res: distance3_free_res, jac: distance3_free_jac, const_jac: None, form: num_form!(distance3_free_rows) },
    Kernel { name: "point_line3", n_res: 1, n_par: 9, degree: 1, n_const: 1, res: point_line3_res, jac: point_line3_jac, const_jac: None, form: num_form!(point_line3_rows) },
    Kernel { name: "point_line3_free", n_res: 1, n_par: 10, degree: 1, n_const: 2, res: point_line3_free_res, jac: point_line3_free_jac, const_jac: None, form: num_form!(point_line3_free_rows) },
    Kernel { name: "line_line3", n_res: 1, n_par: 12, degree: 1, n_const: 2, res: line_line3_res, jac: line_line3_jac, const_jac: None, form: num_form!(line_line3_rows) },
    Kernel { name: "line_line3_free", n_res: 1, n_par: 13, degree: 1, n_const: 3, res: line_line3_free_res, jac: line_line3_free_jac, const_jac: None, form: num_form!(line_line3_free_rows) },
    Kernel { name: "angle3", n_res: 1, n_par: 12, degree: 0, n_const: 1, res: angle3_res, jac: angle3_jac, const_jac: None, form: num_form!(angle3_rows) },
    Kernel { name: "angle3_free", n_res: 1, n_par: 13, degree: 0, n_const: 2, res: angle3_free_res, jac: angle3_free_jac, const_jac: None, form: num_form!(angle3_free_rows) },
    Kernel { name: "perpendicular3", n_res: 1, n_par: 12, degree: 0, n_const: 0, res: perpendicular3_res, jac: perpendicular3_jac, const_jac: None, form: num_form!(perpendicular3_rows) },
    Kernel { name: "parallel3", n_res: 2, n_par: 12, degree: 0, n_const: 6, res: parallel3_res, jac: parallel3_jac, const_jac: None, form: num_form!(parallel3_rows) },
    num_kernel!("point_on_plane", point_on_plane_rows, n_res: 1, n_par: 12, degree: 1, n_const: 0),
    num_kernel!("point_on_circle3", point_on_circle3_rows, n_res: 2, n_par: 13, degree: 1, n_const: 0),
    num_kernel!("project_solved", project_solved_rows, n_res: 1, n_par: 18, degree: 1, n_const: 0),
    Kernel { name: "point_on_line3", n_res: 2, n_par: 9, degree: 1, n_const: 6, res: point_on_line3_res, jac: point_on_line3_jac, const_jac: None, form: num_form!(point_on_line3_rows) },
    Kernel { name: "equal_length3", n_res: 1, n_par: 12, degree: 2, n_const: 0, res: equal_length3_res, jac: equal_length3_jac, const_jac: None, form: num_form!(equal_length3_rows) },
    num_kernel!("ordinate_line", ordinate_line_rows, n_res: 1, n_par: 8, degree: 1, n_const: 1, form: Some(Form::Rows(taylor::ordinate_line::<Jet>, Some(taylor::ordinate_line::<Ranged>)))),
    num_kernel!("ordinate_line_free", ordinate_line_free_rows, n_res: 1, n_par: 9, degree: 1, n_const: 2, form: Some(Form::Rows(taylor::ordinate_line_free::<Jet>, Some(taylor::ordinate_line_free::<Ranged>)))),
    num_kernel!("line_on_plane", line_on_plane_rows, n_res: 2, n_par: 15, degree: 1, n_const: 0),
    Kernel { name: "midpoint3", n_res: 3, n_par: 9, degree: 1, n_const: 0, res: midpoint3_res, jac: midpoint3_jac, const_jac: None, form: AFFINE },
    Kernel { name: "symmetric3", n_res: 3, n_par: 12, degree: 1, n_const: 0, res: symmetric3_res, jac: symmetric3_jac, const_jac: None, form: num_form!(symmetric3_rows) },
    Kernel { name: "equal_angle", n_res: 1, n_par: 16, degree: 0, n_const: 1, res: equal_angle_res, jac: equal_angle_jac, const_jac: None, form: Some(Form::Rows(taylor::equal_angle::<Jet>, Some(taylor::equal_angle::<Ranged>))) },
    Kernel { name: "arc_length", n_res: 1, n_par: 7, degree: 1, n_const: 1, res: arc_length_res, jac: arc_length_jac, const_jac: None, form: Some(Form::Rows(taylor::arc_length::<Jet>, Some(taylor::arc_length::<Ranged>))) },
    Kernel { name: "arc_length_free", n_res: 1, n_par: 8, degree: 1, n_const: 2, res: arc_length_free_res, jac: arc_length_free_jac, const_jac: None, form: Some(Form::Rows(taylor::arc_length_free::<Jet>, Some(taylor::arc_length_free::<Ranged>))) },
    Kernel { name: "axis_unit", n_res: 1, n_par: 3, degree: 0, n_const: 0, res: axis_unit_res, jac: axis_unit_jac, const_jac: None, form: num_form!(axis_unit_rows) },
    Kernel { name: "axis_foot", n_res: 1, n_par: 6, degree: 1, n_const: 0, res: axis_foot_res, jac: axis_foot_jac, const_jac: None, form: num_form!(axis_foot_rows) },
    Kernel { name: "point_on_axis", n_res: 2, n_par: 9, degree: 1, n_const: 6, res: point_on_axis_res, jac: point_on_axis_jac, const_jac: None, form: num_form!(point_on_axis_rows) },
    num_kernel!("ordinate_space", ordinate_space_rows, n_res: 1, n_par: 12, degree: 1, n_const: 1),
    num_kernel!("ordinate_frame_u", ordinate_frame_u_rows, n_res: 1, n_par: 12, degree: 1, n_const: 1),
    num_kernel!("ordinate_space_free", ordinate_space_free_rows, n_res: 1, n_par: 13, degree: 1, n_const: 2),
    num_kernel!("ordinate_frame_u_free", ordinate_frame_u_free_rows, n_res: 1, n_par: 13, degree: 1, n_const: 2),
    num_kernel!("ordinate_frame_v", ordinate_frame_v_rows, n_res: 1, n_par: 12, degree: 1, n_const: 1),
    num_kernel!("ordinate_frame_v_free", ordinate_frame_v_free_rows, n_res: 1, n_par: 13, degree: 1, n_const: 2),
    num_kernel!("ordinate_frame_n", ordinate_frame_n_rows, n_res: 1, n_par: 12, degree: 1, n_const: 1),
    num_kernel!("ordinate_frame_n_free", ordinate_frame_n_free_rows, n_res: 1, n_par: 13, degree: 1, n_const: 2),
    num_kernel!("axis_on_plane", axis_on_plane_rows, n_res: 2, n_par: 15, degree: 1, n_const: 1),
    num_kernel!("axis_parallel_plane", axis_parallel_plane_rows, n_res: 1, n_par: 9, degree: 0, n_const: 0),
    num_kernel!("axis_perpendicular_plane", axis_perpendicular_plane_rows, n_res: 2, n_par: 9, degree: 0, n_const: 6),
    num_kernel!("plane_distance", plane_distance_rows, n_res: 1, n_par: 12, degree: 1, n_const: 1),
    num_kernel!("plane_distance_free", plane_distance_free_rows, n_res: 1, n_par: 13, degree: 1, n_const: 2),
    num_kernel!("axis_coincident", axis_coincident_rows, n_res: 4, n_par: 12, degree: 1, n_const: 7),
    num_kernel!("plane_parallel", plane_parallel_rows, n_res: 2, n_par: 12, degree: 0, n_const: 6),
    Kernel { name: "drag_seen", n_res: 3, n_par: 3, degree: 1, n_const: 13, res: drag_seen_res, jac: drag_seen_jac, const_jac: None, form: None },
    num_kernel!("line_on_axis", line_on_axis_rows, n_res: 4, n_par: 12, degree: 1, n_const: 6),
    num_kernel!("point_along_line", point_along_line_2, n_res: 2, n_par: 7, degree: 1, n_const: 0),
    num_kernel!("point_along_arc", point_along_arc_rows, n_res: 2, n_par: 10, degree: 1, n_const: 1),
    num_kernel!("point_along_line3", point_along_line_3, n_res: 3, n_par: 10, degree: 1, n_const: 0),
    num_kernel!("point_along_arc3", point_along_arc3_rows, n_res: 3, n_par: 20, degree: 1, n_const: 1),
    num_kernel!("mapped", mapped_rows, n_res: 2, n_par: 16, degree: 1, n_const: 0),
    num_kernel!("mapped_similar", mapped_similar_rows, n_res: 2, n_par: 12, degree: 1, n_const: 1),
    num_kernel!("mapped_circle", mapped_circle_rows, n_res: 3, n_par: 14, degree: 1, n_const: 1),
    num_kernel!("tangent_circle_at3", tangent_circle_at3_rows, n_res: 2, n_par: 18, degree: 0, n_const: 0),
    num_kernel!("chart_lift", chart_lift_rows, n_res: 3, n_par: 15, degree: 1, n_const: 0),
    num_kernel!("line_perpendicular_plane", line_perpendicular_plane_rows, n_res: 2, n_par: 12, degree: 0, n_const: 6),
    num_kernel!("parallel3_sensed", parallel3_sensed_rows, n_res: 2, n_par: 12, degree: 0, n_const: 7),
    num_kernel!("axis_coincident_sensed", axis_coincident_sensed_rows, n_res: 4, n_par: 12, degree: 1, n_const: 8),
    num_kernel!("line_on_axis_sensed", line_on_axis_sensed_rows, n_res: 4, n_par: 12, degree: 1, n_const: 7),
    num_kernel!("angle_about", angle_about_rows, n_res: 1, n_par: 18, degree: 0, n_const: 1),
    num_kernel!("angle_about_free", angle_about_free_rows, n_res: 1, n_par: 19, degree: 0, n_const: 2),
    num_kernel!("developed_length", developed_length_rows, n_res: 1, n_par: 4, degree: 1, n_const: 1),
    num_kernel!("plane_tangent_line", plane_tangent_line_rows, n_res: 2, n_par: 18, degree: 1, n_const: 0),
    num_kernel!("plane_tangent_round", plane_tangent_round_rows, n_res: 2, n_par: 21, degree: 1, n_const: 0),
    num_kernel!("plane_supports_corner", plane_supports_corner_rows, n_res: 2, n_par: 19, degree: 1, n_const: 0),
    num_kernel!("line_fraction", line_fraction_rows, n_res: 1, n_par: 9, degree: 0, n_const: 1),
    num_kernel!("line_fraction_free", line_fraction_free_rows, n_res: 1, n_par: 10, degree: 0, n_const: 2),
    num_kernel!("arc_fraction", arc_fraction_rows, n_res: 1, n_par: 18, degree: 0, n_const: 1),
    num_kernel!("arc_fraction_free", arc_fraction_free_rows, n_res: 1, n_par: 19, degree: 0, n_const: 2),
    num_kernel!("curve_place", curve_place_rows, n_res: 1, n_par: 1, degree: 0, n_const: 1),
    num_kernel!("curve_place_free", curve_place_free_rows, n_res: 1, n_par: 2, degree: 0, n_const: 2),
    num_kernel!("symmetric_axis", symmetric_axis_rows, n_res: 3, n_par: 12, degree: 1, n_const: 0),
    num_kernel!("tangent_circles_at", tangent_circles_at_rows, n_res: 1, n_par: 6, degree: 1, n_const: 0),
    num_kernel!("tangent_line_circle3", tangent_line_circle3_rows, n_res: 3, n_par: 16, degree: 1, n_const: 1),
    num_kernel!("point_on_turned_line", point_on_turned_line_rows, n_res: 1, n_par: 18, degree: 1, n_const: 0),
    num_kernel!("point_on_turned_round", point_on_turned_round_rows, n_res: 1, n_par: 16, degree: 1, n_const: 0),
    num_kernel!("line_on_line", line_on_line_rows, n_res: 2, n_par: 8, degree: 1, n_const: 0),
    num_kernel!("line_on_line3", line_on_line3_rows, n_res: 4, n_par: 12, degree: 1, n_const: 6),
    num_kernel!("point_axis_distance", point_axis_distance_rows, n_res: 1, n_par: 9, degree: 1, n_const: 1),
    num_kernel!("point_axis_distance_free", point_axis_distance_free_rows, n_res: 1, n_par: 10, degree: 1, n_const: 2),
    num_kernel!("tangent_arcs_at", tangent_arcs_at_rows, n_res: 1, n_par: 6, degree: 0, n_const: 1),
    num_kernel!("runs_on3", runs_on3_rows, n_res: 2, n_par: 18, degree: 0, n_const: 1),
    num_kernel!("runs_on", runs_on_rows, n_res: 1, n_par: 8, degree: 1, n_const: 1),
    Kernel { name: "distance_found", n_res: 1, n_par: 5, degree: 1, n_const: 2, res: distance_found_res, jac: distance_found_jac, const_jac: None, form: Some(Form::Rows(taylor::distance_found::<Jet>, Some(taylor::distance_found::<Ranged>))) },
    Kernel { name: "distance3_found", n_res: 1, n_par: 7, degree: 1, n_const: 2, res: distance3_found_res, jac: distance3_found_jac, const_jac: None, form: num_form!(distance3_found_rows) },
    Kernel { name: "tangent_line_circle_magnitude", n_res: 1, n_par: 7, degree: 1, n_const: 0, res: tangent_line_circle_magnitude_res, jac: tangent_line_circle_magnitude_jac, const_jac: None, form: Some(Form::Rows(taylor::tangent_line_circle_magnitude::<Jet>, Some(taylor::tangent_line_circle_magnitude::<Ranged>))) },
    num_kernel!("tangent_line_circle3_magnitude", tangent_line_circle3_magnitude_rows, n_res: 3, n_par: 16, degree: 1, n_const: 0),
    num_kernel!("arc_pole", arc_pole_rows, n_res: 2, n_par: 8, degree: 1, n_const: 1),
    num_kernel!("line_pole", line_pole_rows, n_res: 2, n_par: 12, degree: 1, n_const: 0),
];

/// One row of a kernel: residual and Jacobian for a single constraint's local values.  The
/// scalar view of the vectorized kernels, kept for the finite-difference checker and reporting.
pub fn eval_one(id: usize, v: &[f64], c: &[f64]) -> (Vec<f64>, Vec<f64>) {
    eval_with(&KERNELS[id], v, c)
}

/// `eval_one` over a kernel in hand — one built rather than registered (`dual_kernel`).
pub fn eval_with(k: &Kernel, v: &[f64], c: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let mut r = vec![0.0; k.n_res];
    let mut j = vec![0.0; k.n_res * k.n_par];
    (k.res)(1, v, c, &mut r);
    (k.jac)(1, v, c, &mut j);
    (r, j)
}
