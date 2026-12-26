//! **A face carried by a constant twist** (#846): a region whose one term is what a drawn face
//! occupies under a motion over an interval of its roll stated in place — `some t in (a, b): p in
//! sec at(under: m) t`, `RegionShape::Swept` — where the motion is a screw, a slide or a turn at a
//! constant rate (`motion::Family::twist`).  The section is rigid, so what it sweeps is the face's
//! profile where the interval begins carried by the motion to where it ends: built exactly as the
//! kernel's carried profile (`brep::build::carried`, the recipe's `carried` node) — a screw's walls
//! the screw's sheets of its edges, as a face family the statements say a screw carries is built
//! (`family::stated_carry`), with no station solved — and held to its field before it stands
//! (`built`).  It names no running parameter, so it stands in a component's body as anywhere.
//!
//! The field reads a screw's or a slide's point by point (`Reading`).  A slide's face crossed by
//! its direction, or a screw's square to its axis, is crossed once by each point's path, so one
//! roll carries the point back to the face's plane; a screw's face in a plane holding its axis (a
//! thread drawn through it) is reached once a turn, so the rolls a turn apart that could carry the
//! point back into it are read and the least taken.  Either way the point is within the sweep
//! where such a roll is in the interval and the point carried back is in the face.  A turn about a
//! line in the face's plane is read as before (`region::general`); it is built here too, so an
//! interval that does not begin at nothing is exact.  **A turn about a line off it** (#49 item 8)
//! carries each point back to the plane twice a turn, at two points mirror images in the plane
//! through the line square to the face's: a face on one side of that plane is met there once, and
//! is read there (`Round`).
//!
//! Refused, with its reason, where the sweep would meet itself or has no volume: a screw's face
//! leaning on its axis, one through the axis that reaches it or — carried more than a turn — spans
//! as much as the screw rises a turn, a slide along the face's own plane, a turn about a line
//! square to it, and one about a line off it whose face reaches the plane through the line square
//! to its own, where the two sides sweep one place.
use crate::brep::geom::Carry;
use crate::brep::recipe::Writer;
use crate::model::{RegionShape, Sketch, SolidDef};
use crate::motion::Screw;
use crate::plane::Basis;
use crate::space::{dot, sub};
use std::f64::consts::TAU;
use std::rc::Rc;
#[allow(unused_imports)]
use crate::fmath::Det;

type V = [f64; 3];

/// A face carried over an interval of a constant twist: the face, the motion and its screw (a turn
/// of no advance, a slide of no ratio), the interval of the roll in order (radians), and how the
/// motion crosses the face's plane — none for a turn about a line in it, whose field `general` reads.
#[derive(Clone, Debug)]
pub struct Carried {
    pub face: u32,
    pub motion: u32,
    pub screw: Screw,
    pub roll: [f64; 2],
    crossing: Option<Crossing>,
}

/// How a screw's or a slide's path crosses the section's plane: once (`Level`: a slide's crossing
/// plane, a screw's plane square to its axis), or once a turn where the plane holds a screw's axis
/// (`Axial`: the half-plane the section lies in and its reach there), or a turn about a line off the
/// plane holds each point's circle to it (`Round`).
#[derive(Clone, Copy, Debug)]
enum Crossing {
    Level,
    Axial(Axial),
    Round(Round),
}

/// A turn's section off the line it turns about: which side of the plane through the line square to
/// its own it stands, how near that plane it comes and the heights it spans (`field::section_span`).
fn round(sk: &Sketch, face: u32, b: &Basis, screw: &Screw) -> Result<Round, String> {
    let (n, d) = (b.normal(), screw.axis);
    let square = crate::space::cross(d, n);
    if crate::space::norm(square) <= 1e-9 {
        return Err("a face turned about a line square to its plane slides on itself and sweeps no \
            volume".into());
    }
    let out = crate::space::unit(square);
    let [across, heights] =
        crate::solid::field::section_span(sk, face as usize, screw.origin, [out, d])?;
    let tol = 1e-9 * (1.0 + across[0].abs().max(across[1].abs()));
    let (out, near) = if across[0] > tol {
        (out, across[0])
    } else if across[1] < -tol {
        (out.map(|x| -x), -across[1])
    } else {
        return Err("a face turned about a line off its plane stands clear of the plane through \
            the line square to its own, on one side of it: past it, its sweep meets itself".into());
    };
    let up = crate::space::cross(d, out);
    let (nd, nf) = (dot(n, d), dot(n, up));
    // how far off the line the plane stands, across `up`, at the height `h`: `lift + lean h`
    let (lift, lean) = (dot(n, sub(b.o, screw.origin)) / nf, -nd / nf);
    Ok(Round::new([out, up, d], near, heights, [lift, lean]))
}

/// A screw's section in a plane holding its axis: the half-plane it lies in, how near the axis it
/// comes and the heights it spans (exact, off its loops' edges: `field::section_span`), refused
/// where it reaches the axis or across it, or — carried more than a turn — where it spans as much
/// as the screw rises a turn, so the sweep would meet itself.
fn axial(sk: &Sketch, face: u32, normal: V, screw: &Screw, roll: [f64; 2])
    -> Result<Axial, String> {
    // across the plane from the axis, square to it
    let out = crate::space::unit(crate::space::cross(normal, screw.axis));
    let [across, heights] =
        crate::solid::field::section_span(sk, face as usize, screw.origin, [out, screw.axis])?;
    let tol = 1e-9 * (1.0 + across[0].abs().max(across[1].abs()));
    let (out, near) = if across[0] > tol {
        (out, across[0])
    } else if across[1] < -tol {
        (out.map(|x| -x), -across[1])
    } else {
        return Err("a face swept by a screw about a line in its plane lies on one side of the \
            line: one that reaches the axis, or across it, sweeps a body that meets itself".into());
    };
    // what it rises a turn
    let rise = (screw.advance / TAU * screw.period()).abs();
    if roll[1] - roll[0] > screw.period() + 1e-12 && heights[1] - heights[0] >= rise - tol {
        return Err(format!("a face carried more than a turn up a screw spans less along its axis \
            than the screw rises a turn ({}): this one spans {}, so its sweep meets itself",
            crate::vocab::num(rise), crate::vocab::num(heights[1] - heights[0])));
    }
    Ok(Axial::new(out, near, heights, screw))
}

/// The constant twist motion `m` is, where it is one.
fn twist(sk: &Sketch, m: u32) -> Option<Screw> {
    crate::motion::Family::read(sk, m as usize).ok()?.twist()
}

/// Region solid `solid`'s one term, where it is a face swept over an interval of a motion and held
/// (`defined::held`): the motion, the interval and the face.  Read off the definition alone.
fn swept(sk: &Sketch, solid: usize) -> Option<(u32, [f64; 2], u32)> {
    let SolidDef::Region { terms, .. } = &sk.solids.get(solid)?.def else { return None };
    let [t] = terms.as_slice() else { return None };
    let RegionShape::Swept { motion, roll, face } = t.shape else { return None };
    super::defined::held(t).then_some((motion, roll, face))
}

impl Carried {
    /// Face `face` under motion `m` over the interval `roll` of its roll, where `m` advances — a
    /// screw or a slide — or turns it about a line off its plane, whose field this reads: `None` for
    /// a turn about a line in it as for any motion no constant twist, else the sweep or why it is
    /// refused.
    pub fn advancing(sk: &Sketch, m: u32, roll: [f64; 2], face: u32)
        -> Option<Result<Carried, String>> {
        let f = sk.faces.get(face as usize)?;
        let within = |s: &Screw| super::defined::lies_in(&super::reads::face_basis(sk, f), s.origin, s.axis);
        twist(sk, m).filter(|s| !(s.is_turn() && within(s))).map(|s| Carried::checked(sk, m, s, roll, face))
    }

    /// Region solid `solid`, where its one term is a face carried over an interval of a constant
    /// twist: the sweep, or why it is refused.  `None` for any other region.
    pub fn of(sk: &Sketch, solid: usize) -> Option<Result<Carried, String>> {
        let (m, roll, face) = swept(sk, solid)?;
        twist(sk, m).map(|s| Carried::checked(sk, m, s, roll, face))
    }

    fn checked(sk: &Sketch, m: u32, screw: Screw, roll: [f64; 2], face: u32)
        -> Result<Carried, String> {
        let b = super::reads::face_basis(sk, sk.faces.get(face as usize).ok_or("no such face")?);
        let roll = [roll[0].min(roll[1]), roll[0].max(roll[1])];
        if !(roll[1] > roll[0]) || !roll.iter().all(|r| r.is_finite()) {
            return Err("a face swept over an interval of a roll is swept over one of some length"
                .into());
        }
        let across = dot(b.normal(), screw.axis).abs();
        let crossing = if screw.is_turn() {
            match super::defined::lies_in(&b, screw.origin, screw.axis) {
                true => None,
                false => Some(Crossing::Round(round(sk, face, &b, &screw)?)),
            }
        } else if screw.is_slide() {
            if across <= 1e-9 {
                return Err("a face slid along its own plane sweeps no volume: a slide sweeps a \
                    face whose plane its direction crosses".into());
            }
            Some(Crossing::Level)
        } else if (1.0 - across).abs() <= 1e-9 {
            Some(Crossing::Level)
        } else if super::defined::lies_in(&b, screw.origin, screw.axis) {
            Some(Crossing::Axial(axial(sk, face, b.normal(), &screw, roll)?))
        } else {
            return Err("a face swept by a screw is read where its plane is square to the screw's \
                axis or holds it, so the screw carries each point across it once a turn: a \
                section leaning on the axis is not read yet".into());
        };
        Ok(Carried { face, motion: m, screw, roll, crossing })
    }

    /// The recipe's `carried` node (`brep::build::carried`): the face's profile, the motion's pose
    /// where the interval begins, and its carry from there to where it ends.
    pub fn node(&self, sk: &Sketch, w: &Writer) -> Result<crate::brep::recipe::Node, String> {
        let start = crate::motion::Family::read(sk, self.motion as usize)?.at(self.roll[0])?;
        Ok(crate::brep::recipe::Node::Carried {
            profile: super::cad::profile(sk, self.face as usize, w)?,
            start: w.matrix(super::cad::placement_matrix(start, w.scale)),
            carry: super::cad::carry(self.carry(), w),
        })
    }

    /// The motion's carry over the interval, in model units: a screw's turn and step, a turn's, or
    /// a slide's step.
    pub fn carry(&self) -> Carry {
        let s = &self.screw;
        let run = self.roll[1] - self.roll[0];
        let advance = s.advance * run / TAU;
        if s.is_slide() {
            return Carry::Line { delta: s.axis.map(|x| x * advance) };
        }
        Carry::Screw { center: s.origin, axis: s.axis, angle: s.ratio * run, advance }
    }

    /// The field's reading of the sweep (that of a turn about a line in the plane is `general`'s): the
    /// section's plane and region, and the planes the sweep is within.
    pub(crate) fn reading(&self, sk: &Sketch) -> Result<Reading, String> {
        let Some(crossing) = self.crossing else {
            return Err("a face swept by a turn is read about its line by the region's field".into());
        };
        let (b, region, reach) = crate::solid::field::section(sk, self.face as usize)?;
        let s = &self.screw;
        let along = |t: f64| s.advance * t / TAU;
        let mut planes = Vec::new();
        match reach {
            None => {}
            // the box of the section's square, at each end of the slide
            Some(r) if s.is_slide() => for k in 0..3 {
                let ends = self.roll.map(|t| b.o[k] + s.axis[k] * along(t));
                let mut e = [0.0; 3];
                e[k] = 1.0;
                planes.push((e, ends[0].max(ends[1]) + r));
                e[k] = -1.0;
                planes.push((e, -(ends[0].min(ends[1]) - r)));
            },
            // within the cylinder about the axis the section's square turns in, between the
            // heights it is carried to
            Some(r) => {
                let (lo, hi) = (b.o.map(|x| x - r), b.o.map(|x| x + r));
                let (h, reach) = s.extent(lo, hi, crate::envelope::Motion::identity());
                let (e1, e2) = crate::space::across(s.axis);
                for e in [e1, e2, e1.map(|x| -x), e2.map(|x| -x)] {
                    planes.push((e, dot(e, s.origin) + reach));
                }
                let steps = self.roll.map(along);
                planes.push((s.axis, h[1] + steps[0].max(steps[1])));
                planes.push((s.axis.map(|x| -x), -(h[0] + steps[0].min(steps[1]))));
            }
        }
        let normal = b.normal();
        let frame = crate::brep::geom::Frame::about(s.origin, s.axis);
        Ok(Reading { carried: self.clone(), crossing, basis: b, normal, frame, region, planes })
    }
}

/// Region solid `solid` built as a face carried over an interval of a constant twist, where it is
/// one (`Carried::of`): standing only where its field agrees with the kernel's construction
/// (`agreement::gate_node`), as a region in general position is held (`bounded`).  Remembered
/// against what it reads (`Caches::carried`).
pub fn built(sk: &Sketch, solid: usize) -> Option<Result<Rc<Carried>, String>> {
    swept(sk, solid)?;
    sk.caches.carried.get_or(solid, super::MemoKey::of(sk, solid), || {
        Carried::of(sk, solid).map(|c| c.and_then(|c| {
            super::agreement::gate_node(sk, solid, &c.node(sk, &Writer::world(1.0))?)?;
            Ok(Rc::new(c))
        }))
    })
}

/// **The faces a carried face's sweep is named by** (`defined`'s rule): region solid `solid`'s,
/// where its one term is a face swept over an interval of a motion — its section's sides by the
/// edges they are swept from, then `start` where the interval begins and `end` where it ends, a
/// turn through a whole one or more capped by neither.  Read off the definition alone, whatever
/// the motion: what the field reads and what the kernel builds are named alike.
pub fn face_names(sk: &Sketch, solid: usize) -> Option<Vec<String>> {
    let (motion, roll, face) = swept(sk, solid)?;
    let f = sk.faces.get(face as usize)?;
    let mut v: Vec<String> = f.boundaries().flat_map(|(_, n)| n.iter().cloned()).collect();
    let whole = twist(sk, motion)
        .is_some_and(|s| s.is_turn() && roll[1] - roll[0] >= s.period() - 1e-12);
    if !whole {
        v.extend(["start".to_string(), "end".to_string()]);
    }
    v.dedup();
    Some(v)
}

/// **A sweep read point by point** (a screw's, a slide's, a turn's about a line off the face's
/// plane): negative within it.  A point's path
/// crosses the section's plane at one roll (`Crossing::Level`), or once a turn into the half-plane
/// the section lies in (`Crossing::Axial`) or on the side of the line it stands on
/// (`Crossing::Round`); it is within the sweep where such a roll is in the
/// interval and the motion carries it back there into the face — the region's value at the point
/// carried back, or how far along its path the roll falls outside the interval, the least over the
/// rolls that could carry it into the face.
pub(crate) struct Reading {
    carried: Carried,
    /// How the motion crosses the section's plane, with its reach there.
    crossing: Crossing,
    basis: Basis,
    /// The section's plane's normal, and the frame about the screw's axis its angles are read in.
    normal: V,
    frame: crate::brep::geom::Frame,
    region: crate::solid::field::PlanarField,
    /// The half-spaces the sweep is within, `n · x ≤ d`, where the section's reach is known.
    pub planes: Vec<(V, f64)>,
}

impl Reading {
    /// How far the roll `t` falls outside the interval at `speed` (a length a radian of the roll).
    fn beyond(&self, t: f64, speed: f64) -> f64 {
        let [t0, t1] = self.carried.roll;
        speed * (t0 - t).max(t - t1)
    }

    /// At `p`, carried back over the roll `t`: the region's value there, or how far the roll falls
    /// outside the interval.
    fn at(&self, p: V, t: f64, speed: f64) -> f64 {
        let (x, y) = self.basis.view_coords(self.carried.screw.carry(p, -t));
        self.region.value([x, y]).max(self.beyond(t, speed))
    }

    /// The reading at `p`: negative within the sweep.
    pub fn value(&self, p: V) -> f64 {
        let s = &self.carried.screw;
        match &self.crossing {
            Crossing::Level => {
                let rate = dot(self.normal, s.axis) * (s.advance / TAU);
                self.at(p, dot(self.normal, sub(p, self.basis.o)) / rate, rate.abs())
            }
            Crossing::Axial(a) => self.through_axis(a, p),
            Crossing::Round(r) => self.about_line(r, p),
        }
    }

    /// **A turn's reading at `p`, its line off the section's plane: finite everywhere and
    /// one-Lipschitz**, as `through_axis`'s.
    ///
    /// `p` at the height `z` and the radius `ρ` turns through the plane where it stands
    /// `s = lift + lean z` across the line, so `x = √(ρ² − s²)` out along it, on the section's
    /// side.  Read there with `z` held to the heights the section spans and `x` no less than
    /// `inner`, half how near the section comes, the point moves at most `stretch` a length, and the
    /// section's value and how far `x` falls short of the section are taken over that; past the
    /// heights the reading is no less than the way past them.
    ///
    /// Through part of a turn the roll that carries the plane's point to `p` is `p`'s angle less that
    /// of the point, `atan2(s, x)`, and how far it falls outside the interval is read as an arc at
    /// the radius (`arc`) where it too is one-Lipschitz — for `ρ` of `inner` or more: within that the
    /// section's reading is `floor` or more, and the arc is taken no greater than it.
    fn about_line(&self, r: &Round, p: V) -> f64 {
        let s = &self.carried.screw;
        let q = sub(p, s.origin);
        let [x, y, z] = r.axes.map(|a| dot(q, a));
        let h = z.clamp(r.heights[0], r.heights[1]);
        let off = r.lift[0] + r.lift[1] * h;
        let out = (x * x + y * y - off * off).max(r.inner * r.inner).sqrt();
        let at: V = std::array::from_fn(|k| s.origin[k] + out * r.axes[0][k] + off * r.axes[1][k]
                                        + h * r.axes[2][k]);
        let (u, v) = self.basis.view_coords(at);
        let section = self.region.value([u, v]).max(r.near - out) / r.stretch;
        let section = if z == h { section } else { section.max((z - h).abs()) };
        let [a, b] = self.carried.roll.map(|t| t * s.ratio);
        let (a, b) = (a.min(b), a.max(b));
        if b - a >= TAU - 1e-12 {
            return section;
        }
        let turned = (y.datan2(x) - off.datan2(out) - a).rem_euclid(TAU) + a;
        let past = if turned <= b {
            -(turned - a).min(b - turned)
        } else {
            (turned - b).min(a + TAU - turned)
        };
        section.max((r.arc * past).min(r.floor))
    }

    /// **An axial crossing's reading at `p`: finite everywhere and one-Lipschitz**, as every term
    /// of a region is (`field::region`: a box is enclosed by its centre's value within its
    /// half-diagonal, and a sweep's source by its value within its travel).
    ///
    /// The rolls a turn apart carry `p` back into the section's half-plane, to the radius `ρ` it
    /// stands at and a height that falls with the roll.  Each has a term: the section's value at
    /// the point carried back (held to the strip the section lies in: no nearer the axis than it
    /// comes, between the heights it spans — its field, a convex loop's sides' greatest, reads
    /// less than the distance past a corner), or how far the roll falls outside the interval.  As
    /// `p` moves a length round the axis at `ρ` its height in the half-plane moves `c / ρ` (`c`
    /// the screw's rise a radian), so no further out than `ρ₀` (`Axial::inner`, half the section's
    /// least radius) the section's value moves at most `√(1 + c²/ρ₀²)` a length, and is taken over
    /// that; the roll past the interval is read as the arc it turns at `ρ₀`, less than the point's
    /// own.  The reading is the least term over **every** such roll — where the angle wraps, each
    /// roll passes to the next, so the least is continuous — and is found exactly: a term is no
    /// less than its height's way past the section's and its arc past the interval, a bound least
    /// at one roll and rising either way from it, so the rolls are read outward from there until
    /// the bound reaches the best.
    ///
    /// Within `ρ₀` the reading is a floor (`Axial::floor`): positive, rising with `ρ`, and below
    /// every term there (each reads at least the strip's inner side).  The least of the two is
    /// one-Lipschitz across the axis too, and negative exactly where a roll within the interval
    /// carries the point back into the face.
    fn through_axis(&self, a: &Axial, p: V) -> f64 {
        let s = &self.carried.screw;
        let l = self.frame.local(p);
        let rho = l[0].dhypot(l[1]);
        let floor = a.floor(rho);
        if rho <= a.inner {
            return floor;
        }
        let period = s.period();
        let first = (l[1].datan2(l[0]) - a.side) / s.ratio;
        // the rolls that carry `p` back to the heights the section spans
        let back = a.heights.map(|h| (l[2] - h) / a.rise);
        let (b0, b1) = (back[0].min(back[1]), back[0].max(back[1]));
        // carried back over a roll, `p` stands at `rho` in the half-plane, at a height falling with
        // the roll: where it stands in the section's plane, at the axis's height, and the axis
        let (x0, y0) = self.basis.view_coords(crate::space::add(s.origin, a.out.map(|x| x * rho)));
        let up = [dot(s.axis, self.basis.u), dot(s.axis, self.basis.v)];
        let wide = a.near - rho;
        let term = |t: f64, beyond: f64| {
            let h = l[2] - a.rise * t;
            let strip = wide.max(h - a.heights[1]).max(a.heights[0] - h);
            let value = self.region.value([x0 + h * up[0], y0 + h * up[1]]);
            (value.max(strip) / a.stretch).max(beyond)
        };
        // where a term's bound is least: where the heights' rolls and the interval's meet, or
        // between their nearer ends at the roll the two ways past are as far
        let [t0, t1] = self.carried.roll;
        let least = if b1 < t0 {
            (a.climb * b1 + a.arc * t0) / (a.climb + a.arc)
        } else if b0 > t1 {
            (a.climb * b0 + a.arc * t1) / (a.climb + a.arc)
        } else {
            0.5 * (b0.max(t0) + b1.min(t1))
        };
        // a term is no less than its bound, a number only past the heights or the interval
        // (within both, a term is as deep as the section): read the roll `k` turns from `first`
        // where its bound is below the best
        let mut best = f64::INFINITY;
        let mut read = |k: f64| {
            let t = first + k * period;
            let beyond = self.beyond(t, a.arc);
            let bound = (a.climb * (b0 - t).max(t - b1)).max(beyond);
            let below = !(bound > 0.0 && bound >= best);
            if below {
                best = best.min(term(t, beyond));
            }
            below
        };
        let k0 = ((least - first) / period).round();
        read(k0);
        for way in [-1.0, 1.0] {
            let mut k = k0 + way;
            while read(k) {
                k += way;
            }
        }
        best.min(floor)
    }
}

/// **An axial crossing as its reading takes it** (`Reading::through_axis`): the half-plane the
/// section lies in (`side`, its angle about the axis, and `out`, the unit way out into it), how
/// near the axis the section comes and the heights it spans (`near`, `heights`), the radius within
/// which the reading is its floor (`inner`), the stretch the section's value is taken over outside
/// it, the screw's rise a radian of its roll (`rise`), and how fast a roll moves a point's height
/// taken over the stretch (`climb`) and turns a point at `inner` (`arc`).
#[derive(Clone, Copy, Debug)]
struct Axial {
    side: f64,
    out: V,
    near: f64,
    heights: [f64; 2],
    inner: f64,
    stretch: f64,
    rise: f64,
    climb: f64,
    arc: f64,
}

impl Axial {
    fn new(out: V, near: f64, heights: [f64; 2], s: &Screw) -> Axial {
        let side = s.angle(crate::space::add(s.origin, out));
        let rise = s.advance / TAU;
        let inner = 0.5 * near;
        // the screw's rise a radian of its turn, against the radius
        let stretch = (1.0 + (rise / s.ratio / inner).dpowi(2)).sqrt();
        let (climb, arc) = (rise.abs() / stretch, inner * s.ratio.abs());
        Axial { side, out, near, heights, inner, stretch, rise, climb, arc }
    }

    /// **The floor at `rho` from the axis**: what the strip's inner side reads at `inner` (`q`),
    /// rising a length a length outside it, and falling inside it no faster than leaves it half
    /// of `q` on the axis — so positive everywhere, one-Lipschitz, and at most `q` within `inner`,
    /// where every term reads `q` or more.
    fn floor(&self, rho: f64) -> f64 {
        let q = (self.near - self.inner) / self.stretch;
        if rho >= self.inner {
            q + (rho - self.inner)
        } else {
            q - (q / (2.0 * self.inner)).min(1.0) * (self.inner - rho)
        }
    }
}

/// **A turn's crossing as its reading takes it** (`Reading::about_line`): the way out along the
/// section's plane from the line, the way across and the line's own (`axes`), how near the plane
/// across the section comes and the heights it spans, how far across the plane stands at nothing and
/// how much further a length up the line (`lift`), the least way out read (`inner`), the stretch a
/// point's place in the plane is taken over, the radius the roll past the interval is an arc at, and
/// the section's least reading within `inner` of the line.
#[derive(Clone, Copy, Debug)]
struct Round {
    axes: [V; 3],
    near: f64,
    heights: [f64; 2],
    lift: [f64; 2],
    inner: f64,
    stretch: f64,
    arc: f64,
    floor: f64,
}

impl Round {
    fn new(axes: [V; 3], near: f64, heights: [f64; 2], lift: [f64; 2]) -> Round {
        let inner = 0.5 * near;
        // the furthest across the plane stands over the heights, against the least way out
        let far = heights.map(|h| (lift[0] + lift[1] * h).abs()).into_iter().fold(0.0, f64::max);
        let steep = far / inner;
        // the place `(x, s, z)` against `ρ` and against `z`
        let stretch = ((1.0 + steep * steep)
            + (1.0 + lift[1] * lift[1] * (1.0 + steep * steep))).sqrt();
        Round { axes, near, heights, lift, inner, stretch, arc: inner / (1.0 + stretch),
                floor: (near - inner) / stretch }
    }
}
