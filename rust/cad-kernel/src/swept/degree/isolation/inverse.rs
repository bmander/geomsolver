//! Outer bounds for inverse pcurves. The source contract requires a
//! continuous lift on the face with mismatch bounded by the source
//! allowance. Never choose one of several spline feet by proximity.
//! The algebra is in lean/InverseTrim.lean.
use super::*;
use crate::{
    enclose::frame_local,
    topo::{Coedge, Pcurve},
};
use std::{
    collections::HashMap,
    sync::{Arc, Mutex, OnceLock},
};

#[path = "inverse/trace_jet.rs"]
mod trace_jet;
pub(super) use trace_jet::Trace;

type UvBox = [Iv; 2];

// Every regular source edge has exactly two oppositely directed
// uses. A use and its exact parameter interval identify the pcurve
// bound independently of the ray and the time of the visit.
type Key = (usize, usize, bool, [u64; 2]);
pub(super) struct InverseCache {
    sheets: Vec<OnceLock<Option<Sheet>>>,
    arcs: Mutex<HashMap<Key, Option<UvBox>>>,
    traces: Mutex<HashMap<(usize, usize), Option<Arc<TraceCover>>>>,
}
impl InverseCache {
    pub(super) fn new(n: usize) -> Self {
        Self {
            sheets: (0..n).map(|_| OnceLock::new()).collect(),
            arcs: Mutex::default(),
            traces: Mutex::default(),
        }
    }
}

// On the forward half-plane the relative angle is bounded in absolute
// value by |tan(angle)|. atan2 proposes a center only. Check the cone
// and the nearest lift using outward arithmetic, even at the seam.
fn angle(x: Iv, y: Iv, reference: Iv) -> Option<Iv> {
    use crate::util::fmath::Det;
    use std::f64::consts::{PI, TAU};
    let seed = y.mid().datan2(x.mid());
    let center = Iv::point(seed + TAU * ((reference.mid() - seed) / TAU).round());
    let (s, c) = center.sin_cos();
    let forward = c * x + s * y;
    if forward.lo() <= 0. {
        return None;
    }
    let width = ((c * y - s * x) / forward).mag();
    let bound = center + Iv::new(-width, width);
    ((bound - reference).mag() < PI.next_down()).then_some(bound)
}

// A cone can use either half of the meridian. Compare the
// squared distances without subtracting nearly equal quantities.
fn cone(x: Iv, y: Iv, z: Iv, reference: Iv, r: f64, a: f64) -> Option<UvBox> {
    let (s, c) = Iv::point(a).sin_cos();
    let r = Iv::point(r);
    let sign = c * (r * c + z * s);
    if sign.has_zero() {
        return None;
    }
    let rho = (x.square() + y.square()).sqrt();
    let (x, y, rho) = if sign.lo() > 0. {
        (x, y, rho)
    } else {
        (-x, -y, -rho)
    };
    Some([angle(x, y, reference)?, (rho - r) * s + z * c])
}

struct Chart {
    uv: UvBox,
    image: I3,
    center: I3,
    dual: [I3; 2],
    error: [[Iv; 2]; 2],
}

impl Chart {
    fn build(s: &Surface, domain: [Span; 2]) -> Option<Self> {
        let uv = domain.map(iv);
        let middle = uv.map(|x| [x.mid(); 2]);
        let wide = s.enclose(domain);
        let at = s.enclose(middle);
        if !wide.proved || !at.proved || wide.at.iter().any(|x| x.0.is_none()) {
            return None;
        }
        // Any finite rows work. A bad inverse merely weakens contraction.
        let [a, b] = at.d.map(|d| d.map(Iv::mid));
        let n = cross(a, b);
        let inv = 1. / dot(n, n);
        let dual = [cross(b, n), cross(n, a)].map(|r| {
            let v = scale(r, inv);
            if v.iter().all(|x| x.is_finite()) {
                c3(v)
            } else {
                zero()
            }
        });
        let error = [0, 1].map(|i| {
            [0, 1].map(|j| Iv::point(if i == j { 1. } else { 0. }) - dot3(dual[i], wide.d[j]))
        });
        Some(Self {
            uv,
            image: wide.at,
            center: at.at,
            dual,
            error,
        })
    }

    // If S(q) is in target, apply the mean-value identity row by
    // row, intersecting each necessary box with its predecessor.
    fn contract(&self, target: I3) -> Option<UvBox> {
        let mid = self.uv.map(|x| Iv::point(x.mid()));
        let delta = sub3(target, self.center);
        let base = [0, 1].map(|i| mid[i] + dot3(self.dual[i], delta));
        let mut q = self.uv;
        for _ in 0..8 {
            let old = q;
            for i in 0..2 {
                let [a, b] = self.error[i];
                let w = base[i] + a * (q[0] - mid[0]) + b * (q[1] - mid[1]);
                if w.hi() < q[i].lo() || w.lo() > q[i].hi() {
                    return None;
                }
                q[i] = q[i].meet(w);
            }
            if (0..2).all(|i| q[i].hi() - q[i].lo() >= 0.99 * (old[i].hi() - old[i].lo())) {
                break;
            }
        }
        Some(q)
    }

    fn accumulate(&self, s: &Surface, target: I3, result: &mut Option<UvBox>) {
        let Some(mut q) = self.contract(target) else {
            return;
        };
        // A small query can have a much better-conditioned
        // inverse than its parent chart. Recenter on the surviving
        // rectangle, preserving all branches on every iteration.
        for _ in 0..3 {
            if !(0..2).any(|k| q[k].hi() - q[k].lo() > 1e-4 * (self.uv[k].hi() - self.uv[k].lo())) {
                break;
            }
            let Some(local) = Chart::build(s, q.map(|x| [x.lo(), x.hi()])) else {
                break;
            };
            let Some(next) = local.contract(target) else {
                return;
            };
            let old = q;
            q = next;
            if (0..2).all(|k| q[k].hi() - q[k].lo() >= 0.75 * (old[k].hi() - old[k].lo())) {
                break;
            }
        }
        *result = Some(match *result {
            Some(b) => [0, 1].map(|k| b[k].hull(q[k])),
            None => q,
        });
    }
}

fn bounds(p: I3) -> Bounds<3> {
    Bounds {
        lo: p.map(Iv::lo),
        hi: p.map(Iv::hi),
    }
}

fn continuous(knots: &[f64], degree: usize, [lo, hi]: Span) -> bool {
    !knots
        .windows(degree + 1)
        .any(|w| lo < w[0] && w[0] < hi && w[0] == w[degree])
}

// S(u,v) = C(u) + v z. Eliminate the unbounded coordinate before
// constructing finite charts. The union must cover every knot span,
// including any whose tangent is parallel to the extrusion direction.
fn extrusion(s: &Surface, target: I3) -> Option<UvBox> {
    let Surface::Extrusion(f, c) = s else {
        return None;
    };
    let Curve::BSpline(b) = c.as_ref() else {
        return None;
    };
    let z = c3(f.z);
    let denom = dot3(z, z);
    if b.periodic || denom.lo() <= 0. || !continuous(&b.knots, b.degree, b.domain()) {
        return None;
    }
    let [lo, hi] = b.domain();
    let mut result = None;
    let mut pending = Vec::new();
    for k in b.knots.windows(2) {
        if lo <= k[0] && k[0] < k[1] && k[1] <= hi {
            pending.push(([k[0], k[1]], 0));
        }
    }
    while let Some((u, depth)) = pending.pop() {
        let base = c.enclose([u]);
        if !base.proved {
            return None;
        }
        let v = (dot3(z, sub3(target, base.at)) / denom).bounds()?;
        let chart = Chart::build(s, [u, v])?;
        if !bounds(target).overlaps(bounds(chart.image)) {
            continue;
        }
        let mid = iv(u).mid();
        if depth < 6 && u[0] < mid && mid < u[1] && chart.error[0][0].mag() > 0.45 {
            pending.push(([u[0], mid], depth + 1));
            pending.push(([mid, u[1]], depth + 1));
        } else {
            chart.accumulate(s, target, &mut result);
        }
    }
    result
}

struct Sheet {
    tree: Bvh<3>,
    charts: Vec<Chart>,
}

impl Sheet {
    fn build(s: &Surface) -> Option<Self> {
        let Surface::BSpline(_, net) = s else {
            return None;
        };
        // A jump at a full-multiplicity interior knot invalidates
        // the mean-value enclosure. C0 joins are safe with one-sided
        // derivative bounds on all the spans the box meets.
        for (k, (knots, d)) in [(&net.uknots, net.du), (&net.vknots, net.dv)]
            .into_iter()
            .enumerate()
        {
            if !continuous(knots, d, net.domain()[k]) {
                return None;
            }
        }
        let mut pending = vec![(net.domain(), 0)];
        let mut charts = Vec::new();
        while let Some((mut domain, depth)) = pending.pop() {
            // Keep all boxes at the depth limit, including singular
            // charts. Subdivision quality affects tightness only.
            if depth >= 6 {
                let chart = Chart::build(s, domain)?;
                if depth >= 11 || chart.error.iter().all(|[a, b]| a.mag() + b.mag() < 0.45) {
                    charts.push(chart);
                    continue;
                }
            }
            let k = depth % 2;
            let mid = iv(domain[k]).mid();
            if !(domain[k][0] < mid && mid < domain[k][1]) {
                return None;
            }
            let mut right = domain;
            right[k][0] = mid;
            domain[k][1] = mid;
            pending.push((right, depth + 1));
            pending.push((domain, depth + 1));
        }
        let tree = Bvh::new(charts.iter().map(|c| bounds(c.image)));
        Some(Self { tree, charts })
    }

    fn inverse(&self, s: &Surface, target: I3) -> Option<UvBox> {
        let mut result: Option<UvBox> = None;
        let area = bounds(target);
        self.tree.query_box(area, |i| {
            let c = &self.charts[i];
            if !area.overlaps(bounds(c.image)) {
                return;
            }
            c.accumulate(s, target, &mut result);
        });
        result
    }
}

// Cylinder-frame projection of a spline. With independent interval
// rows the inverse also bounds displacements between two feet in
// the rectangle (TraceBranch.offset), including across C0 knots.
struct RadialInverse {
    inverse: [[Iv; 2]; 2],
    positive: bool,
}

fn radial_rows(f: &crate::geom::Frame, q: &Source<2>) -> [[Iv; 2]; 2] {
    [f.x, f.y].map(|axis| q.d.map(|d| dot3(c3(axis), d)))
}

impl RadialInverse {
    fn over(sheet: &Surface, f: &crate::geom::Frame, uv: UvBox) -> Option<Self> {
        let Surface::BSpline(_, net) = sheet else {
            return None;
        };
        let domain = uv.map(|q| [q.lo(), q.hi()]);
        if !continuous(&net.uknots, net.du, domain[0])
            || !continuous(&net.vknots, net.dv, domain[1])
        {
            return None;
        }
        let wide = sheet.enclose(domain);
        if !wide.proved {
            return None;
        }
        let [[a, b], [c, d]] = radial_rows(f, &wide);
        let det = a * d - b * c;
        if det.has_zero() {
            return None;
        }
        Some(Self {
            inverse: [[d / det, -b / det], [-c / det, a / det]],
            positive: det.lo() > 0.,
        })
    }
    fn offset(&self, [dx, dy]: UvBox) -> UvBox {
        self.inverse.map(|[a, b]| a * dx + b * dy)
    }
}

// The measured edge parameter is unnecessary. Contract all possible
// points above one angular interval. Only disjoint boxes are discarded.
fn projected_height(sheet: &Surface, f: &crate::geom::Frame, uv: UvBox, xy: UvBox) -> Option<Iv> {
    let uv = projected_uv(sheet, f, uv, xy)?;
    let q = sheet.enclose(uv.map(|u| [u.lo(), u.hi()]));
    Some(if q.proved {
        frame_local(f, q.at)[2]
    } else {
        Iv::ANY
    })
}

fn projected_uv(
    sheet: &Surface,
    f: &crate::geom::Frame,
    mut uv: UvBox,
    xy: UvBox,
) -> Option<UvBox> {
    for _ in 0..4 {
        let Some(inverse) = RadialInverse::over(sheet, f, uv) else {
            break;
        };
        let center = uv.map(|q| Iv::point(q.mid()));
        let q = sheet.enclose(center.map(|a| [a.mid(); 2]));
        if !q.proved {
            break;
        }
        let [x, y, _] = frame_local(f, q.at);
        let delta = inverse.offset([xy[0] - x, xy[1] - y]);
        let old = uv;
        for k in 0..2 {
            let b = center[k] + delta[k];
            if uv[k].hi() < b.lo() || b.hi() < uv[k].lo() {
                return None;
            }
            uv[k] = uv[k].meet(b);
        }
        if (0..2).all(|k| uv[k].hi() - uv[k].lo() >= 0.9 * (old[k].hi() - old[k].lo())) {
            break;
        }
    }
    Some(uv)
}

// A complete outer cover of an implicit cut, independent of the
// measured edge parameterization. Keep disconnected components too.
struct TraceCover(Vec<(UvBox, I3)>);
impl TraceCover {
    // A transferred trim uses the incident spline's UV coordinates.
    // For a cylinder we need the height of the original space curve.
    fn for_face(face: &Surface, nominal: &Surface, cylinder: &Surface, tol: f64) -> Option<Self> {
        let Surface::Cylinder(f, r) = cylinder else {
            return None;
        };
        let spline = match face {
            Surface::BSpline(..) => face,
            Surface::Cylinder(..) if face == cylinder => nominal,
            _ => return None,
        };
        Self::build(spline, f, *r, tol)
    }

    fn build(s: &Surface, f: &crate::geom::Frame, radius: f64, tol: f64) -> Option<Self> {
        let Surface::BSpline(_, net) = s else {
            return None;
        };
        let mut cells = Vec::new();
        let mut todo = vec![(net.domain(), 0)];
        let mut budget = 8192usize;
        while let Some((domain, level)) = todo.pop() {
            budget = budget.checked_sub(1)?;
            let q = s.enclose(domain);
            if !q.proved {
                return None;
            }
            let p = q.at.map(|x| x + Iv::new(-tol, tol));
            let local = frame_local(f, p);
            let [x, y, _] = local;
            if !(x.square() + y.square() - Iv::point(radius).square()).has_zero() {
                continue;
            }
            let k = level % 2;
            let m = iv(domain[k]).mid();
            if budget < todo.len() + 2 || level >= 16 || !(domain[k][0] < m && m < domain[k][1]) {
                cells.push((domain.map(iv), local));
            } else {
                let (mut left, mut right) = (domain, domain);
                left[k][1] = m;
                right[k][0] = m;
                todo.push((left, level + 1));
                todo.push((right, level + 1));
            }
        }
        (!cells.is_empty()).then_some(Self(cells))
    }

    // Keep every spatial component touching the anchor. A continuous
    // trace cannot jump between two disjoint finite unions of closed
    // boxes. In particular, never pick the closest vertex preimage.
    fn anchored(mut self, vertex: I3) -> Option<Self> {
        let boxes: Vec<_> = self.0.iter().map(|&(_, p)| bounds(p)).collect();
        let tree = Bvh::new(boxes.iter().copied());
        let mut keep = vec![false; boxes.len()];
        let mut todo = vec![bounds(vertex)];
        while let Some(b) = todo.pop() {
            tree.query_box(b, |i| {
                if !keep[i] && b.overlaps(boxes[i]) {
                    keep[i] = true;
                    todo.push(boxes[i]);
                }
            });
        }
        let mut iter = keep.into_iter();
        self.0.retain(|_| iter.next().unwrap());
        (!self.0.is_empty()).then_some(self)
    }

    // On the entire closed turn, some point of the trace has this
    // radial projection. Prove there is room for only one spline foot.
    // The rows of the mean-value matrix need not come from the same
    // point. Use an interval determinant over the entire UV hull.
    fn branch(
        &self,
        cut: &Cut,
        uv: UvBox,
        src: &Source<2>,
        forward: bool,
        tol: f64,
    ) -> Option<Branch> {
        let f = cut.frame;
        let local = frame_local(f, src.at);
        if !self
            .0
            .iter()
            .any(|&(_, p)| bounds(p).overlaps(bounds(local)))
        {
            return Some(Branch::Outside);
        }
        let mut hull = uv;
        for &(b, p) in &self.0 {
            if (0..2).all(|k| p[k].lo() <= local[k].hi() && local[k].lo() <= p[k].hi()) {
                hull = [0, 1].map(|k| hull[k].hull(b[k]));
            }
        }
        let inverse = RadialInverse::over(cut.sheet, f, hull)?;
        // Every inverse lift on this same spline within the source
        // allowance has a retained padded cell containing this point.
        // The same nonsingular interval matrix bounds its displacement.
        let [dx, dy] = [f.x, f.y].map(|axis| dot3(c3(axis), [Iv::new(-tol, tol); 3]));
        let offset = inverse.offset([dx, dy]);
        let feet = [0, 1].map(|k| hull[k].meet(uv[k] + offset[k]));
        // Pull back (-y,x) by the adjugate of the projection.
        // Correct for both the determinant and the oriented turn.
        let [[a, b], [c, d]] = radial_rows(f, src);
        let [x, y, _] = local;
        let t = add3(
            scale3(src.d[0], -d * y - b * x),
            scale3(src.d[1], c * y + a * x),
        );
        Some(Branch::Tangent(
            if forward == inverse.positive {
                t
            } else {
                t.map(|a| -a)
            },
            feet,
        ))
    }

    // One unobstructed ray from the whole query box proves the
    // parity of a closed loop is zero there.
    fn outside(&self, uv: UvBox) -> bool {
        (0..2).any(|k| {
            let j = 1 - k;
            [false, true].into_iter().any(|ahead| {
                self.0.iter().all(|(p, _)| {
                    p[j].hi() < uv[j].lo()
                        || p[j].lo() > uv[j].hi()
                        || if ahead {
                            p[k].hi() < uv[k].lo()
                        } else {
                            p[k].lo() > uv[k].hi()
                        }
                })
            })
        })
    }

    // For all possible points at this azimuth, require a strict
    // common side in height. Include every possible turn.
    fn ahead(
        &self,
        [angle, height]: UvBox,
        refinement: Option<(&Surface, &crate::geom::Frame, f64)>,
    ) -> Option<bool> {
        let (s, c) = angle.sin_cos();
        let mut side = None;
        for &(uv, [x, y, mut z]) in &self.0 {
            if !(y * c - x * s).has_zero() || (x * c + y * s).hi() < 0. {
                continue;
            }
            if let Some((sheet, f, r)) = refinement {
                let Some(hit) = projected_height(sheet, f, uv, [c.times(r), s.times(r)]) else {
                    continue;
                };
                z = z.meet(hit);
            }
            let above = z.lo() > height.hi();
            if !above && z.hi() >= height.lo() {
                return None;
            }
            if side.is_some_and(|sign| sign != above) {
                return None;
            }
            side = Some(above);
        }
        Some(side.unwrap_or(false))
    }
}

pub(super) enum Branch {
    Outside,
    Tangent(I3, UvBox),
}

// The endpoint lifts of a closed trim differ by an integral turn.
// A signed distance strictly between half and one and a half turns
// isolates +1 or -1 without comparing rounded angles for equality.
fn one_turn([x, y, _]: I3, a: f64, b: f64) -> Option<bool> {
    use std::f64::consts::PI;
    let delta = angle(x, y, Iv::point(b))? - angle(x, y, Iv::point(a))?;
    (delta.mag() < 3. * PI.next_down() && (delta.lo() > PI.next_up() || delta.hi() < -PI.next_up()))
        .then(|| delta.lo() > 0.)
}

fn trace_surfaces(edge: &crate::topo::Edge) -> Option<(&Surface, &Surface)> {
    let EdgeCurve::Curve(Curve::Traced(tr)) = &edge.curve else {
        return None;
    };
    if !tr.closed || !edge.closed() {
        return None;
    }
    match (&tr.a, &tr.b) {
        (a @ Surface::BSpline(..), b @ Surface::Cylinder(..))
        | (b @ Surface::Cylinder(..), a @ Surface::BSpline(..)) => Some((a, b)),
        _ => None,
    }
}

impl SectionIndex<'_, '_> {
    fn sheet(&self, i: usize) -> Option<&Sheet> {
        self.inverse.sheets[i]
            .get_or_init(|| Sheet::build(&self.env.tool.faces()[i].surface))
            .as_ref()
    }

    fn anchor(&self, edge: &crate::topo::Edge, f: &crate::geom::Frame) -> I3 {
        let v = self.env.tool.vertex(edge.v[0]);
        let tol = Iv::point(self.env.source_threshold().max(edge.tol())) + Iv::point(v.tol());
        frame_local(f, c3(v.p).map(|q| q + Iv::new(-tol.hi(), tol.hi())))
    }

    pub(super) fn trace_branch(&self, i: usize, uv: UvBox, src: &Source<2>) -> Option<Branch> {
        let edge = self.env.tool.edge(self.env.edges[i]);
        let (_, cylinder) = trace_surfaces(edge)?;
        let cut = cut(self.env, Edge(i))?;
        if cut.radius <= 0. {
            return None;
        }
        let (face, side) = self
            .env
            .tool
            .edge_uses(self.env.edges[i])
            .iter()
            .find_map(|u| {
                let face = self.env.tool.face(u.face);
                (&face.surface == cylinder).then(|| (u.face.index(), &face.loops[u.lp][u.at]))
            })?;
        let Pcurve::Inverse { a, b } = side.pcurve else {
            return None;
        };
        let forward = one_turn(self.anchor(edge, cut.frame), a[0], b[0])?;
        self.trace_cover(face, side)?.branch(
            &cut,
            uv,
            src,
            forward,
            self.env.source_threshold().max(edge.tol()),
        )
    }

    fn trace_cover(&self, i: usize, side: &Coedge) -> Option<Arc<TraceCover>> {
        let edge = self.env.tool.edge(side.edge);
        let (s, cylinder) = trace_surfaces(edge)?;
        let mut cache = self.inverse.traces.lock().ok()?;
        cache
            .entry((i, side.edge.index()))
            .or_insert_with(|| {
                let tol = self.env.source_threshold().max(edge.tol());
                let face = &self.env.tool.faces()[i].surface;
                let cover = TraceCover::for_face(face, s, cylinder, tol)?;
                cover
                    .anchored(self.anchor(edge, cylinder.frame()))
                    .map(Arc::new)
            })
            .clone()
    }

    pub(super) fn outside_loop(&self, i: usize, side: &Coedge, uv: UvBox) -> bool {
        let face = &self.env.tool.faces()[i].surface;
        matches!(side.pcurve, Pcurve::Inverse { .. })
            && matches!(face, Surface::BSpline(..))
            && self.trace_cover(i, side).is_some_and(|c| c.outside(uv))
    }

    // The lifted cylinder trim need not be closed in UV. All hits of
    // the vertical line ahead means endpoint parity applies. Otherwise
    // never substitute a measured arc enclosure for a proof.
    pub(super) fn cylinder_parity(&self, i: usize, side: &Coedge, uv: UvBox) -> Option<bool> {
        let Pcurve::Inverse { a, b } = side.pcurve else {
            return None;
        };
        let face = &self.env.tool.faces()[i].surface;
        let Surface::Cylinder(f, r) = face else {
            return None;
        };
        let edge = self.env.tool.edge(side.edge);
        let cover = self.trace_cover(i, side)?;
        let ahead = cover.ahead(uv, None).or_else(|| {
            let (sheet, _) = trace_surfaces(edge)?;
            cover.ahead(uv, Some((sheet, f, *r)))
        })?;
        if !ahead {
            return Some(false);
        }
        let [x, y, _] = self.anchor(edge, f);
        let above = |u| {
            let w = angle(x, y, Iv::point(u))? - Iv::point(uv[0].mid());
            (!w.has_zero()).then(|| w.lo() > 0.)
        };
        Some(above(a[0])? ^ above(b[0])?)
    }

    // All possible incident face normals, up to a positive scale.
    // A tightened footprint only applies to the defining spline.
    pub(super) fn incident_normal(
        &self,
        i: usize,
        side: &Coedge,
        p: I3,
        feet: Option<UvBox>,
    ) -> Option<I3> {
        if !matches!(side.pcurve, Pcurve::Inverse { .. }) {
            return None;
        }
        let tol = self
            .env
            .source_threshold()
            .max(self.env.tool.edge(side.edge).tol());
        let target = p.map(|x| x + Iv::new(-tol, tol));
        let s = &self.env.tool.faces()[i].surface;
        match s {
            Surface::Cylinder(f, r) if *r > 0. => {
                let [x, y, _] = frame_local(f, target);
                let tangent = sub3(scale3(c3(f.y), x), scale3(c3(f.x), y));
                Some(cross3(tangent, c3(f.z)))
            }
            Surface::BSpline(..) => {
                let uv = match feet {
                    Some(b) if trace_surfaces(self.env.tool.edge(side.edge))?.0 == s => b,
                    _ => self.sheet(i)?.inverse(s, target)?,
                };
                if uv.iter().any(|w| w.0.is_none()) {
                    return None;
                }
                let q = s.enclose(uv.map(|w| [w.lo(), w.hi()]));
                q.proved.then(|| cross3(q.d[0], q.d[1]))
            }
            _ => None,
        }
    }

    pub(super) fn inverse_range(&self, i: usize, side: &Coedge, span: Span) -> Option<UvBox> {
        let key = (i, side.edge.index(), side.reversed, span.map(f64::to_bits));
        let cache = &self.inverse.arcs;
        if let Some(q) = cache.lock().ok().and_then(|m| m.get(&key).copied()) {
            return q;
        }
        let result = self.inverse_uncached(i, side, span);
        if let Ok(mut map) = cache.lock() {
            if map.len() < 65536 {
                map.insert(key, result);
            }
        }
        result
    }

    fn inverse_uncached(&self, i: usize, side: &Coedge, span: Span) -> Option<UvBox> {
        let Pcurve::Inverse { a, b } = side.pcurve else {
            return None;
        };
        let e = self.env.tool.edge(side.edge);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let q = c.enclose([span]);
        let at = if q.proved && q.at.iter().all(|x| x.0.is_some()) {
            q.at
        } else {
            // A trace may have a certificate on every whole segment
            // but fail to recertify an arbitrarily short end fragment.
            // Restrict the proved parent by the mean-value bound.
            if !(e.t[0] <= span[0] && span[1] <= e.t[1]) {
                return None;
            }
            let whole = c.enclose([e.t]);
            if !whole.proved {
                return None;
            }
            let mid = iv(span).mid();
            if !(span[0]..=span[1]).contains(&mid) {
                return None;
            }
            let center = c.enclose([[mid, mid]]);
            if !center.proved {
                return None;
            }
            let delta = iv(span) - Iv::point(mid);
            [0, 1, 2].map(|k| whole.at[k].meet(center.at[k] + delta * whole.d[0][k]))
        };
        let s = &self.env.tool.faces()[i].surface;
        match s {
            Surface::Plane(f) => {
                let [x, y, _] = frame_local(f, at);
                Some([x, y])
            }
            Surface::Cylinder(f, _) | Surface::Cone(f, _, _) => {
                let [x, y, z] = frame_local(f, at);
                let [lo, hi] = e.t.map(Iv::point);
                let t = (iv(span) - lo) / (hi - lo);
                let reference = Iv::point(a[0]) + t * (Iv::point(b[0]) - Iv::point(a[0]));
                if let Surface::Cone(_, r, a) = s {
                    cone(x, y, z, reference, *r, *a)
                } else {
                    Some([angle(x, y, reference)?, z])
                }
            }
            Surface::BSpline(..) | Surface::Extrusion(..) => {
                let tol = self.env.source_threshold().max(e.tol());
                let target = at.map(|x| x + Iv::new(-tol, tol));
                if matches!(s, Surface::Extrusion(..)) {
                    extrusion(s, target)
                } else {
                    self.sheet(i)?.inverse(s, target)
                }
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geom::Frame, nurbs::Net};

    #[test]
    fn cylinder_seam_and_ambiguous_lift() {
        use std::f64::consts::{PI, TAU};
        let x = Iv::new(0.99, 1.01);
        let y = Iv::new(-0.1, 0.1);
        for n in [-2., 0., 1., 3.] {
            let q = angle(x, y, Iv::point(n * TAU)).unwrap();
            assert!(q.lo() > n * TAU - 0.11 && q.hi() < n * TAU + 0.11);
            for i in -10..=10 {
                let t = n * TAU + (i as f64 * 0.01).atan2(0.99);
                assert!(q.lo() <= t && t <= q.hi());
            }
        }
        assert!(angle(x, y, Iv::point(PI)).is_none());
        assert!(angle(Iv::new(-1., 1.), y, Iv::point(0.)).is_none());
    }

    #[test]
    fn cone_selects_the_near_meridian_and_defers_at_the_axis() {
        let t = 0.31_f64;
        let a = 0.37_f64;
        for v in [2., -9.] {
            let r = 1. + v * a.sin();
            let q = cone(
                Iv::point(r * t.cos()),
                Iv::point(r * t.sin()),
                Iv::point(v * a.cos()),
                Iv::point(t),
                1.,
                a,
            )
            .unwrap();
            assert!(q[0].lo() <= t && t <= q[0].hi());
            assert!(q[1].lo() <= v && v <= q[1].hi());
        }
        let p = Iv::point(0.);
        assert!(cone(p, p, p, p, 1., a).is_none());
    }

    #[test]
    fn extrusion_bounds_both_directions_across_knot_spans() {
        let b = crate::nurbs::BSpline::new(
            2,
            vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.],
            vec![
                [0., 0., 0.],
                [0.25, 0.5, 0.2],
                [0.5, 0., 0.4],
                [0.75, -0.5, 0.1],
                [1., 0., 0.],
            ],
        )
        .unwrap();
        let s = Surface::Extrusion(
            Frame::about([1., 2., 3.], [0., 1., 3.]),
            Curve::BSpline(b.into()).into(),
        );
        for u in [0., 0.17, 0.5, 0.8, 1.] {
            for v in [-5., 2.] {
                let p = s.point([u, v]);
                let q = extrusion(&s, c3(p).map(|x| x + Iv::new(-1e-8, 1e-8))).unwrap();
                for (r, t) in q.into_iter().zip([u, v]) {
                    assert!(
                        r.lo() <= t && t <= r.hi() && r.hi() - r.lo() < 1e-5,
                        "{r:?} at {u}, {v}"
                    );
                }
            }
        }
    }

    #[test]
    fn anchor_reaches_touching_boxes_and_keeps_ambiguous_components() {
        let cells = || {
            TraceCover(
                [0., 1., 2., 4.]
                    .map(|x| ([Iv::point(x); 2], [Iv::new(x, x + 1.); 3]))
                    .to_vec(),
            )
        };
        assert_eq!(cells().anchored(c3([0.5; 3])).unwrap().0.len(), 3);
        assert_eq!(cells().anchored([Iv::new(2.9, 4.1); 3]).unwrap().0.len(), 4);
        assert!(cells().anchored(c3([3.5; 3])).is_none());
    }

    #[test]
    fn only_single_turn_lifts_supply_an_orientation() {
        use std::f64::consts::{PI, TAU};
        let p = c3([1., 0., 0.]);
        for (a, b, expect) in [
            (0., TAU, Some(true)),
            (TAU, 0., Some(false)),
            (-TAU, 0., Some(true)),
            (0., 0., None),
            (0., 2. * TAU, None),
            (PI, TAU, None),
        ] {
            assert_eq!(one_turn(p, a, b), expect);
        }
        assert_eq!(one_turn(c3([0.; 3]), 0., TAU), None);
    }

    #[test]
    fn transferred_trim_uses_incident_parameters_but_original_height() {
        let f = Frame::about([0.; 3], [0., 0., 1.]);
        let plane = |u: f64, h: f64| {
            let knots = vec![u, u, u + 1., u + 1.];
            Surface::BSpline(
                f,
                Net::of(
                    1,
                    1,
                    knots.clone(),
                    knots,
                    [-2., 2.].map(|x| vec![[x, -2., h], [x, 2., h]]).to_vec(),
                    None,
                )
                .into(),
            )
        };
        let nominal = plane(0., 0.);
        let carried = plane(10., 1e-6);
        let cylinder = Surface::Cylinder(f, 1.);
        let cover = TraceCover::for_face(&carried, &nominal, &cylinder, 1e-5).unwrap();
        let mid = Iv::point(10.5);
        assert!(!cover.outside([mid, mid]));
        assert!(cover.outside([Iv::point(10.96), mid]));
        let ring = TraceCover::for_face(&cylinder, &nominal, &cylinder, 1e-5).unwrap();
        assert_eq!(ring.ahead([Iv::point(0.), Iv::point(0.)], None), None);
        assert!(
            TraceCover::for_face(&Surface::Cylinder(f, 2.), &nominal, &cylinder, 1e-5).is_none()
        );
    }

    #[test]
    fn implicit_trace_checks_all_azimuths_and_both_sides_of_a_fold() {
        let f = Frame::about([0.; 3], [0., 0., 1.]);
        let plane = Net::of(
            1,
            1,
            vec![0., 0., 1., 1.],
            vec![0., 0., 1., 1.],
            [-2., 2.].map(|x| vec![[x, -2., 0.], [x, 2., 0.]]).to_vec(),
            None,
        );
        let s = Surface::BSpline(f, plane.into());
        let ring = TraceCover::build(&s, &f, 1., 1e-5).unwrap();
        let u = Iv::point(0.5);
        assert!(ring.outside([Iv::point(0.96), u]));
        assert!(!ring.outside([u, u]));
        assert!(!ring.outside([Iv::point(0.75), u]));
        for theta in [-7.1, 0., 1.23, 6.3] {
            let a = Iv::new(theta - 0.005, theta + 0.005);
            assert_eq!(ring.ahead([a, Iv::point(-0.05)], None), Some(true));
            assert_eq!(ring.ahead([a, Iv::point(0.05)], None), Some(false));
            assert_eq!(ring.ahead([a, Iv::point(1e-6)], None), None);
        }
        // At theta zero both heights -1/2 and +1/2 are possible.
        let folded = Net::of(
            2,
            1,
            vec![0., 0., 0., 1., 1., 1.],
            vec![0., 0., 1., 1.],
            [(1., -1.), (-1., 0.), (1., 1.)]
                .map(|(x, z)| vec![[x, -2., z], [x, 2., z]])
                .to_vec(),
            None,
        );
        let t = Surface::BSpline(f, folded.into());
        let cut = TraceCover::build(&t, &f, 0.25, 1e-7).unwrap();
        let a = Iv::point(0.);
        assert_eq!(cut.ahead([a, a], None), None);
        assert_eq!(cut.ahead([a, Iv::point(-1.)], None), Some(true));
        assert_eq!(cut.ahead([a, Iv::point(1.)], None), Some(false));
        assert_eq!(cut.ahead([a, a], Some((&t, &f, 0.25))), None);
        assert_eq!(
            cut.ahead([a, Iv::point(-0.5001)], Some((&t, &f, 0.25))),
            Some(true)
        );
        // An exact point on the implicit cut is insufficient. Both
        // feet have identical radial coordinates, so no orientation
        // can be assigned using the winding test alone.
        let curve = Curve::Circle(f, 0.25);
        let section = Cut {
            sheet: &t,
            curve: &curve,
            frame: &f,
            radius: 0.25,
        };
        for u in [0.25, 0.75] {
            let p = t.enclose([[u; 2], [0.5; 2]]);
            assert!(cut
                .branch(&section, [Iv::point(u), Iv::point(0.5)], &p, true, 1e-7)
                .is_none());
        }
    }

    #[test]
    fn folded_spline_retains_both_preimages_and_source_allowance() {
        // S(u,v)=((2u-1)^2,v,0) covers both sides of the fold.
        let net = Net::of(
            2,
            1,
            vec![0., 0., 0., 1., 1., 1.],
            vec![0., 0., 1., 1.],
            [1., -1., 1.]
                .map(|x| vec![[x, 0., 0.], [x, 1., 0.]])
                .to_vec(),
            None,
        );
        let s = Surface::BSpline(Frame::about([0.; 3], [0., 0., 1.]), net.into());
        let sheet = Sheet::build(&s).unwrap();
        let p = c3([0.25, 0.37, 0.0001]);
        assert!(sheet.inverse(&s, p).is_none());
        let [u, v] = sheet
            .inverse(&s, p.map(|x| x + Iv::new(-0.0002, 0.0002)))
            .unwrap();
        assert!(u.lo() <= 0.25 && u.hi() >= 0.75 && u.lo() > 0.2 && u.hi() < 0.8);
        assert!(v.lo() <= 0.37 && v.hi() >= 0.37 && v.hi() - v.lo() < 0.001);
        let [singular, _] = sheet.inverse(&s, c3([0., 0.37, 0.])).unwrap();
        assert!(singular.lo() <= 0.5 && singular.hi() >= 0.5);
    }
}
