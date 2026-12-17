//! Realize a periodic graph when its selected curves are circles.
//! Geometry is constructed *after* global selection. A failed geometric
//! obligation keeps the graph and its evidence available to the caller.
use super::*;
use crate::{
    geom::Frame,
    topo::{reverse_loop, Coedge, EdgeId, Editor, Face as NativeFace, Pcurve, VertexId},
    util::fmath::Det,
};
use Iv as I;

#[path = "orbit.rs"]
mod orbit;
pub use orbit::TranslationCover;

pub struct NativeBoundary {
    /// Optional source partition, applied before translation reduction.
    pub source: Option<SourceMap>,
    /// Evidence and source map when coincident ranges were combined.
    pub translation: Option<TranslationCover>,
    pub boundary: PeriodicBoundary,
    pub native: Result<NativeShell, NativeIssue>,
}

pub struct NativeShell {
    /// Faces in region order. Each chart has a meridian seam used twice.
    pub solid: Brep,
    /// One physical edge per graph cycle, in graph order.
    pub cycle_edges: Vec<EdgeId>,
    /// Upper bound on geometric displacement and mismatches, in model units.
    pub error: f64,
}

#[derive(Debug)]
pub enum NativeIssue {
    Graph(BoundaryIssue),
    Motion,
    Frame(usize),
    Circle(usize),
    Region(usize),
    Precision(f64),
    Topology,
    VertexLink(VertexId),
    Validation(String),
}

#[derive(Clone, Copy)]
struct Axis {
    // The frame origin has zero axial coordinate. Signed permutation
    // frames avoid assuming any approximate orthogonality in the proof.
    base: Frame,
    k: usize,
    z: [I; 2],
    major: f64,
    r: f64,
}

impl Axis {
    fn read(face: &NativeFace, pivot: V, ctrl: [V; 4]) -> Option<Self> {
        let field = Field::read(face)?;
        let mut base = match face.surface {
            Surface::Sphere(f, _) | Surface::Torus(f, _, _) => f,
            _ => return None,
        };
        let cardinal = |v: V| {
            v.iter().filter(|x| x.abs() == 1.).count() == 1
                && v.iter().filter(|&&x| x == 0.).count() == 2
        };
        if ![base.x, base.y, base.z].into_iter().all(cardinal) {
            return None;
        }
        let k = base.z.iter().position(|&x| x != 0.)?;
        if !(ctrl.windows(2).all(|p| p[0][k] < p[1][k])
            || ctrl.windows(2).all(|p| p[0][k] > p[1][k]))
            || (0..3).any(|i| i != k && ctrl.iter().any(|p| p[i] != pivot[i]))
        {
            return None;
        }
        let z = [0, 3].map(|j| {
            (I::point(base.o[k]) + (I::point(ctrl[j][k]) - I::point(pivot[k]))).times(base.z[k])
        });
        base.o[k] = 0.;
        Some(Self {
            base,
            k,
            z,
            major: field.major,
            r: field.radius,
        })
    }
    fn at(self, z: f64) -> Frame {
        let mut f = self.base;
        f.o[self.k] = f.z[self.k] * z;
        f
    }
    fn point(self, rho: I, z: I) -> I3 {
        add3(
            c3(self.base.o),
            add3(scale3(c3(self.base.x), rho), scale3(c3(self.base.z), z)),
        )
    }
}

#[derive(Clone, Copy)]
struct Cap {
    axis: Axis,
    z: I,
    root: I,
}

#[derive(Clone, Copy)]
struct Circle {
    rho: I,
    z: I,
}

impl Cap {
    fn new(g: Generator, side: CycleUse, b: &PeriodicBoundary, axes: &[Axis]) -> Option<Self> {
        let (i, j) = match g {
            Start(i) => (i, 0),
            End(i) => (i, 1),
            _ => return None,
        };
        let root = b
            .caps
            .iter()
            .find(|c| c.cap == g)?
            .columns
            .first()?
            .transitions()
            .nth(side.slot)?
            .1;
        Some(Self {
            axis: axes[i],
            z: axes[i].z[j],
            root: iv(root),
        })
    }
    fn matches(self, p: Circle) -> bool {
        let (s, c) = self.root.sin_cos();
        (p.rho - I::point(self.axis.major) - c.times(self.axis.r)).has_zero()
            && (p.z - self.z - s.times(self.axis.r)).has_zero()
    }
    fn rim(self, band: Span) -> Option<Circle> {
        let a = self.axis;
        let outer = iv(band).has_zero();
        let inner = (iv(band) - turn().times(0.5)).has_zero();
        if outer == inner {
            return None;
        }
        let p = Circle {
            rho: I::point(a.major) + I::point(if outer { a.r } else { -a.r }),
            z: self.z,
        };
        self.matches(p).then_some(p)
    }
    // Intersect the two meridians in (rho,z). The reciprocal cap
    // transition proves existence. Keep only an unambiguous branch.
    fn tie(self, other: Self) -> Option<Circle> {
        let (a, b) = (self.axis, other.axis);
        if a.base.o != b.base.o
            || a.base.x != b.base.x
            || a.base.y != b.base.y
            || a.base.z != b.base.z
        {
            return None;
        }
        let dx = I::point(b.major) - I::point(a.major);
        let dz = other.z - self.z;
        let d = dx.square() + dz.square();
        let aa = I::point(a.r).square();
        let t = (d + aa - I::point(b.r).square()) / d.times(2.);
        let h = (aa / d - t.square()).sqrt();
        if !(d.lo() > 0. && h.lo() > 0.) {
            return None;
        }
        let mut hits = [h, -h]
            .into_iter()
            .map(|q| Circle {
                rho: I::point(a.major) + t * dx - q * dz,
                z: self.z + t * dz + q * dx,
            })
            .filter(|&p| p.rho.hi() > 0. && self.matches(p) && other.matches(p));
        let p = hits.next()?;
        hits.next().is_none().then_some(p)
    }
    // atan2 only seeds a bracket. Certified opposite cross-product
    // signs and positive dot select the angle on this particular lift.
    fn angle(self, p: Circle) -> Option<I> {
        let x = p.rho - I::point(self.axis.major);
        let y = p.z - self.z;
        let mut v = y.mid().datan2(x.mid());
        let ring = self.axis.major != 0.;
        if ring && v < -FRAC_PI_2 {
            v += TAU
        }
        let quarter = turn().times(0.25);
        let high = if ring { quarter.times(3.) } else { quarter };
        let det = |v: f64| {
            let (s, c) = I::point(v).sin_cos();
            x * s - y * c
        };
        for n in 0..40 {
            let e = f64::EPSILON * ((1u64 << n) as f64);
            let angle = I::new(v - e, v + e);
            let (s, c) = angle.sin_cos();
            if angle.lo() > (-quarter).hi()
                && angle.hi() < high.lo()
                && (x * c + y * s).lo() > 0.
                && det(angle.lo()).hi() < 0.
                && det(angle.hi()).lo() > 0.
            {
                return Some(angle);
            }
        }
        None
    }
}

#[derive(Clone, Copy)]
struct Rim {
    point: Circle,
    edge: EdgeId,
    vertex: VertexId,
}

// Errors to the corresponding exact chart, edge or vertex. Comparing
// two representations through this common target costs at most twice
// the maximum. Iv::mag maps failed enclosures to infinity.
#[derive(Default)]
struct Error(f64);
impl Error {
    fn include(&mut self, d: I) {
        self.0 = self.0.max(d.mag())
    }
    fn vertex(&mut self, exact: I3, stored: V) {
        self.include(
            sub3(exact, c3(stored))
                .into_iter()
                .fold(I::point(0.), |sum, d| sum + I::point(d.mag())),
        )
    }
}
fn delta(v: I) -> I {
    I::point((v - I::point(v.mid())).mag())
}
fn period() -> I {
    I::point((turn() - I::point(TAU)).mag())
}

fn make_rim(b: &mut Editor, err: &mut Error, a: Axis, p: Circle, pole: bool) -> Rim {
    let f = a.at(p.z.mid());
    let r = p.rho.mid();
    let point = f.at([r, 0., 0.]);
    err.vertex(a.point(p.rho, p.z), point);
    let vertex = b.vertex(point);
    let curve = if pole {
        EdgeCurve::Degenerate
    } else {
        err.include(delta(p.z) + delta(p.rho) + period().times(r));
        EdgeCurve::Curve(Curve::Circle(f, r))
    };
    let edge = b.edge(curve, [0., TAU], [vertex, vertex]);
    Rim {
        point: p,
        edge,
        vertex,
    }
}

fn cycle(
    graph: &ShellGraph,
    boundary: &PeriodicBoundary,
    axes: &[Axis],
    mut pair: [CycleUse; 2],
) -> Option<(Axis, Circle)> {
    let region = |s: CycleUse| &graph.regions[s.region];
    if region(pair[0]).wall.is_some() {
        pair.swap(0, 1)
    }
    if pair[0].increasing == pair[1].increasing {
        return None;
    }
    let cap = |s: CycleUse| Cap::new(region(s).generator, s, boundary, axes);
    let a = cap(pair[0])?;
    let p = match region(pair[1]).wall {
        Some(w) => a.rim(boundary.walls[w].band)?,
        None => a.tie(cap(pair[1])?)?,
    };
    (p.rho.lo() > 0. && p.rho.hi().is_finite() && p.z.mag().is_finite()).then_some((a.axis, p))
}

fn region(
    b: &mut Editor,
    err: &mut Error,
    axes: &[Axis],
    graph: &ShellGraph,
    rims: &[Rim],
    id: usize,
) -> Option<()> {
    let reg = &graph.regions[id];
    let mut ends = [None; 2];
    let mut reversed = false;
    let (surface, meridian, v) = if let Face(i) = reg.generator {
        let a = axes[i];
        let rising = a.z[0].hi() < a.z[1].lo();
        if !rising && a.z[1].hi() >= a.z[0].lo() {
            return None;
        }
        for &e in &reg.cycles {
            let side = graph.cycles[e].iter().find(|s| s.region == id)?;
            let j = if rising { side.slot } else { 1 - side.slot };
            ends[j] = Some(rims[e]);
            if j == 0 {
                reversed = !side.increasing
            }
        }
        let p = ends[0]?.point;
        let q = ends[1]?.point;
        if p.rho != q.rho || p.z.hi() >= q.z.lo() {
            return None;
        }
        let rho = p.rho.mid();
        let line = a.base.at([rho, 0., 0.]);
        let mut local = Error::default();
        local.vertex(a.point(p.rho, I::point(0.)), line);
        err.include(I::point(local.0) + delta(p.z).hull(delta(q.z)));
        err.include(delta(p.rho) + period().times(rho) + delta(p.z).hull(delta(q.z)));
        (
            Surface::Cylinder(a.base, rho),
            Curve::Line {
                p: line,
                d: a.base.z,
            },
            [p.z, q.z],
        )
    } else {
        let (i, j) = match reg.generator {
            Start(i) => (i, 0),
            End(i) => (i, 1),
            _ => return None,
        };
        let a = axes[i];
        let z = a.z[j];
        let cap = Cap {
            axis: a,
            z,
            root: I::ANY,
        };
        let mut v = [I::ANY; 2];
        for &e in &reg.cycles {
            let side = graph.cycles[e].iter().find(|s| s.region == id)?;
            let k = usize::from(!side.increasing);
            ends[k] = Some(rims[e]);
            v[k] = cap.angle(rims[e].point)?;
        }
        for k in 0..2 {
            if ends[k].is_none() {
                if a.major != 0. || reg.cycles.len() != 1 {
                    return None;
                }
                let sign = if k == 0 { -1. } else { 1. };
                let p = Circle {
                    rho: I::point(0.),
                    z: z + I::point(a.r * sign),
                };
                ends[k] = Some(make_rim(b, err, a, p, true));
                v[k] = turn().times(0.25 * sign);
            }
        }
        if v[1].hi() < v[0].lo() && a.major > 0. {
            v[1] = v[1] + turn()
        }
        let f = a.at(z.mid());
        let surface = if a.major == 0. {
            Surface::Sphere(f, a.r)
        } else {
            Surface::Torus(f, a.major, a.r)
        };
        let o = f.at([a.major, 0., 0.]);
        let m = Frame {
            o,
            x: f.x,
            y: f.z,
            z: scale(f.y, -1.),
        };
        let angle = delta(v[0]).hull(delta(v[1])).times(a.r);
        let radial = I::point(a.major) + I::point(a.r);
        err.include(delta(z) + period() * radial + angle);
        let mut local = Error::default();
        local.vertex(a.point(I::point(a.major), z), o);
        err.include(I::point(local.0) + angle);
        (surface, Curve::Circle(m, a.r), v)
    };
    if !(v[0].hi() < v[1].lo() && v.iter().all(|t| t.mag().is_finite() && t.mid().is_finite())) {
        return None;
    }
    let [lo, hi] = v.map(I::mid);
    let [lower, upper] = [ends[0]?, ends[1]?];
    let seam = b.edge(
        EdgeCurve::Curve(meridian),
        [lo, hi],
        [lower.vertex, upper.vertex],
    );
    let line = |edge, reversed, a, b| Coedge {
        edge,
        reversed,
        pcurve: Pcurve::Line { a, b },
    };
    let mut wire = vec![
        line(lower.edge, false, [0., lo], [TAU, lo]),
        line(seam, false, [TAU, lo], [TAU, hi]),
        line(upper.edge, true, [0., hi], [TAU, hi]),
        line(seam, true, [0., lo], [0., hi]),
    ];
    if reversed {
        wire = reverse_loop(wire)
    }
    b.face(NativeFace {
        surface,
        reversed,
        loops: vec![wire],
        name: Default::default(),
    });
    Some(())
}

fn realize(
    env: &Envelope<'_>,
    boundary: &PeriodicBoundary,
    tol: f64,
) -> Result<NativeShell, NativeIssue> {
    let graph = boundary
        .graph
        .as_ref()
        .map_err(|&e| NativeIssue::Graph(e))?;
    let Trajectory::General(path) = env.path else {
        return Err(NativeIssue::Motion);
    };
    let (pivot, ctrl) = path.translation_cubic().ok_or(NativeIssue::Motion)?;
    if env.span != [0., 1.] {
        return Err(NativeIssue::Motion);
    }
    let axes = env
        .tool
        .faces()
        .iter()
        .enumerate()
        .map(|(i, f)| Axis::read(f, pivot, ctrl).ok_or(NativeIssue::Frame(i)))
        .collect::<Result<Vec<_>, _>>()?;
    let mut b = Brep::editor();
    let mut err = Error::default();
    let mut rims = Vec::new();
    for (i, &sides) in graph.cycles.iter().enumerate() {
        let (a, p) = cycle(graph, boundary, &axes, sides).ok_or(NativeIssue::Circle(i))?;
        rims.push(make_rim(&mut b, &mut err, a, p, false));
    }
    for i in 0..graph.regions.len() {
        region(&mut b, &mut err, &axes, graph, &rims, i).ok_or(NativeIssue::Region(i))?;
    }
    let error = err.0 * 2.;
    if error > tol {
        return Err(NativeIssue::Precision(error));
    }
    let mut solid = b
        .finish_checked(tol)
        .map_err(|e| NativeIssue::Validation(e.to_string()))?;
    links::vertex_links(&solid).map_err(NativeIssue::VertexLink)?;
    let canonical = |mut parts: Vec<Vec<usize>>| {
        for part in &mut parts {
            part.sort_unstable()
        }
        parts.sort_unstable();
        parts
    };
    let actual = solid
        .connected_shells()
        .into_iter()
        .map(|s| s.into_iter().map(|f| f.index()).collect())
        .collect();
    if canonical(actual) != canonical(graph.shells.clone())
        || !graph.cycles.iter().zip(&rims).all(|(pair, rim)| {
            pair.iter().all(|s| {
                solid.faces()[s.region].loops[0]
                    .iter()
                    .any(|c| c.edge == rim.edge && c.reversed != s.increasing)
            })
        })
    {
        return Err(NativeIssue::Topology);
    }
    let (shells, lumps) = crate::query::classify_shells(&solid)
        .map_err(|e| NativeIssue::Validation(format!("{e:?}")))?;
    solid.set_certified_shells(shells, lumps);
    Ok(NativeShell {
        solid,
        cycle_edges: rims.iter().map(|r| r.edge).collect(),
        error,
    })
}

impl Envelope<'_> {
    // Automatic whole-solid path. A structural motion witness and the
    // exact source charts determine applicability. In particular a short
    // subspan must never be replaced by the full cubic.
    pub(in crate::swept) fn axial_translation(
        tool: &Brep,
        path: &Trajectory,
        roll: Span,
        tol: f64,
    ) -> Result<Option<Brep>, crate::swept::closed::Unbuilt> {
        use crate::util::meter::{self, Stage};
        let Trajectory::General(motion) = path else {
            return Ok(None);
        };
        if !matches!(roll, [0., 1.] | [1., 0.]) || !(tol > 0. && tol.is_finite()) {
            return Ok(None);
        }
        let Some((pivot, controls)) = motion.translation_cubic() else {
            return Ok(None);
        };
        // Two caps and at most two walls per face, plus one exclusion
        // search. Bound the total trial even for multi-component inputs.
        let n = tool.faces().len();
        if n == 0 || n > 32 {
            return Ok(None);
        }
        let mut bands = Vec::with_capacity(n);
        let mut scale = 0_f64;
        for f in tool.faces() {
            let Some(axis) = Axis::read(f, pivot, controls) else {
                return Ok(None);
            };
            // Axial flow vanishes at v = 0 (also pi on a ring).
            // These angular brackets only propose search domains.
            // periodic_boundary must exclude their whole complement.
            let mut walls = vec![[-0.15, 0.15]];
            if axis.major > 0. {
                walls.push([PI - 0.15, PI + 0.15]);
            }
            bands.push(walls);
            scale = scale.max(axis.major + axis.r);
        }
        if !meter::tick(Stage::Judge) {
            meter::go_on()?;
        }
        // Axis::read proved that only one coordinate changes and its
        // controls are strictly ordered. Every continuous monotone
        // pacing traverses exactly the segment between the endpoints.
        // Repace only the whole-solid trial to avoid accelerations
        // obscuring the end-cap minima. Keep both endpoints and all
        // transverse coordinates bit-for-bit, even for a shifted pivot.
        let Some(k) = (0..3).find(|&k| controls[0][k] != controls[3][k]) else {
            return Ok(None);
        };
        let mut paced = controls;
        let (a, b) = (controls[0][k], controls[3][k]);
        let third = (b - a) / 3.;
        paced[1][k] = a + third;
        paced[2][k] = b - third;
        if !paced.windows(2).all(|w| {
            if a < b {
                w[0][k] < w[1][k]
            } else {
                w[0][k] > w[1][k]
            }
        }) {
            return Ok(None);
        }
        let Ok(translation) = Trajectory::bezier_tumble(pivot, paced, [0.; 3]) else {
            return Ok(None);
        };
        let Ok(env) = Envelope::new(tool, &translation, [0., 1.], 3) else {
            return Ok(None);
        };
        let limit = (1_000_000 / (4 * n + 1)).min(100_000);
        // The normal used by the wall test has units of length squared.
        let result = env.native_periodic_boundary(&bands, 1e-5 / scale, limit, tol);
        meter::go_on()?;
        let report = match result {
            Ok(r) => r,
            // A proved pinch cannot be repaired by a different solver.
            Err(e) if e.kind == crate::Kind::NotManifold => return Err(e.into()),
            Err(_) => return Ok(None),
        };
        let b = &report.boundary;
        let tests = b.exclusion_tests
            + b.caps.iter().map(|c| c.tested).sum::<usize>()
            + b.walls.iter().map(|w| w.tested).sum::<usize>();
        if !meter::charge(Stage::Membership, tests as u64, || {
            (pivot, "periodic sweep visibility".into())
        }) {
            meter::go_on()?;
        }
        Ok(report.native.ok().map(|shell| shell.solid))
    }

    /// Assemble selected periodic regions and validate the resulting B-rep.
    /// Native realization currently requires strictly monotone translation
    /// along the polar axes of cardinal frames. Paired caps must be coaxial
    /// with matching frames. Other motions retain the periodic graph result.
    /// Give each original face its parent component's bands. A convex
    /// partition in a common UV chart is checked and joined first.
    /// When translated copies cover one continuous orbit, the graph uses
    /// the reduced source and path recorded in translation. A proven
    /// nonmanifold tangency returns an error with a point witness.
    pub fn native_periodic_boundary(
        &self,
        bands: &[Vec<Span>],
        height: f64,
        limit: usize,
        tol: f64,
    ) -> Result<NativeBoundary, KernelError> {
        if !(tol > 0. && tol.is_finite()) {
            return Err(KernelError::failed("expected positive finite error budget"));
        }
        if self.tool.faces().iter().all(|f| Field::read(f).is_some()) {
            return self.realize_periodic(bands, height, limit, tol);
        }
        if bands.len() != self.tool.faces().len() {
            return Err(KernelError::failed("need wall bands per original face"));
        }
        let cover = SourceCover::new(self.tool, tol)?;
        if let Some(&v) = cover.map.pinches.first() {
            return Err(KernelError::new(
                crate::Kind::NotManifold,
                "split source has a disconnected vertex link",
            )
            .at(crate::Witness::Point(self.tool[v].p)));
        }
        let mut common = Vec::new();
        for (face, patch) in cover.tool.faces().iter().zip(&cover.map.patches) {
            let bad = || {
                KernelError::refused("incomplete or unsupported periodic source cover")
                    .of(crate::About::Face(patch.faces[0].index()))
            };
            let band = Band::read(face, 0.).ok_or_else(bad)?;
            Field::read(face).ok_or_else(bad)?;
            let bs = &bands[patch.faces[0].index()];
            for &id in &patch.faces {
                if bs != &bands[id.index()]
                    || !cover::positive_tile(&self.tool[id], [[0., TAU], band.v])
                {
                    return Err(KernelError::refused(
                        "need convex source tiles with matching wall bands",
                    )
                    .of(crate::About::Face(id.index())));
                }
            }
            common.push(bs.clone());
        }
        let env = Envelope::new(&cover.tool, self.path, self.span, 3)?
            .with_source_uncertainty(self.source_uncertainty)?;
        let mut result = env.realize_periodic(&common, height, limit, tol)?;
        result.source = Some(cover.map);
        Ok(result)
    }
    fn realize_periodic(
        &self,
        bands: &[Vec<Span>],
        height: f64,
        limit: usize,
        tol: f64,
    ) -> Result<NativeBoundary, KernelError> {
        if let Some(reduction) = orbit::reduce(self, bands) {
            let cover = match reduction {
                orbit::Reduction::Pinch(e) => return Err(e),
                orbit::Reduction::Cover(c) => c,
            };
            let tool = self.tool.sub(&[cover.representative]);
            let motion = Trajectory::bezier_tumble([0.; 3], cover.controls, [0.; 3])?;
            let reduced = Envelope::new(&tool, &motion, [0., 1.], 3)?;
            let boundary = reduced.periodic_boundary(&bands[..1], height, limit)?;
            let native = realize(&reduced, &boundary, tol);
            return Ok(NativeBoundary {
                source: None,
                translation: Some(cover),
                boundary,
                native,
            });
        }
        let boundary = self.periodic_boundary(bands, height, limit)?;
        let native = realize(self, &boundary, tol);
        Ok(NativeBoundary {
            source: None,
            translation: None,
            boundary,
            native,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build, volume, Located, Place};

    fn pair(r: f64, offset: f64) -> Brep {
        let ball = |p, r| build::sphere(p, [1., 0., 0.], r).unwrap();
        ball([0.; 3], 1.).joined(&ball([4., offset, 0.], r))
    }
    fn path(l: f64) -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|i| [i * l / 3., 0., 0.]),
            [0.; 3],
        )
        .unwrap()
    }
    fn audit(b: &Brep, t: &Trajectory, limit: usize) -> NativeBoundary {
        Envelope::new(b, t, [0., 1.], 3)
            .unwrap()
            .native_periodic_boundary(
                &vec![vec![[-0.15, 0.15]]; b.faces().len()],
                1e-5,
                limit,
                1e-8,
            )
            .unwrap()
    }
    fn exchange(s: &Brep) {
        let text = crate::step::write(s, "periodic", 1e-8, crate::step::Fit::Exact).unwrap();
        let got = crate::step_read::read(&text).unwrap();
        assert_eq!(got.len(), 1);
        let read = &got[0].brep;
        assert_eq!(read.faces().len(), s.faces().len());
        assert!(read.closed() && links::vertex_links(read).is_ok());
        read.check(1e-8).unwrap();
        assert!((volume(s) - volume(read)).abs() < 1e-9);
    }

    #[test]
    fn native_point_membership_and_volume_agree_with_interval_union() {
        for (l, r) in [(3., 1.), (-3., 1.), (1., 1.), (3., 0.9)] {
            let report = audit(&pair(r, 0.), &path(l), 100000);
            let s = report.native.unwrap();
            let b = &s.solid;
            let separate = l == 1.;
            assert_eq!(s.cycle_edges.len(), if separate { 4 } else { 5 });
            assert_eq!(b.lumps().len(), if separate { 2 } else { 1 });
            assert_eq!(b.shells().len(), b.lumps().len());
            assert_eq!(b.faces().len(), 6);
            assert!(s.error < 1e-10);
            let q = Located::new(b, 1e-8);
            for rho in [0., 0.17, 0.735, 0.866, 0.867, 0.935, 0.999, 1.04] {
                for n in -40..85 {
                    let x = n as f64 * 0.1 + 0.0137;
                    let expected = [(0., 1.), (4., r)].into_iter().any(|(a, r)| {
                        let u = x - a;
                        let dx = u - u.clamp(l.min(0.), l.max(0.));
                        dx * dx + rho * rho < r * r
                    });
                    let p = [x, 0.6 * rho, -0.8 * rho];
                    assert_eq!(
                        q.solid_place(p),
                        if expected { Place::In } else { Place::Out },
                        "L={l} r={r} {p:?}"
                    );
                }
            }
            let d = 4. - l.abs();
            let lens = if separate {
                0.
            } else {
                PI * (1. + r - d).powi(2) * (d * d + 2. * d * (1. + r) - 3. * (1. - r).powi(2))
                    / (12. * d)
            };
            let expected = PI * (l.abs() * (1. + r * r) + 4. * (1. + r * r * r) / 3.) - lens;
            assert!((volume(b) - expected).abs() < 1e-9);
            if l == 3. && r == 1. {
                let mut circles = s
                    .cycle_edges
                    .iter()
                    .map(|&id| match &b[id].curve {
                        EdgeCurve::Curve(Curve::Circle(f, r)) => (f.o[0], *r),
                        _ => panic!("noncircular physical edge"),
                    })
                    .collect::<Vec<_>>();
                circles.sort_by(|a, b| a.0.total_cmp(&b.0));
                for ((x, r), z) in circles.into_iter().zip([0., 3., 3.5, 4., 7.]) {
                    assert!((x - z).abs() <= s.error);
                    assert!((r - if z == 3.5 { 0.75f64.sqrt() } else { 1. }).abs() <= s.error);
                }
                exchange(b);
            }
        }
    }
    #[test]
    fn ring_has_an_inward_wall_and_open_bore() {
        let b = build::torus([0.; 3], [1., 0., 0.], 2., 1.).unwrap();
        let t = path(3.);
        let e = Envelope::new(&b, &t, [0., 1.], 3).unwrap();
        let s = e
            .native_periodic_boundary(&[vec![[-0.15, 0.15], [3., 3.28]]], 1e-5, 100000, 1e-8)
            .unwrap()
            .native
            .unwrap();
        let b = &s.solid;
        assert_eq!(b.faces().len(), 4);
        assert_eq!(b.faces().iter().filter(|f| f.reversed).count(), 1);
        assert!((volume(b) - 4. * PI * PI - 24. * PI).abs() < 1e-9);
        let q = Located::new(b, 1e-8);
        for x in [-1.2, -0.8, 0.5, 2., 3.45, 4.2] {
            for rho in [0., 0.97, 1.03, 1.85, 2.8, 3.02] {
                let dx = x - f64::clamp(x, 0., 3.);
                let expected = (rho - 2.) * (rho - 2.) + dx * dx < 1.;
                assert_eq!(
                    q.solid_place([x, 0.6 * rho, 0.8 * rho]),
                    if expected { Place::In } else { Place::Out }
                );
            }
        }
        exchange(b);
    }
    #[test]
    fn axis_change_and_nonuniform_pacing_keep_the_same_capsule() {
        let b = build::sphere([2., 1., 0.], [0., 0., -1.], 1.).unwrap();
        let t = Trajectory::bezier_tumble(
            [2., 1., -1.],
            [0., 0.9, 2.1, 3.].map(|z| [2., 1., z]),
            [0.; 3],
        )
        .unwrap();
        let s = audit(&b, &t, 100000).native.unwrap();
        assert!((volume(&s.solid) - 13. * PI / 3.).abs() < 1e-9);
        let q = Located::new(&s.solid, 1e-8);
        for (z, state) in [
            (-0.01, Place::Out),
            (0.01, Place::In),
            (4.99, Place::In),
            (5.01, Place::Out),
        ] {
            assert_eq!(q.solid_place([2., 1., z]), state);
        }
    }
    #[test]
    fn automatic_sweep_defers_outside_the_proved_motion_and_precision() {
        let b = pair(1., 0.);
        let full = path(3.);
        let decline = |p: &Trajectory, span, tol| {
            assert!(Envelope::axial_translation(&b, p, span, tol)
                .unwrap()
                .is_none());
        };
        decline(&full, [0., 0.5], 1e-8);
        decline(&full, [0., 1.], 1e-17);
        let cubic = |xs: [f64; 4], rates| {
            Trajectory::bezier_tumble([0.; 3], xs.map(|x| [x, 0., 0.]), rates).unwrap()
        };
        decline(&cubic([0., 3., 2., 1.], [0.; 3]), [0., 1.], 1e-8);
        decline(&cubic([0., 1., 2., 3.], [0., 0., 1e-12]), [0., 1.], 1e-8);
    }

    #[test]
    fn preserve_the_evidence_for_refusals() {
        let t = path(3.);
        let b = pair(1., 0.);
        let e = Envelope::new(&b, &t, [0., 1.], 3).unwrap();
        let bands = vec![vec![[-0.15, 0.15]]; 2];
        let limited = e
            .native_periodic_boundary(&bands, 1e-5, 100000, 1e-17)
            .unwrap();
        assert!(limited.boundary.graph.is_ok());
        assert!(matches!(limited.native, Err(NativeIssue::Precision(_))));
        let offset = audit(&pair(0.95, 0.1), &t, 100000);
        assert!(offset.boundary.graph.is_ok());
        assert!(matches!(offset.native, Err(NativeIssue::Circle(_))));
        let rotation = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|x| [x, 0., 0.]),
            [0.1, 0., 0.],
        )
        .unwrap();
        let ball = build::sphere([0.; 3], [1., 0., 0.], 1.).unwrap();
        let rotated = audit(&ball, &rotation, 150000);
        assert!(rotated.boundary.graph.is_ok());
        assert!(matches!(rotated.native, Err(NativeIssue::Motion)));
        let partial = audit(&b, &t, 1);
        assert!(matches!(partial.native, Err(NativeIssue::Graph(_))));
        assert!(!partial.boundary.caps[0].pending.is_empty());
    }
}
