//! Local tests on a projected support. All derivatives use the stored
//! (u,v,t) order. For two unknowns, pad with the fixed coordinate G.
use super::*;

#[derive(Debug, Clone, Copy)]
pub enum ProjectionTest {
    /// The projection and constraint tests exclude all roots in this box.
    Empty,
    /// Every feasible root in this box is nonsingular. This
    /// alone implies neither existence nor uniqueness of a section.
    Regular,
    /// One simple critical point per transverse value, strictly inside
    /// the search box. The scan interval encloses its projected image.
    Fold {
        within: Box3,
        scan: Span,
        minimum: bool,
    },
    /// No conclusion, including when higher derivatives are unavailable.
    Unknown,
}

#[derive(Debug)]
pub struct EventBox {
    pub support: SearchBox,
    pub scan: Span,
    pub transverse: Span,
    pub test: ProjectionTest,
    pub boundaries: Vec<BoundaryEvent>,
}

fn triple(a: I3, b: I3, c: I3) -> Iv {
    dot3(a, cross3(b, c))
}
fn inside(x: Iv, [a, b]: Span) -> bool {
    x.lo() > a && x.hi() < b
}
fn outside(x: Iv, [a, b]: Span) -> bool {
    x.hi() < a || x.lo() > b
}

struct Projected {
    values: I3,
    rows: Matrix,
}

impl Projected {
    fn det(&self) -> Iv {
        let [a, b, c] = self.rows;
        triple(a, b, c)
    }
}

// Both origin coordinates are free. Eliminate the remaining coordinate
// along the line directly. The pivot need only be nonzero.
struct Frame<'s, 'e, 'a> {
    sys: Equations<'s, 'e, 'a>,
    scan: usize,
}

impl Equations<'_, '_, '_> {
    // Same two unnormalized projection rows and order as read().
    pub(in crate::swept::degree::isolation) fn projection_hessians(
        &self,
        args: Box3,
    ) -> Option<[Matrix; 2]> {
        let frame = Frame {
            sys: Equations { ..*self },
            scan: (self.line.k + 1) % 3,
        };
        let [a, b, _] = frame.hessians(args)?;
        Some([a, b].map(|h| h.map(|r| scale3(r, self.line.dir[self.line.k]))))
    }
}

impl Frame<'_, '_, '_> {
    fn three(&self) -> bool {
        self.sys.cell.on_sheet || matches!(self.sys.cell.generator, Face(_))
    }

    fn project(&self, v: [Iv; 2]) -> [Iv; 2] {
        let p = self.sys.line;
        let i = usize::from((p.k + 1) % 3 != self.scan);
        [v[i] / p.dir[p.k], v[1 - i] / p.dir[p.k]]
    }

    fn read(&self, args: Box3) -> Option<Projected> {
        let (f, j) = self.sys.read(args)?;
        let [x, y] = self.project([f[0], f[1]]);
        let pair: [[Iv; 2]; 3] = std::array::from_fn(|i| self.project([j[0][i], j[1][i]]));
        let mut rows = [pair.map(|p| p[0]), pair.map(|p| p[1]), j[2]];
        if !self.three() {
            let fixed = self.sys.cell.axes()[2];
            rows[0][fixed] = Iv::point(0.);
            rows[1][fixed] = Iv::point(0.);
            rows[2][fixed] = Iv::point(1.);
        }
        Some(Projected {
            values: [x, y, f[2]],
            rows,
        })
    }

    // Hessians of X, Y and G. A contact face would also need a
    // third-order source and motion jet for the normal-speed row.
    fn hessians(&self, args: Box3) -> Option<[Matrix; 3]> {
        let env = self.sys.index.env;
        let g = self.sys.cell.generator;
        let [u, _, t] = args;
        let p = source(env, g, args)?;
        let z = zero();
        let dd = match g {
            Face(_) | Slid(_) => return None,
            Start(i) | End(i) => second(&env.tool.faces()[i].surface, args, &p)?,
            Edge(i) => {
                if let Some(c) = cut(env, g) {
                    second(c.sheet, args, &p)?
                } else {
                    let EdgeCurve::Curve(curve) = &env.tool.edge(env.edges[i]).curve else {
                        return None;
                    };
                    let a = match curve {
                        Curve::Line { .. } => z,
                        Curve::Circle(f, _) | Curve::Ellipse(f, ..) => sub3(c3(f.o), p.at),
                        Curve::BSpline(s) => s.acceleration(u, p.at, p.d[0])?,
                        _ => return None,
                    };
                    [a, z, z]
                }
            }
            Knot(i, k, bits) => {
                let fixed = [f64::from_bits(bits); 2];
                let uv = if k == 0 { [fixed, u] } else { [u, fixed] };
                let s = &env.tool.faces()[i].surface;
                let q = s.enclose(uv);
                [second(s, [uv[0], uv[1], t], &q)?[2 * (1 - k)], z, z]
            }
        };
        let m = Pose::from(self.sys.index.path.motion_jet(iv(t).0?)?);
        let [uu, uv, vv] = dd.map(|v| matrix(m.r, v));
        let [ut, vt] = p.d.map(|v| matrix(m.dr, v));
        let tt = add3(m.ddc, matrix(m.ddr, sub3(p.at, m.origin)));
        let mut h = [[z; 3]; 3];
        for (i, row) in [[uu, uv, ut], [uv, vv, vt], [ut, vt, tt]]
            .iter()
            .enumerate()
        {
            for (j, &v) in row.iter().enumerate() {
                if !self.three() && [i, j].contains(&self.sys.cell.axes()[2]) {
                    continue;
                }
                let [a, b] = self.project(self.sys.line.project(v));
                h[0][i][j] = a;
                h[1][i][j] = b;
            }
        }
        if let Some(c) = cut(env, g) {
            // G = dot(x,x) - r² in the cylinder's two radial coordinates.
            let rel = sub3(p.at, c3(c.frame.o));
            for e in [c.frame.x, c.frame.y].map(c3) {
                let d = p.d.map(|a| dot3(a, e));
                for i in 0..2 {
                    for j in 0..2 {
                        h[2][i][j] = h[2][i][j]
                            + (d[i] * d[j] + dot3(rel, e) * dot3(dd[i + j], e)).times(2.);
                    }
                }
            }
        }
        Some(h)
    }

    // H = det(dX,dY,dG). Solve Y = y, H = 0 and, for a constrained
    // support, G = 0. The determinant of the augmented system gives
    // the signed second rate along the constant-Y tangent.
    fn fold<const N: usize>(&self, args: Box3, y: Span) -> Option<Box3> {
        let axes = self.sys.cell.axes();
        let x: [Span; N] = std::array::from_fn(|i| args[axes[i]]);
        let (mid, radius) = isolate::about(&x);
        let p = self.read(args)?;
        let [a, b, c] = p.rows;
        let [ha, hb, hc] = self.hessians(args)?;
        let dh = std::array::from_fn(|i| {
            triple(ha[i], b, c) + triple(a, hb[i], c) + triple(a, b, hc[i])
        });
        let m = self.read(self.sys.lift(mid.map(|v| [v; 2])))?;
        let f = [m.values[1] - iv(y), m.det(), m.values[2]];
        let rows = [b, dh, c];
        let j = std::array::from_fn(|i| std::array::from_fn(|k| rows[i][axes[k]]));
        let (_, k) = isolate::image(mid, radius, std::array::from_fn(|i| f[i]), j).ok()?;
        let mut inner = x;
        for i in 0..N {
            inner[i] = [x[i][0].max(k[i].lo()), x[i][1].min(k[i].hi())];
            if inner[i][0] >= inner[i][1] {
                return None;
            }
        }
        Some(self.sys.lift(inner))
    }

    // In a fixed row use the point transverse equation to contract
    // parameters *before* retrying the determinant. Even when H may be
    // zero, each mean-value row independently bounds any coordinate
    // whose coefficient excludes zero. No inversion of J is required.
    fn rank_on_row(&self, x: Span, y: Span) -> Option<ProjectionTest> {
        let initial = self.sys.cell.args;
        let axes = self.sys.cell.axes();
        let n = if self.three() { 3 } else { 2 };
        let mut remaining = 96;
        let mut todo = vec![initial];
        let mut witness = None;
        let mut possible = false;
        'boxes: while let Some(mut args) = todo.pop() {
            if remaining == 0 {
                return None;
            }
            remaining -= 1;
            let p = self.read(args)?;
            if outside(p.values[0], x) || outside(p.values[1], y) || !p.values[2].has_zero() {
                continue;
            }
            let (mid, mut r) = isolate::about(&args);
            let m = self.read(mid.map(|v| [v; 2]))?;
            let rhs = [iv(x) - m.values[0], iv(y) - m.values[1], -m.values[2]];
            for _ in 0..2 {
                for i in 0..n {
                    let j = p.rows[i];
                    for &a in &axes[..n] {
                        if j[a].has_zero() {
                            continue;
                        }
                        let diff = axes[..n]
                            .iter()
                            .filter(|&&b| b != a)
                            .fold(rhs[i], |v, &b| v - j[b] * r[b])
                            / j[a];
                        let l = r[a].lo().max(diff.lo());
                        let h = r[a].hi().min(diff.hi());
                        if l > h {
                            continue 'boxes;
                        }
                        r[a] = Iv::new(l, h);
                    }
                }
            }
            for &a in &axes[..n] {
                let t = Iv::point(mid[a]) + r[a];
                args[a] = [args[a][0].max(t.lo()), args[a][1].min(t.hi())];
                if args[a][0] > args[a][1] {
                    continue 'boxes;
                }
                // A point alone cannot select a one-sided spline chart.
                if args[a][0] == args[a][1] {
                    return None;
                }
            }
            let cell = SearchBox {
                args,
                ..self.sys.cell
            };
            let local = Frame {
                sys: Equations { cell, ..self.sys },
                scan: self.scan,
            };
            match local.classify(x, y) {
                Some(ProjectionTest::Empty) => continue,
                Some(ProjectionTest::Regular) => {
                    possible = true;
                    continue;
                }
                Some(fold @ ProjectionTest::Fold { .. }) => {
                    if witness.is_some() {
                        return None;
                    }
                    witness = Some(fold);
                    continue;
                }
                _ => {}
            }
            // Nonsingularity of the preconditioned system may survive
            // cancellation in an interval expansion of the determinant.
            let j = local.read(args)?.rows;
            if let Ok((inv, _)) = isolate::image([0.; 3], zero(), zero(), j) {
                let e = std::array::from_fn(|i| {
                    std::array::from_fn(|k| {
                        (0..3).fold(Iv::point(if i == k { 1. } else { 0. }), |v, l| {
                            v - j[l][k].times(inv[i][l])
                        })
                    })
                });
                if contracts(e, None) {
                    possible = true;
                    continue;
                }
            }
            let width = |[l, h]: Span| h - l;
            let size = |i: usize| width(args[i]) / width(initial[i]);
            let &a = axes[..n]
                .iter()
                .max_by(|&&a, &&b| size(a).total_cmp(&size(b)))?;
            let [l, h] = args[a];
            let m = 0.5 * l + 0.5 * h;
            if !(l < m && m < h) {
                return None;
            }
            let mut left = args;
            left[a][1] = m;
            args[a][0] = m;
            todo.push(left);
            todo.push(args);
        }
        Some(witness.unwrap_or(if possible {
            ProjectionTest::Regular
        } else {
            ProjectionTest::Empty
        }))
    }

    fn classify(&self, x: Span, y: Span) -> Option<ProjectionTest> {
        let mut args = self.sys.cell.args;
        let p = self.read(args)?;
        if outside(p.values[0], x) || outside(p.values[1], y) || !p.values[2].has_zero() {
            return Some(ProjectionTest::Empty);
        }
        if !p.det().has_zero() {
            return Some(ProjectionTest::Regular);
        }
        let axes = self.sys.cell.axes();
        let n = if self.three() { 3 } else { 2 };
        let mut proved = false;
        for _ in 0..6 {
            let next = if n == 3 {
                self.fold::<3>(args, y)
            } else {
                self.fold::<2>(args, y)
            };
            let Some(next) = next else { break };
            proved |= axes[..n]
                .iter()
                .all(|&i| args[i][0] < next[i][0] && next[i][1] < args[i][1]);
            args = next;
            if proved {
                let p = self.read(args)?;
                if !inside(p.values[0], x) {
                    continue;
                }
                let [a, b, c] = p.rows;
                let [ha, hb, hc] = self.hessians(args)?;
                let dh = std::array::from_fn(|i| {
                    triple(ha[i], b, c) + triple(a, hb[i], c) + triple(a, b, hc[i])
                });
                let turn = triple(dh, b, c);
                if !turn.has_zero() {
                    return Some(ProjectionTest::Fold {
                        within: args,
                        scan: [p.values[0].lo(), p.values[0].hi()],
                        minimum: turn.lo() > 0.,
                    });
                }
            }
        }
        None
    }
}

/// A witness on a support boundary. Search subdivisions alone are
/// excluded. A source knot is a support limit even on a smooth join.
#[derive(Debug, Clone, Copy)]
pub enum BoundaryEvent {
    /// Two distinct parameter limits at the same regular root.
    Corner {
        parameters: [usize; 2],
        origin: [Span; 2],
    },
    /// Y restricted to a side has a strict nondegenerate extremum.
    Tangency {
        parameter: usize,
        upper: bool,
        origin: [Span; 2],
    },
}

impl Frame<'_, '_, '_> {
    // Check for two simultaneous support limits. A constrained
    // support has one free parameter left. A strict interval Newton
    // inclusion in it locates the corner and excludes a grazing tie.
    fn corner(&self, mut args: Box3, free: Option<usize>) -> Option<Projected> {
        if let Some(k) = free {
            let mut proved = false;
            for _ in 0..4 {
                let d = self.read(args)?.rows[2][k];
                if d.has_zero() {
                    return None;
                }
                let m = iv(args[k]).mid();
                let mut at = args;
                at[k] = [m; 2];
                let v = Iv::point(m) - self.read(at)?.values[2] / d;
                proved |= inside(v, args[k]);
                args[k] = [v.lo().max(args[k][0]), v.hi().min(args[k][1])];
                if args[k][0] >= args[k][1] {
                    return None;
                }
            }
            if !proved {
                return None;
            }
        }
        self.read(args)
    }

    fn tangent(&self, mut args: Box3, k: usize) -> Option<Projected> {
        let mut proved = false;
        for _ in 0..4 {
            let d = self.hessians(args)?[1][k][k];
            if d.has_zero() {
                return None;
            }
            let m = iv(args[k]).mid();
            let mut at = args;
            at[k] = [m; 2];
            let v = Iv::point(m) - self.read(at)?.rows[1][k] / d;
            proved |= inside(v, args[k]);
            args[k] = [v.lo().max(args[k][0]), v.hi().min(args[k][1])];
            if args[k][0] >= args[k][1] {
                return None;
            }
        }
        if !proved {
            return None;
        }
        self.read(args)
    }

    fn boundaries(&self, x: Span, y: Span) -> Vec<BoundaryEvent> {
        let mut out = Vec::new();
        let cell = self.sys.cell;
        let n = if self.three() { 3 } else { 2 };
        let axes = cell.axes();
        let ends = |i: usize| {
            cell.args[i].into_iter().enumerate().filter(move |&(_, v)| {
                self.sys
                    .index
                    .source_limits
                    .contains(&(cell.generator, i, limit_bits(v)))
            })
        };
        let locate = |p: Projected| {
            let [a, b, _] = p.values;
            (!p.det().has_zero() && inside(a, x) && inside(b, y))
                .then_some([[a.lo(), a.hi()], [b.lo(), b.hi()]])
        };
        for (k, &i) in axes[..n].iter().enumerate() {
            for (side, u) in ends(i) {
                let mut args = cell.args;
                args[i] = [u; 2];
                if n == 2 {
                    if let Some(origin) = self.tangent(args, axes[1 - k]).and_then(locate) {
                        out.push(BoundaryEvent::Tangency {
                            parameter: i,
                            upper: side == 1,
                            origin,
                        });
                    }
                }
                for &j in &axes[k + 1..n] {
                    for (_, v) in ends(j) {
                        let mut corner = args;
                        corner[j] = [v; 2];
                        if let Some(origin) = self
                            .corner(corner, (n == 3).then_some(3 - i - j))
                            .and_then(locate)
                        {
                            out.push(BoundaryEvent::Corner {
                                parameters: [i, j],
                                origin,
                            });
                        }
                    }
                }
            }
        }
        out
    }
}

impl BoundaryCover<'_, '_, '_> {
    pub(super) fn classify(
        &self,
        origin: V,
        axes: [usize; 2],
        x: Span,
        y: Span,
        cell: SearchBox,
        poses: &PoseCache,
    ) -> EventBox {
        let [a, b] = axes;
        let k = 3 - a - b;
        let mut out = EventBox {
            support: cell,
            scan: x,
            transverse: y,
            test: ProjectionTest::Unknown,
            boundaries: Vec::new(),
        };
        if self.tree.dir[k] == 0. {
            return out;
        }
        let mut anchor = zero();
        anchor[k] = Iv::point(origin[k]);
        let projection = Projection {
            origin: anchor,
            dir: c3(self.tree.dir),
            k,
        };
        let frame = Frame {
            sys: Equations {
                index: self.tree.index,
                line: &projection,
                poses,
                cell,
                shared: true,
            },
            scan: a,
        };
        out.test = frame
            .classify(x, y)
            .or_else(|| {
                if y[0] == y[1] {
                    frame.rank_on_row(x, y)
                } else {
                    None
                }
            })
            .unwrap_or(ProjectionTest::Unknown);
        if y[0] < y[1] && !matches!(out.test, ProjectionTest::Empty) {
            out.boundaries = frame.boundaries(x, y);
        }
        out
    }

    /// Compute a refined row and annotate its pending supports. Choose
    /// distinct scan and transverse origin axes. The third coordinate
    /// is fixed. The original pending boxes are preserved.
    pub fn event_row(
        &self,
        point: V,
        axes: [usize; 2],
        steps: usize,
        limit: usize,
    ) -> Option<(SectionRow, Vec<EventBox>)> {
        let [a, b] = axes;
        if a == b || b >= 3 {
            return None;
        }
        let row = self.refine_row(point, a, steps, limit)?;
        let poses = Default::default();
        let events = row
            .unresolved
            .iter()
            .enumerate()
            .map(|(i, &(x, c))| {
                if i < self.tree.index.deferred.len() {
                    EventBox {
                        support: c,
                        scan: x,
                        transverse: [point[b]; 2],
                        test: ProjectionTest::Unknown,
                        boundaries: vec![],
                    }
                } else {
                    self.classify(point, axes, x, [point[b]; 2], c, &poses)
                }
            })
            .collect();
        Some((row, events))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;
    use std::f64::consts::PI;

    fn slide() -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn contact_derivatives_keep_the_selected_side_of_a_double_knot() {
        // A quadratic with z = 0 up to v=1, then z=2(v-1)+(v-1)^2.
        let poles: Vec<_> = [0., 1.]
            .map(|x| {
                vec![
                    [x, 0., 0.],
                    [x, 0.5, 0.],
                    [x, 1., 0.],
                    [x, 1.5, 1.],
                    [x, 2., 3.],
                ]
            })
            .into();
        for weights in [None, Some(vec![vec![1.; 5]; 2])] {
            let net = crate::nurbs::Net::of(
                1,
                2,
                vec![0., 0., 1., 1.],
                vec![0., 0., 0., 1., 1., 2., 2., 2.],
                poles.clone(),
                weights,
            );
            net.check().unwrap();
            let u = [0.4, 0.6];
            let left = [u, [0., 1.]];
            for v in [[0.99, 1.], [1., 1.]] {
                let (p, span) = net.contact_span(left, [u, v]).unwrap();
                let vv = net.second_in_spans(u, v, &p, Some(span)).unwrap()[2];
                assert!(magnitude(p.d[1][2]) < 1e-8 && magnitude(vv[2]) < 1e-8);
                assert!(p.at[2].has_zero());
            }
            let v = [1., 1.];
            let q = net.enclose([u, v]);
            assert!((q.d[1][2].lo()..=q.d[1][2].hi()).contains(&2.));
            let both = net.enclose([u, [0.99, 1.]]);
            assert!(both.d[1][2].has_zero() && both.d[1][2].hi() >= 2.);
            assert!(net.contact_span([u, [0., 2.]], [u, [0.99, 1.]]).is_none());
        }
    }

    #[test]
    fn sphere_fold_follows_the_limb_over_an_interval() {
        let ball = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&ball, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let poses = Default::default();
        let cover = index
            .isolate_adaptive([0.; 3], [1., 1., 0.], [0., 0., 1.], 0, 0)
            .unwrap()
            .continue_boundaries(0);
        for u in [0.73, 3.87] {
            let [x, y, _] = ball.faces()[0].surface.point([u, 0.]);
            let cell = SearchBox {
                generator: Start(0),
                on_sheet: false,
                args: [[u - 0.02, u + 0.02], [-0.02, 0.02], [0.; 2]],
            };
            let ys = [y - 0.001, y + 0.001];
            let scan = [x - 0.02, x + 0.02];
            let event = cover.classify([0.; 3], [0, 1], scan, ys, cell, &poses);
            let ProjectionTest::Fold {
                scan: [a, b],
                minimum,
                ..
            } = event.test
            else {
                panic!("{event:?}")
            };
            assert_eq!(minimum, x < 0.);
            for t in [ys[0], y, ys[1]] {
                let exact = x.signum() * (1. - t * t).sqrt();
                assert!(a <= exact && exact <= b, "{event:?} {exact}");
            }
            let wrong = cover.classify([0.; 3], [0, 1], [1.5, 2.], ys, cell, &poses);
            assert!(matches!(wrong.test, ProjectionTest::Empty));
            // A fold outside the requested scan interval is not a witness.
            let narrow = cover.classify([0.; 3], [0, 1], [x + 0.002, x + 0.003], ys, cell, &poses);
            assert!(!matches!(narrow.test, ProjectionTest::Fold { .. }));
        }
    }

    #[test]
    fn boundary_tangency_is_distinct_from_a_projection_fold() {
        let ball = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&ball, &path, [0., 1.], 8).unwrap();
        let mut index = env.section_index(8).unwrap();
        let u = PI / 2.;
        let [x, y, _] = ball.faces()[0].surface.point([u, 0.4]);
        let cell = SearchBox {
            generator: Start(0),
            on_sheet: false,
            args: [[u - 0.05, u + 0.05], [0.4, 0.5], [0.; 2]],
        };
        // Artificial source trim with a latitude boundary at v = 0.4.
        for i in [0, 1] {
            index
                .source_limits
                .insert((Start(0), i, limit_bits(cell.args[i][0])));
        }
        let axes = if x.abs() < y.abs() { [0, 1] } else { [1, 0] };
        let cover = index
            .isolate_adaptive([0.; 3], [1., 1., 0.], [0., 0., 1.], 0, 0)
            .unwrap()
            .continue_boundaries(0);
        let event = cover.classify(
            [0.; 3],
            axes,
            [-2., 2.],
            [-2., 2.],
            cell,
            &Default::default(),
        );
        assert!(matches!(event.test, ProjectionTest::Regular));
        assert!(
            event.boundaries.iter().any(|e| matches!(
                e,
                BoundaryEvent::Tangency {
                    parameter: 1,
                    upper: false,
                    ..
                }
            )),
            "{event:?}"
        );
        assert!(event.boundaries.iter().any(|e| matches!(
            e,
            BoundaryEvent::Corner {
                parameters: [0, 1],
                ..
            }
        )));
    }
}
