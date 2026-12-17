//! Select whole endpoint regions by one-sided minima of moving
//! implicit solids. See lean/CapVisibility.lean.
use super::*;
use crate::util::interval::Jet;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CapLabel {
    Exposed,
    /// Entered immediately in the inward time direction.
    Inactive,
    /// Strictly inside this other component at a witnessed time.
    Buried {
        face: usize,
        time: f64,
    },
}

#[derive(Debug)]
pub enum CapPart {
    Regular(CapLabel),
    /// One root for every u. The two open sides have constant
    /// labels. The root itself belongs to the exposed boundary.
    Graph {
        other: Generator,
        root: Span,
        sides: [CapLabel; 2],
    },
}

#[derive(Debug)]
pub struct CapColumn {
    pub u: Span,
    /// Ordered, adjacent meridian intervals covering the full face.
    pub pieces: Vec<(Span, CapPart)>,
}

#[derive(Debug, Clone, Copy)]
pub enum CapIssue {
    Budget,
    Temporal(usize),
    Graph(Generator),
    Multiple,
    Link,
}

#[derive(Debug)]
pub struct CapAtlas {
    pub cap: Generator,
    pub tested: usize,
    pub columns: Vec<CapColumn>,
    /// Failed columns retain the whole meridian domain. The span
    /// after u is the first unresolved witness within that column.
    pub pending: Vec<(Span, Span, CapIssue)>,
}

// A closed ring or sphere in the actual stored frame. Form the
// inverse using cofactors instead of assuming exact orthogonality.
struct Field {
    origin: I3,
    inv: [I3; 3],
    major: f64,
    radius: f64,
}
impl Field {
    fn read(f: &crate::topo::Face) -> Option<Self> {
        let band = Band::read(f, 0.)?;
        if f.reversed {
            return None;
        }
        let (frame, major, radius) = match &f.surface {
            Surface::Sphere(frame, r) if band.v == [-FRAC_PI_2, FRAC_PI_2] => (frame, 0., *r),
            Surface::Torus(frame, big, r)
                if *big > *r
                    && band.v[1] - band.v[0] == TAU
                    && (0..2).all(|k| {
                        let wire = &f.loops[0];
                        wire[k].edge == wire[k + 2].edge && wire[k].reversed != wire[k + 2].reversed
                    }) =>
            {
                (frame, *big, *r)
            }
            _ => return None,
        };
        let [a, b, c] = [frame.x, frame.y, frame.z].map(c3);
        let d = dot3(a, cross3(b, c));
        if !(d.lo() > 0. && radius > 0. && radius.is_finite() && major.is_finite()) {
            return None;
        }
        let inv = [cross3(b, c), cross3(c, a), cross3(a, b)].map(|r| r.map(|x| x / d));
        Some(Self {
            origin: c3(frame.o),
            inv,
            major,
            radius,
        })
    }
    fn speed(&self, p: Source<2>, m: &Pose, u: Span, v: Span) -> (Iv, Iv) {
        let vel = matrix(self.inv, transpose(m.r, m.velocity(p.at)));
        let dv = matrix(self.inv, transpose(m.r, matrix(m.dr, p.d[1])));
        let (s, c) = iv(u).sin_cos();
        let (a, b) = iv(v).sin_cos();
        let n = [b * c, b * s, a];
        let dn = [-a * c, -a * s, b];
        (dot3(n, vel), dot3(dn, vel) + dot3(n, dv))
    }
    fn v(&self) -> Span {
        // Recut a ring at a quarter turn to avoid forcing the
        // outer equator onto a chart boundary.
        let h = if self.major == 0. {
            FRAC_PI_2
        } else {
            PI + FRAC_PI_2
        };
        [-FRAC_PI_2.next_up(), h.next_up()]
    }
    fn eval(&self, p: I3, d: I3, dd: I3) -> Jet<Iv> {
        let local = |i| Jet {
            v: dot3(self.inv[i], sub3(p, self.origin)),
            d: dot3(self.inv[i], d),
            dd: dot3(self.inv[i], dd),
        };
        let square = |x: Jet<Iv>| Jet {
            v: x.v.square(),
            d: (x.v * x.d).times(2.),
            dd: (x.d.square() + x.v * x.dd).times(2.),
        };
        let rho = square(local(0)) + square(local(1));
        let radial = if self.major == 0. {
            rho
        } else {
            square(rho.sqrt() - Jet::of(self.major))
        };
        radial + square(local(2)) - square(Jet::of(self.radius))
    }
}

fn transpose(m: [I3; 3], p: I3) -> I3 {
    [0, 1, 2].map(|i| dot3([m[0][i], m[1][i], m[2][i]], p))
}

impl Pose {
    fn inverse_point(&self, x: I3) -> I3 {
        add3(self.origin, transpose(self.r, sub3(x, self.c)))
    }
    // Hold the world point fixed while differentiating the inverse
    // motion through the entire time interval.
    fn temporal(&self, field: &Field, x: I3) -> Jet<Iv> {
        let y = sub3(x, self.c);
        let d = sub3(transpose(self.dr, y), transpose(self.r, self.dc));
        let dd = sub3(
            sub3(
                transpose(self.ddr, y),
                scale3(transpose(self.dr, self.dc), Iv::point(2.)),
            ),
            transpose(self.r, self.ddc),
        );
        field.eval(self.inverse_point(x), d, dd)
    }
}

// Include the exact poles and the whole meridian turn in moving
// boundary checks even when a stored seam starts just past zero.
pub(super) fn full_meridian(f: &crate::topo::Face) -> Option<Span> {
    Some(Field::read(f)?.v())
}

struct Search<'a, 'b> {
    env: &'a Envelope<'b>,
    fields: Vec<Field>,
    face: usize,
    end: usize,
    at: [Pose; 2],
    all: Pose,
    used: usize,
    limit: usize,
}

impl Search<'_, '_> {
    fn sample(&self, u: Span, v: Span) -> Source<2> {
        self.env.tool.faces()[self.face].surface.enclose([u, v])
    }

    // Inward derivative on the generating face, divided by 2r.
    // The meridian normal stays regular at a collapsed pole.
    fn inward(&self, u: Span, v: Span) -> (Iv, Iv) {
        let f = &self.fields[self.face];
        let m = &self.at[self.end];
        let p = self.sample(u, v);
        let (value, slope) = f.speed(p, m, u, v);
        let sign = if self.end == 0 { -1. } else { 1. };
        (value.times(sign), slope.times(sign))
    }

    // At an endpoint minimum of another component use its field
    // and meridian derivative, including the relative motion.
    fn level(&self, g: Generator, u: Span, v: Span) -> (Iv, Iv) {
        let (j, k) = match g {
            Start(j) => (j, 0),
            End(j) => (j, 1),
            _ => return self.inward(u, v),
        };
        let f = &self.fields[j];
        let a = &self.at[self.end];
        let b = &self.at[k];
        let p = self.sample(u, v);
        let q = b.inverse_point(a.point(p.at));
        let [du, dv] = p.d.map(|d| transpose(b.r, matrix(a.r, d)));
        let z = f.eval(q, dv, zero());
        // Centered form avoids the large dependency loss at an
        // intersection of two almost concentric supports.
        let um = iv(u).mid();
        let vm = iv(v).mid();
        let pc = self.sample([um; 2], [vm; 2]);
        let center = f.eval(b.inverse_point(a.point(pc.at)), zero(), zero()).v;
        let bound = center
            + f.eval(q, du, zero()).d * (iv(u) - Iv::point(um))
            + z.d * (iv(v) - Iv::point(vm));
        (z.v.meet(bound), z.d)
    }

    fn graph(&self, u: Span, v: Span, g: Generator, other: CapLabel) -> Result<CapPart, CapIssue> {
        let fail = CapIssue::Graph(g);
        let (_, slope) = self.level(g, u, v);
        if slope.has_zero() {
            return Err(fail);
        }
        let up = slope.lo() > 0.;
        let left = self.level(g, u, [v[0]; 2]).0;
        let right = self.level(g, u, [v[1]; 2]).0;
        if !(if up {
            left.hi() < 0. && right.lo() > 0.
        } else {
            left.lo() > 0. && right.hi() < 0.
        }) {
            return Err(fail);
        }
        let mut root = iv(v);
        for _ in 0..5 {
            let m = Iv::point(root.mid());
            let next = m - self.level(g, u, m.bounds().ok_or(fail)?).0 / slope;
            if next.hi() < root.lo() || root.hi() < next.lo() {
                return Err(fail);
            }
            root = root.meet(next);
        }
        let mut sides = [other, CapLabel::Exposed];
        if !up {
            sides.reverse();
        }
        let [lo, hi] = self.fields[self.face].v();
        if !(root.lo() > lo.next_up().next_up() && root.hi() < hi.next_down().next_down()) {
            return Err(fail);
        }
        Ok(CapPart::Graph {
            other: g,
            root: root.bounds().ok_or(fail)?,
            sides,
        })
    }

    fn decide(&mut self, u: Span, v: Span) -> Result<CapPart, CapIssue> {
        use CapLabel::*;
        if self.used >= self.limit {
            return Err(CapIssue::Budget);
        }
        self.used += 1;
        let speed = self.inward(u, v).0;
        if speed.hi() < 0. {
            return Ok(CapPart::Regular(Inactive));
        }
        let pos = self.at[self.end].point(self.sample(u, v).at);
        let own = self.all.temporal(&self.fields[self.face], pos);
        if !(own.dd.lo() > 0.
            || (if self.end == 0 {
                own.d.lo() > 0.
            } else {
                own.d.hi() < 0.
            }))
        {
            return Err(CapIssue::Temporal(self.face));
        }
        let mut event = if speed.lo() > 0. {
            None
        } else {
            Some((Face(self.face), Inactive))
        };
        for (j, f) in self.fields.iter().enumerate() {
            if j == self.face {
                continue;
            }
            let all = self.all.temporal(f, pos);
            if all.v.lo() > 0. {
                continue;
            }
            let [a, b] = self.at.each_ref().map(|m| m.temporal(f, pos));
            let time = self.env.span;
            for (k, z) in [a, b].into_iter().enumerate() {
                if z.v.hi() < 0. {
                    return Ok(CapPart::Regular(Buried {
                        face: j,
                        time: time[k],
                    }));
                }
            }
            let k = if all.d.lo() > 0. || (all.dd.lo() > 0. && a.d.lo() > 0.) {
                0
            } else if all.d.hi() < 0. || (all.dd.lo() > 0. && b.d.hi() < 0.) {
                1
            } else {
                return Err(CapIssue::Temporal(j));
            };
            let g = if k == 0 { Start(j) } else { End(j) };
            let score = self.level(g, u, v).0;
            if score.lo() > 0. {
                continue;
            }
            let other = Buried {
                face: j,
                time: time[k],
            };
            if score.hi() < 0. {
                return Ok(CapPart::Regular(other));
            }
            if event.is_some() {
                return Err(CapIssue::Multiple);
            }
            event = Some((g, other));
        }
        match event {
            Some((g, other)) => self.graph(u, v, g, other),
            None => Ok(CapPart::Regular(Exposed)),
        }
    }
}

impl Search<'_, '_> {
    // Never put an undecided root on a new meridian wall. If no
    // regular cut works, split the angular domain and try again.
    fn meridian(
        &mut self,
        c: &mut CapColumn,
        v: Span,
        depth: usize,
    ) -> Result<(), (Span, CapIssue)> {
        let err = match self.decide(c.u, v) {
            Ok(piece) => {
                c.pieces.push((v, piece));
                return Ok(());
            }
            Err(e) => e,
        };
        if depth > 0 && self.used < self.limit {
            for f in [0.5, 0.375, 0.625] {
                let m = v[0] + (v[1] - v[0]) * f;
                if v[0] < m
                    && m < v[1]
                    && matches!(self.decide(c.u, [m; 2]), Ok(CapPart::Regular(_)))
                {
                    self.meridian(c, [v[0], m], depth - 1)?;
                    return self.meridian(c, [m, v[1]], depth - 1);
                }
            }
        }
        Err((
            v,
            if self.used >= self.limit {
                CapIssue::Budget
            } else {
                err
            },
        ))
    }
}

impl CapColumn {
    fn transitions(&self) -> impl Iterator<Item = (Generator, Span, bool)> + '_ {
        self.pieces.iter().filter_map(|(_, p)| match p {
            CapPart::Graph { other, root, sides } => {
                Some((*other, *root, sides[0] == CapLabel::Exposed))
            }
            _ => None,
        })
    }
    // Both partitions cover the same complete fiber. Crossing
    // identities follow by order, with an enclosure consistency check.
    fn agrees(&self, b: &Self) -> bool {
        let exposed = |c: &Self| match c.pieces[0].1 {
            CapPart::Regular(x) => x == CapLabel::Exposed,
            CapPart::Graph { sides, .. } => sides[0] == CapLabel::Exposed,
        };
        exposed(self) == exposed(b)
            && self.transitions().count() == b.transitions().count()
            && self
                .transitions()
                .zip(b.transitions())
                .all(|((a, x, p), (b, y, q))| a == b && p == q && x[0] <= y[1] && y[0] <= x[1])
    }
}

impl Envelope<'_> {
    /// Classify a whole time cap for a union of closed, outward
    /// implicit components. Supports full spherical and ring-torus
    /// faces. Unresolved columns never supply a partial partition.
    /// The limit counts attempts to classify a meridian interval.
    pub fn cap_atlas(&self, cap: Generator, limit: usize) -> Result<CapAtlas, KernelError> {
        let (face, end) = match cap {
            Start(i) => (i, 0),
            End(i) => (i, 1),
            _ => return Err(KernelError::failed("expected time cap")),
        };
        let Trajectory::General(path) = self.path else {
            return Err(KernelError::failed("expected motion jets"));
        };
        let fields: Vec<_> = self
            .tool
            .faces()
            .iter()
            .map(Field::read)
            .collect::<Option<_>>()
            .ok_or_else(|| KernelError::failed("expected complete outward implicit faces"))?;
        if face >= fields.len()
            || !self.tool.closed()
            || self.tool.connected_shells().len() != fields.len()
        {
            return Err(KernelError::failed(
                "expected one closed face per component",
            ));
        }
        let pose = |t: Span| {
            iv(t)
                .0
                .and_then(|d| path.motion_jet(d))
                .map(Pose::from)
                .ok_or_else(|| KernelError::failed("missing motion enclosure"))
        };
        let at = [pose([self.span[0]; 2])?, pose([self.span[1]; 2])?];
        let full = fields[face].v();
        let mut search = Search {
            env: self,
            fields,
            face,
            end,
            at,
            all: pose(self.span)?,
            used: 0,
            limit,
        };
        let mut out = CapAtlas {
            cap,
            tested: 0,
            columns: Vec::new(),
            pending: Vec::new(),
        };
        let mut todo = vec![([0., (Iv::point(0.) + turn()).hi()], 0)];
        while let Some((u, level)) = todo.pop() {
            let mut col = CapColumn {
                u,
                pieces: Vec::new(),
            };
            match search.meridian(&mut col, full, 7) {
                Ok(()) => out.columns.push(col),
                Err((v, why)) if level >= 10 || search.used >= limit => {
                    out.pending.push((u, v, why))
                }
                Err(_) => {
                    let mid = iv(u).mid();
                    todo.push(([mid, u[1]], level + 1));
                    todo.push(([u[0], mid], level + 1));
                }
            }
        }
        if out.pending.is_empty() {
            for (a, b) in out.columns.iter().zip(out.columns.iter().cycle().skip(1)) {
                if !a.agrees(b) {
                    out.pending.push(([b.u[0]; 2], full, CapIssue::Link));
                }
            }
        }
        out.tested = search.used;
        Ok(out)
    }
}

#[path = "shells.rs"]
mod shells;
pub use shells::{BoundaryIssue, ClosedRegion, CycleUse, PeriodicBoundary, ShellGraph};

#[path = "native.rs"]
mod native;
pub use native::{NativeBoundary, NativeIssue, NativeShell, TranslationCover};
