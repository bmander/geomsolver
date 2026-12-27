use super::*;
use crate::util::par;
use first::Starts;
use std::sync::{Mutex, OnceLock};

#[derive(Clone, Copy)]
pub(super) struct Seed {
    pub g: Generator,
    pub center: usize,
    pub lo: V,
    pub hi: V,
}

#[derive(Clone, Copy)]
struct Bounds {
    lo: V,
    hi: V,
}
impl Bounds {
    fn new() -> Self {
        Self {
            lo: [f64::INFINITY; 3],
            hi: [f64::NEG_INFINITY; 3],
        }
    }
    fn add(&mut self, x: V) {
        for k in 0..3 {
            self.lo[k] = self.lo[k].min(x[k]);
            self.hi[k] = self.hi[k].max(x[k]);
        }
    }
    fn join(&mut self, other: &Self) {
        self.add(other.lo);
        self.add(other.hi);
    }
    fn grow(&mut self, d: f64) {
        self.lo = self.lo.map(|x| x - d);
        self.hi = self.hi.map(|x| x + d)
    }
}

/// Eight values of each coordinate side by side, single precision.
type Lanes = [[f32; WIDE]; 3];
const WIDE: usize = 8;

/// Up to eight boxes, rounded outward, read together.
#[derive(Clone, Copy)]
struct Boxes {
    lo: Lanes,
    hi: Lanes,
}
/// A node of the tree walked: up to eight boxes, and what is in each.
struct Wide {
    boxes: Boxes,
    // Another of these, or a group of cells where LEAF is added.
    child: [u32; WIDE],
}
const LEAF: u32 = 1 << 31;

/// Up to eight cells side by side. The centre of each posed in the world,
/// with the columns of its first Newton step scaled by the cell's size:
/// its linear image is p + xa + yb + zw, each of x, y, z within a half.
struct Group {
    boxes: Boxes,
    point: Lanes,
    a: Lanes,
    b: Lanes,
    // Of the contact row of a face, or one of the two below.
    row: [u32; WIDE],
}
const PLANAR: u32 = u32::MAX;
const UNKNOWN: u32 = u32::MAX - 1;

/// The third column and the contact equation, whose gradient's entries
/// are scaled to a unit sum of magnitudes.
#[derive(Clone, Copy)]
struct Row {
    velocity: [f32; 3],
    gradient: [f32; 3],
    value: f32,
}

/// A cell's centre and columns before they are set among their group.
#[derive(Clone, Copy)]
struct Step {
    point: V,
    a: V,
    b: V,
    row: u32,
}

// `solve` gives up on a step past 5/4, three quarters of a cell beyond the
// border. The margin covers the single precision of what is stored. See
// lean/FirstStep.lean.
const FAR: f64 = 1.25 * (1. + 1e-3);

fn single(v: V) -> [f32; 3] {
    v.map(|x| x as f32)
}
fn double(v: [f32; 3]) -> V {
    v.map(f64::from)
}
fn sum(v: V) -> f64 {
    v[0].abs() + v[1].abs() + v[2].abs()
}
fn finite(x: f64) -> f32 {
    x.clamp(-1e30, 1e30) as f32
}

impl Boxes {
    // An empty box is met by nothing.
    const NONE: Self = Self {
        lo: [[1e30; WIDE]; 3],
        hi: [[-1e30; WIDE]; 3],
    };
    fn set(&mut self, i: usize, b: &Bounds) {
        for k in 0..3 {
            self.lo[k][i] = (b.lo[k] as f32).next_down();
            self.hi[k][i] = (b.hi[k] as f32).next_up();
        }
    }
    /// Which boxes the line meets past `low`, a bit each.
    #[inline(always)]
    fn met(&self, l: &Ray) -> u32 {
        let mut near = [l.low; WIDE];
        let mut far = [1e30f32; WIDE];
        for k in 0..3 {
            let (o, d) = (l.origin[k], l.inverse[k]);
            // Which side is nearer is one question for all eight.
            let (first, last) = if d < 0. {
                (&self.hi[k], &self.lo[k])
            } else {
                (&self.lo[k], &self.hi[k])
            };
            for i in 0..WIDE {
                let u = (first[i] - o) * d;
                let v = (last[i] - o) * d;
                near[i] = if u > near[i] { u } else { near[i] };
                far[i] = if v < far[i] { v } else { far[i] };
            }
        }
        let mut mask = 0;
        for i in 0..WIDE {
            mask |= u32::from(near[i] <= far[i]) << i;
        }
        mask
    }
}

/// A line as the tree reads it, a coordinate it does not move in given a
/// steep but finite slope.
#[derive(Clone, Copy)]
struct Ray {
    origin: [f32; 3],
    inverse: [f32; 3],
    x: [f32; 3],
    y: [f32; 3],
    low: f32,
}
impl Ray {
    fn new(l: &Line, low: f64) -> Self {
        Self {
            origin: single(l.origin),
            inverse: l.inverse.map(finite),
            x: single(l.x),
            y: single(l.y),
            low: finite(low),
        }
    }
}

impl Group {
    const NONE: Self = Self {
        boxes: Boxes::NONE,
        point: [[0.; WIDE]; 3],
        a: [[0.; WIDE]; 3],
        b: [[0.; WIDE]; 3],
        row: [UNKNOWN; WIDE],
    };
    fn set(&mut self, i: usize, bounds: &Bounds, s: &Step) {
        self.boxes.set(i, bounds);
        for (to, v) in [
            (&mut self.point, s.point),
            (&mut self.a, s.a),
            (&mut self.b, s.b),
        ] {
            for k in 0..3 {
                to[k][i] = v[k] as f32;
            }
        }
        self.row[i] = s.row;
    }

    /// Which cells of two unknowns `solve` leaves at its first step, for all
    /// eight at once in single precision.
    #[inline(always)]
    fn passed(&self, l: &Ray) -> u32 {
        const F: f32 = FAR as f32;
        let mut r = [[0f32; WIDE]; 2];
        let mut a = [[0f32; WIDE]; 2];
        let mut b = [[0f32; WIDE]; 2];
        for (j, u) in [l.x, l.y].into_iter().enumerate() {
            for i in 0..WIDE {
                r[j][i] = u[0] * (self.point[0][i] - l.origin[0])
                    + u[1] * (self.point[1][i] - l.origin[1])
                    + u[2] * (self.point[2][i] - l.origin[2]);
                a[j][i] = u[0] * self.a[0][i] + u[1] * self.a[1][i] + u[2] * self.a[2][i];
                b[j][i] = u[0] * self.b[0][i] + u[1] * self.b[1][i] + u[2] * self.b[2][i];
            }
        }
        let mut mask = 0;
        for i in 0..WIDE {
            let det = (a[0][i] * b[1][i] - b[0][i] * a[1][i]).abs();
            let ra = (r[0][i] * a[1][i] - r[1][i] * a[0][i]).abs();
            let rb = (r[0][i] * b[1][i] - r[1][i] * b[0][i]).abs();
            let far = (ra > F * det) | (rb > F * det);
            mask |= u32::from(far & (self.row[i] == PLANAR)) << i;
        }
        mask
    }

    /// Whether `solve` leaves cell `i` at its first step.
    fn leaves(&self, i: usize, l: &Line, rows: &[Row]) -> bool {
        if self.row[i] == UNKNOWN {
            return false;
        }
        let at = |v: &Lanes| double(v.map(|v| v[i]));
        let d = sub(at(&self.point), l.origin);
        let project = |v: V| [dot(l.x, v), dot(l.y, v)];
        let r = project(d);
        let (a, b) = (project(at(&self.a)), project(at(&self.b)));
        let wedge = |u: [f64; 2], v: [f64; 2]| u[0] * v[1] - u[1] * v[0];
        if self.row[i] == PLANAR {
            return wedge(r, b).abs().max(wedge(r, a).abs()) > FAR * wedge(a, b).abs();
        }
        let row = &rows[self.row[i] as usize];
        let (w, g) = (project(double(row.velocity)), double(row.gradient));
        let (x, y) = ([a[0], b[0], w[0]], [a[1], b[1], w[1]]);
        let cofactor = cross(y, g);
        let step = add(
            add(scale(cofactor, r[0]), scale(cross(g, x), r[1])),
            scale(cross(x, y), f64::from(row.value)),
        );
        let det = dot(x, cofactor).abs();
        step.into_iter().any(|s| s.abs() > FAR * det)
    }
}

#[derive(Default)]
pub(super) struct Index {
    tree: Vec<Wide>,
    root: u32,
    groups: Vec<Vec<Group>>,
    rows: Vec<Row>,
    // Cut like the groups, so that each stays where it was written.
    seeds: Vec<Vec<Seed>>,
    // One record per source interval, shared by every time slab.
    pub first: Vec<(V, V, V)>,
    // What the cells on each are restarted from, from 8 corners and then 64
    // parts, evaluated where first asked for.
    starts: Vec<OnceLock<Option<Box<[Starts; 2]>>>>,
    // Only active face slabs need the contact velocity and gradient.
    // Their position and partials are shared across time in first.
    pub contacts: Vec<(usize, V, V)>,
}
/// How many groups are kept together.
const CHUNK: usize = 1 << 12;

/// A cell on its way into the tree: its box, and where its seed is.
#[derive(Clone, Copy)]
struct Key {
    bounds: Bounds,
    id: u32,
}

/// Put the cells in the order of the tree: halved about the middle of the
/// longest side of the box around them, again and again.
fn split(keys: &mut [Key]) -> Option<[&mut [Key]; 2]> {
    if keys.len() <= WIDE {
        return None;
    }
    let mut bounds = Bounds::new();
    for k in keys.iter() {
        bounds.join(&k.bounds);
    }
    let d = sub(bounds.hi, bounds.lo);
    let k = (0..3).max_by(|&i, &j| d[i].total_cmp(&d[j])).unwrap();
    let center = |s: &Key| s.bounds.lo[k] + s.bounds.hi[k];
    let half = keys.len() / 2;
    keys.select_nth_unstable_by(half, |a, b| center(a).total_cmp(&center(b)));
    Some(keys.split_at_mut(half).into())
}
fn arrange(keys: &mut [Key]) {
    if let Some([a, b]) = split(keys) {
        arrange(a);
        arrange(b);
    }
}

/// What one source face or edge adds to the index. The positions it
/// refers to are its own until it is joined to the others.
#[derive(Default)]
struct Part {
    seeds: Vec<Seed>,
    bounds: Vec<Bounds>,
    steps: Vec<Step>,
    rows: Vec<Row>,
    first: Vec<(V, V, V)>,
    contacts: Vec<(usize, V, V)>,
}
impl Part {
    fn start(&mut self, first: (V, V, V)) -> usize {
        self.first.push(first);
        self.first.len() - 1
    }
}

impl Index {
    pub fn len(&self) -> usize {
        self.seeds.iter().map(Vec::len).sum()
    }
    pub fn seed(&self, id: usize) -> &Seed {
        let n = CHUNK * WIDE;
        &self.seeds[id / n][id % n]
    }
    /// The seeds whose box the ray meets and whose first Newton step
    /// stays near their cell, in the order of the tree.
    pub fn visit<'a>(&'a self, line: Line, low: f64, mut f: impl FnMut(usize, &'a Seed)) {
        let ray = Ray::new(&line, low);
        self.walk(&ray, |at, group, met| {
            let mut left = met & !group.passed(&ray);
            while left != 0 {
                let i = left.trailing_zeros() as usize;
                left &= left - 1;
                if group.row[i] == PLANAR || !group.leaves(i, &line, &self.rows) {
                    f(at + i, self.seed(at + i))
                }
            }
        })
    }
    /// What a cell is restarted from on its source, at its corners and its
    /// parts.
    pub fn starts(&self, env: &Envelope, s: &Seed) -> Option<&[Starts; 2]> {
        let first = match s.g {
            Generator::Face(_) => self.contacts.get(s.center)?.0,
            _ => s.center,
        };
        self.starts
            .get(first)?
            .get_or_init(|| Some(Box::new([env.starts(s, 2)?, env.starts(s, 4)?])))
            .as_deref()
    }
    /// Every seed whose box the line meets, to be restarted away from its
    /// centre.
    pub fn crossed(&self, line: Line) -> Vec<&Seed> {
        let mut out = Vec::new();
        self.walk(&Ray::new(&line, f64::NEG_INFINITY), |at, _, mut met| {
            while met != 0 {
                out.push(self.seed(at + met.trailing_zeros() as usize));
                met &= met - 1;
            }
        });
        out
    }
    /// The seeds whose box meets this one.
    pub fn within(&self, lo: V, hi: V) -> Vec<usize> {
        let mut out = vec![];
        self.touch(lo, hi, |id| {
            out.push(id);
            true
        });
        out
    }
    /// Whether there is one.
    pub fn meets(&self, lo: V, hi: V) -> bool {
        !self.touch(lo, hi, |_| false)
    }
    // Each seed whose box meets this one, for as long as f says to go on,
    // and whether it did to the last.
    fn touch(&self, lo: V, hi: V, mut f: impl FnMut(usize) -> bool) -> bool {
        if self.groups.is_empty() {
            return true;
        }
        let lo = lo.map(|x| (x as f32).next_down());
        let hi = hi.map(|x| (x as f32).next_up());
        let met = |b: &Boxes| {
            (0..WIDE).fold(0u32, |mask, i| {
                let on = (0..3).all(|k| b.lo[k][i] <= hi[k] && b.hi[k][i] >= lo[k]);
                mask | u32::from(on) << i
            })
        };
        let mut stack = vec![self.root];
        while let Some(id) = stack.pop() {
            let at = (id & !LEAF) as usize;
            let node = (id & LEAF == 0).then(|| &self.tree[at]);
            let mut mask = met(node.map_or_else(|| &self.groups[at / CHUNK][at % CHUNK].boxes, |n| &n.boxes));
            while mask != 0 {
                let i = mask.trailing_zeros() as usize;
                mask &= mask - 1;
                match node {
                    Some(n) => stack.push(n.child[i]),
                    None if !f(at * WIDE + i) => return false,
                    None => {}
                }
            }
        }
        true
    }
    // Hand over each group with a box the ray meets, the first of its
    // cells and which of them.
    #[inline(always)]
    fn walk<'a>(&'a self, ray: &Ray, mut f: impl FnMut(usize, &'a Group, u32)) {
        if self.groups.is_empty() {
            return;
        }
        // Each level leaves at most seven behind.
        let mut stack = [0u32; 128];
        stack[0] = self.root;
        let mut n = 1;
        while n > 0 {
            n -= 1;
            let id = stack[n];
            if id & LEAF != 0 {
                let id = (id & !LEAF) as usize;
                let group = &self.groups[id / CHUNK][id % CHUNK];
                let met = group.boxes.met(ray);
                if met != 0 {
                    f(id * WIDE, group, met)
                }
                continue;
            }
            let node = &self.tree[id as usize];
            let mut met = node.boxes.met(ray);
            // The last child first, so that the first is read next.
            while met != 0 {
                let i = met.ilog2() as usize;
                met &= !(1 << i);
                stack[n] = node.child[i];
                n += 1;
            }
        }
    }
    // A tree over consecutive groups, eight to a node at each level.
    fn rise(&mut self, mut level: Vec<(Bounds, u32)>) {
        while level.len() > 1 {
            level = level
                .chunks(WIDE)
                .map(|below| {
                    let mut all = Bounds::new();
                    let mut node = Wide {
                        boxes: Boxes::NONE,
                        child: [0; WIDE],
                    };
                    for (k, (bounds, child)) in below.iter().enumerate() {
                        all.join(bounds);
                        node.boxes.set(k, bounds);
                        node.child[k] = *child;
                    }
                    self.tree.push(node);
                    (all, self.tree.len() as u32 - 1)
                })
                .collect();
        }
        self.root = level[0].1;
    }
    // The order of the cells depends on their boxes alone. The first
    // levels are split here, the branches below them side by side.
    fn tree(&mut self, parts: Vec<Part>) -> Result<(), KernelError> {
        let n = parts.iter().map(|p| p.seeds.len()).sum::<usize>();
        if n >= LEAF as usize {
            return Err(KernelError::failed("contact search index too large"));
        }
        if n == 0 {
            return Ok(());
        }
        // Where each part's own positions start among all of them.
        let starts = |len: fn(&Part) -> usize| {
            let mut at = 0;
            let mut out = Vec::with_capacity(parts.len());
            for p in &parts {
                out.push(at);
                at += len(p);
            }
            out
        };
        let offsets = starts(|p| p.seeds.len());
        let rows = starts(|p| p.rows.len());
        let firsts = starts(|p| p.first.len());
        let mut keys = Vec::with_capacity(n);
        for (p, at) in parts.iter().zip(&offsets) {
            let boxes = p.bounds.iter().enumerate();
            keys.extend(boxes.map(|(j, &bounds)| Key {
                bounds,
                id: (at + j) as u32,
            }));
        }
        let mut branches = vec![&mut keys[..]];
        for _ in 0..6 {
            // One level at a time, its branches side by side too.
            let level = branches
                .into_iter()
                .map(|b| Mutex::new(Some(b)))
                .collect::<Vec<_>>();
            branches = par::map(&level, |b| {
                let b = b.lock().unwrap().take().unwrap();
                match split(b) {
                    // Too few to split. Set in order already.
                    None => vec![],
                    Some(halves) => halves.into(),
                }
            })
            .into_iter()
            .flatten()
            .collect();
        }
        let branches = branches.into_iter().map(Mutex::new).collect::<Vec<_>>();
        par::map(&branches, |b| arrange(&mut b.lock().unwrap()));
        drop(branches);
        let groups = keys.chunks(WIDE).enumerate().map(|(i, keys)| {
            let mut bounds = Bounds::new();
            for k in keys {
                bounds.join(&k.bounds);
            }
            (bounds, i as u32 | LEAF)
        });
        let groups = groups.collect();
        self.rise(groups);
        // Lay the cells out as the tree reads them.
        let laid = par::map(&keys.chunks(CHUNK * WIDE).collect::<Vec<_>>(), |keys| {
            let mut seeds = Vec::with_capacity(keys.len());
            let mut groups = Vec::with_capacity(keys.len().div_ceil(WIDE));
            for keys in keys.chunks(WIDE) {
                let mut group = Group::NONE;
                for (lane, k) in keys.iter().enumerate() {
                    let i = offsets.partition_point(|&o| o <= k.id as usize) - 1;
                    let j = k.id as usize - offsets[i];
                    let mut s = parts[i].seeds[j];
                    let mut step = parts[i].steps[j];
                    if s.center != usize::MAX {
                        s.center += if matches!(s.g, Generator::Face(_)) {
                            rows[i]
                        } else {
                            firsts[i]
                        };
                    }
                    if step.row < UNKNOWN {
                        step.row += rows[i] as u32;
                    }
                    seeds.push(s);
                    group.set(lane, &k.bounds, &step);
                }
                groups.push(group);
            }
            (seeds, groups)
        });
        (self.seeds, self.groups) = laid.into_iter().unzip();
        for (p, at) in parts.into_iter().zip(firsts) {
            self.rows.extend(p.rows);
            self.contacts
                .extend(p.contacts.into_iter().map(|(i, v, g)| (i + at, v, g)));
            self.first.extend(p.first);
        }
        self.starts.resize_with(self.first.len(), OnceLock::new);
        Ok(())
    }
    pub fn build(env: &Envelope, n: usize) -> Result<Self, KernelError> {
        let [a, b] = env.span;
        let poses = (0..=n)
            .map(|j| {
                let t = a + (b - a) * j as f64 / n as f64;
                env.path.at(t).map(|m| (t, m, Twist::body(m)))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let centers = env
            .poses
            .iter()
            .map(|&(_, m)| Twist::body(m))
            .collect::<Vec<_>>();
        let faces = env.tool.faces().len();
        let parts = par::indices(faces + env.edges.len(), |i| {
            let mut builder = Builder {
                poses: &poses,
                centers: &centers,
                part: Part::default(),
                env,
                size: env.size,
            };
            match i.checked_sub(faces) {
                None => builder.source_face(i),
                Some(i) => builder.source_edge(i),
            }
            builder.part
        });
        let mut index = Self::default();
        index.tree(parts)?;
        Ok(index)
    }
}
struct Builder<'a, 'tool> {
    poses: &'a [(f64, Motion, Twist)],
    // The twist at each of the envelope's saved poses.
    centers: &'a [Twist],
    part: Part,
    env: &'a Envelope<'tool>,
    size: f64,
}
impl Builder<'_, '_> {
    fn source_face(&mut self, i: usize) {
        let env = self.env;
        let f = &env.tool.faces()[i];
        let dom = &env.domains[i];
        let [u, v] = [0, 1].map(|k| {
            let mut values = vec![dom.lo[k]];
            values.extend(f.surface.breaks(k, [dom.lo[k], dom.hi[k]]));
            values.push(dom.hi[k]);
            values
        });
        for (axis, knots, other) in [(0, &u, &v), (1, &v, &u)] {
            for &t in knots.iter().skip(1).take(knots.len() - 2) {
                for pair in other.windows(2) {
                    self.knot(&f.surface, i, axis, t, pair[0], pair[1], 0);
                }
            }
        }
        for x in u.windows(2) {
            for y in v.windows(2) {
                self.face(&f.surface, i, [x[0], y[0]], [x[1], y[1]], 0)
            }
        }
    }
    fn source_edge(&mut self, i: usize) {
        let env = self.env;
        let e = env.tool.edge(env.edges[i]);
        if let EdgeCurve::Curve(c) = &e.curve {
            let mut breaks = vec![e.t[0]];
            breaks.extend(c.breaks(e.t));
            breaks.push(e.t[1]);
            for w in breaks.windows(2) {
                self.edge(env, c, i, w[0], w[1], 0)
            }
        }
    }
    fn push(&mut self, seed: Seed, bounds: Bounds, step: Step) {
        self.part.seeds.push(seed);
        self.part.bounds.push(bounds);
        self.part.steps.push(step);
    }
    // The step of a cell without a contact equation: an endpoint patch,
    // whose columns are its tangents, or a swept curve, whose second is
    // the velocity.
    fn planar(&self, m: Motion, p: V, a: V, b: V, size: [f64; 2]) -> Step {
        Step {
            point: m.point(p),
            a: scale(m.vector(a), size[0]),
            b: scale(m.vector(b), size[1]),
            row: PLANAR,
        }
    }
    fn swept(&self, slab: usize, p: V, a: V, size: f64) -> Step {
        let m = self.env.poses[slab].1;
        let dt = self.poses[slab + 1].0 - self.poses[slab].0;
        self.planar(m, p, a, self.centers[slab].velocity(p), [size, dt])
    }
    fn face(&mut self, s: &Surface, i: usize, l: Uv, h: Uv, depth: usize) {
        if l[0] >= h[0] || l[1] >= h[1] {
            return;
        }
        let mid = [0, 1].map(|k| 0.5 * (l[k] + h[k]));
        let sample = |uv| {
            let (p, u, v) = s.d1(uv);
            (p, normalised(cross(u, v)).unwrap_or([0.; 3]))
        };
        let samples = [l, [h[0], l[1]], [l[0], h[1]], h, mid].map(sample);
        let length = |a: usize, b: usize| {
            norm(sub(samples[a].0, samples[b].0)) * 15. / self.size
                + norm(sub(samples[a].1, samples[b].1)) * 3.
        };
        let width = [0, 1].map(|k| {
            let mut a = mid;
            let mut b = mid;
            a[k] = l[k];
            b[k] = h[k];
            let score = |s: (V, V)| {
                norm(sub(s.0, samples[4].0)) * 15. / self.size + norm(sub(s.1, samples[4].1)) * 3.
            };
            (score(sample(a)) + score(sample(b)))
                .max(length(0, 1 << k))
                .max(length(3, 3 ^ (1 << k)))
        });
        let k = usize::from(width[1] > width[0]);
        if depth < 15 && (width[k] > 1. || (0..4).any(|j| length(j, 4) > 1.5)) {
            let mut a = h;
            a[k] = mid[k];
            let mut b = l;
            b[k] = mid[k];
            self.face(s, i, l, a, depth + 1);
            self.face(s, i, b, h, depth + 1);
            return;
        }
        let first = s.d1(mid);
        let center = self.part.start(first);
        let size = [h[0] - l[0], h[1] - l[1]];
        for end in [false, true] {
            let (t, m, _) = self.poses[if end { self.poses.len() - 1 } else { 0 }];
            let mut bounds = Bounds::new();
            for (p, _) in samples {
                bounds.add(m.point(p))
            }
            bounds.grow(self.size * 0.002);
            let step = self.planar(m, first.0, first.1, first.2, size);
            self.push(
                Seed {
                    center,
                    g: if end {
                        Generator::End(i)
                    } else {
                        Generator::Start(i)
                    },
                    lo: [l[0], l[1], t],
                    hi: [h[0], h[1], t],
                },
                bounds,
                step,
            );
        }
        // A rational second-order evaluator may round differently
        // from d1. Keep its own first three entries for face solves.
        let midpoint = solve::derivatives(s, mid).map(|jet| {
            let [p, a, b, ..] = jet;
            let i = self.part.start((p, a, b));
            (i, jet)
        });
        // Each pose bounds the slab on either side of it.
        let stations = self
            .poses
            .iter()
            .map(|(_, m, tw)| {
                let (mut pos, mut neg) = (false, false);
                let mut bounds = Bounds::new();
                for (p, n) in samples {
                    let g = dot(n, tw.velocity(p));
                    pos |= g >= 0.;
                    neg |= g <= 0.;
                    bounds.add(m.point(p));
                }
                (pos, neg, bounds)
            })
            .collect::<Vec<_>>();
        for (slab, w) in self.poses.windows(2).enumerate() {
            let [(p0, n0, bounds), (p1, n1, other)] = [&stations[slab], &stations[slab + 1]];
            if (*p0 || *p1) && (*n0 || *n1) {
                let mut bounds = *bounds;
                bounds.join(other);
                bounds.grow(self.size * 0.002);
                // The contact row does not depend on the probing line.
                // Reuse it only at the exact center of this space-time cell.
                let (t, m) = self.env.poses[slab];
                let mut step = Step {
                    point: [0.; 3],
                    a: [0.; 3],
                    b: [0.; 3],
                    row: UNKNOWN,
                };
                let mut center = usize::MAX;
                if let Some((spatial, jet)) = midpoint {
                    if let Some((p, a, b, vel, grad)) = self.env.contact_at(jet, t, m) {
                        center = self.part.contacts.len();
                        self.part.contacts.push((spatial, vel, grad));
                        let size = [size[0], size[1], w[1].0 - w[0].0];
                        let scaled = std::array::from_fn(|k| grad[k] * size[k]);
                        let value = dot(cross(a, b), vel);
                        let unit = sum(scaled);
                        let row = Row {
                            velocity: single(scale(m.vector(vel), size[2])),
                            gradient: single(scaled.map(|x| x / unit)),
                            value: (value / unit) as f32,
                        };
                        step = self.planar(m, p, a, b, [size[0], size[1]]);
                        step.row = if row.value.is_finite() && unit.is_normal() {
                            self.part.rows.len() as u32
                        } else {
                            UNKNOWN
                        };
                        self.part.rows.push(row);
                    }
                }
                self.push(
                    Seed {
                        center,
                        g: Generator::Face(i),
                        lo: [l[0], l[1], w[0].0],
                        hi: [h[0], h[1], w[1].0],
                    },
                    bounds,
                    step,
                );
            }
        }
    }

    // A repeated knot can carry a crease inside a single source face.
    fn knot(&mut self, s: &Surface, i: usize, k: usize, t: f64, l: f64, h: f64, depth: usize) {
        if l >= h {
            return;
        }
        let mid = 0.5 * (l + h);
        let points = [l, mid, h].map(|u| {
            let at = |x| if k == 0 { [x, u] } else { [u, x] };
            let a = s.normal(at(t.next_down())).unwrap_or([0.; 3]);
            let b = s.normal(at(t.next_up())).unwrap_or([0.; 3]);
            (s.point(at(t)), a, b)
        });
        if points.iter().all(|&(_, a, b)| norm(sub(a, b)) < 1e-9) {
            return;
        }
        if depth < 10
            && (norm(sub(points[0].0, points[2].0)) > self.size / 20.
                || norm(sub(points[0].1, points[2].1)) > 0.2)
        {
            self.knot(s, i, k, t, l, mid, depth + 1);
            self.knot(s, i, k, t, mid, h, depth + 1);
            return;
        }
        // The fixed knot leaves one free source parameter, as on an edge.
        let at = |u| s.d1(if k == 0 { [t, u] } else { [u, t] });
        let first = at(mid);
        let center = self.part.start(first);
        for (slab, w) in self.poses.windows(2).enumerate() {
            let mut bounds = Bounds::new();
            for &(_, m, _) in w {
                for (p, _, _) in points {
                    bounds.add(m.point(p))
                }
            }
            bounds.grow(self.size * 0.003);
            let step = self.swept(slab, first.0, if k == 0 { first.2 } else { first.1 }, h - l);
            self.push(
                Seed {
                    center,
                    g: Generator::Knot(i, k, t.to_bits()),
                    lo: [l, 0., w[0].0],
                    hi: [h, 0., w[1].0],
                },
                bounds,
                step,
            );
        }
    }

    fn edge(
        &mut self,
        env: &Envelope,
        c: &crate::geom::Curve,
        i: usize,
        l: f64,
        h: f64,
        depth: usize,
    ) {
        if l >= h {
            return;
        }
        let mid = 0.5 * (l + h);
        let q = [l, mid, h].map(|u| c.d1(u));
        if depth < 8
            && (norm(sub(q[0].0, q[2].0)) > self.size / 18.
                || norm(sub(unit(q[0].1), unit(q[1].1))) > 0.18
                || norm(sub(unit(q[2].1), unit(q[1].1))) > 0.18)
        {
            self.edge(env, c, i, l, mid, depth + 1);
            self.edge(env, c, i, mid, h, depth + 1);
            return;
        }
        let ns = [l, mid, h].map(|u| {
            let id = env.edges[i];
            let mut ns = [[0.; 3]; 2];
            for side in env.tool.edge_uses(id) {
                let f = env.tool.face(side.face);
                let co = &f.loops[side.lp][side.at];
                let uv = co
                    .pcurve
                    .at(u, env.tool.edge(id), &f.surface, env.tool.vertices());
                ns[usize::from(co.reversed)] = scale(
                    f.surface.normal(uv).unwrap_or([0.; 3]),
                    if f.reversed { -1. } else { 1. },
                );
            }
            ns
        });
        let center = self.part.start((q[1].0, q[1].1, [0.; 3]));
        let stations = self
            .poses
            .iter()
            .map(|(_, m, tw)| {
                let (mut pos, mut neg) = (false, false);
                let mut bounds = Bounds::new();
                for k in 0..3 {
                    let vel = tw.velocity(q[k].0);
                    for normal in ns[k] {
                        let g = dot(normal, vel);
                        pos |= g > 0.;
                        neg |= g <= 0.;
                    }
                    bounds.add(m.point(q[k].0));
                }
                (pos, neg, bounds)
            })
            .collect::<Vec<_>>();
        for (slab, w) in self.poses.windows(2).enumerate() {
            let [(p0, n0, bounds), (p1, n1, other)] = [&stations[slab], &stations[slab + 1]];
            if (*p0 || *p1) && (*n0 || *n1) {
                let mut bounds = *bounds;
                bounds.join(other);
                bounds.grow(self.size * 0.001);
                let step = self.swept(slab, q[1].0, q[1].1, h - l);
                self.push(
                    Seed {
                        center,
                        g: Generator::Edge(i),
                        lo: [l, 0., w[0].0],
                        hi: [h, 0., w[1].0],
                    },
                    bounds,
                    step,
                );
            }
        }
    }
}

impl Seed {
    // Local continuation uses the source domain, independent of the
    // subdivision that was used to find the original root.
    pub(super) fn local(env: &Envelope, g: Generator) -> Option<Self> {
        use Generator::*;
        let [mut a, mut b] = env.span;
        let (l, h) = match g {
            Edge(i) => {
                let [l, h] = env.tool.edge(*env.edges.get(i)?).t;
                ([l, 0.], [h, 0.])
            }
            Knot(i, k, _) if k < 2 => {
                let d = env.domains.get(i)?;
                ([d.lo[1 - k], 0.], [d.hi[1 - k], 0.])
            }
            Start(i) | End(i) | Face(i) => {
                if matches!(g, Start(_)) {
                    b = a
                }
                if matches!(g, End(_)) {
                    a = b
                }
                let d = env.domains.get(i)?;
                (d.lo, d.hi)
            }
            _ => return None,
        };
        Some(Self {
            g,
            center: usize::MAX,
            lo: [l[0], l[1], a],
            hi: [h[0], h[1], b],
        })
    }
}

impl Seed {
    pub(super) fn at(g: Generator, domain: [[f64; 2]; 3]) -> Self {
        Self {
            g,
            lo: domain.map(|x| x[0]),
            hi: domain.map(|x| x[1]),
            center: usize::MAX,
        }
    }
}
