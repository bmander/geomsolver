//! **A set that is a surface, meshed from a point on it** (§6.21, #106): the piece the point stands
//! on, followed across a lattice of cells.
//!
//! Each corner of a cell is on one side of the set or the other.  Where a body is one statement of
//! its point, the statement's own sign says which; where it makes geometry of its own, or states
//! more, the corner is put on the set by Newton's least steps and read against the set's normal
//! there.  A cell whose corners differ is one the set passes through: it is cut into tetrahedra,
//! each cut where the sides change, and every corner of the mesh is then put on the set itself.
//! Cells are followed from the point's own, through the faces the set crosses, so what is meshed is
//! the point's piece and no other.
//!
//! **The contract** (#106), beside the curve's (`set_trace`):
//!
//! - *Held*: every corner satisfies the body's statements to `HELD` and its bounds.
//! - *How far*: a surface that closes or ends near the drawing, whole; any other within the drawing's
//!   reach of the point, as an open curve is cut.  A bound of the body ends it where the bound does.
//!   Both edges are found on the set, not at a cell's.
//! - *Which way it faces*: what the first statement measures grows along its normal.
//! - *Where it cannot be followed*: a triangle whose corners face too far apart (`BENT`), or one of
//!   them away from it, is left out, and its cell kept (`Sheet::lost`): the set comes to a point
//!   there, crosses itself or turns too sharply.  A mesh that loses more than `LOST` is made again, finer.

use super::*;
use std::collections::{BTreeSet, VecDeque};

/// A cell's edge as a fraction of the drawing's size: of a set of one statement, and of one whose
/// every corner is a system solved; one for only looking how far the set goes; and how many times it
/// may be halved for a set smaller than that.
const CELL: [f64; 2] = [1.0 / 8.0, 1.0 / 5.0];
const LOOK: f64 = 1.0 / 3.0;
const FINER: usize = 5;

/// The share of cells left out over which the mesh is made again with cells half as large: of a set
/// of one statement, and of one whose every corner is a system solved.
const LOST: [f64; 2] = [0.01, 0.1];

/// The least cosine between the normals at a triangle's corners.
const BENT: f64 = 0.2;

/// How near a bound an edge of the mesh is brought, as a fraction of a cell, and in how many tries.
const ENDED: f64 = 1e-4;
const TRIES: usize = 12;

/// The most cells one mesh follows.
const CELLS: usize = 40_000;

/// The piece of a surface a point stands on, as triangles in space.
#[derive(Clone, Debug, PartialEq)]
pub struct Sheet {
    pub pts: Vec<P3>,
    pub normals: Vec<P3>,
    /// Counter-clockwise seen from where the normals point.
    pub tris: Vec<[u32; 3]>,
    /// Whether a bound of the body ends it somewhere, and whether it runs on past the drawing.
    pub bound: bool,
    pub past: bool,
    /// Where it was left out.
    pub lost: Vec<P3>,
    /// The cells' edge.
    cell: f64,
}

impl Sheet {
    /// Whether it has no edge: nothing stopped it, cut it or was left out of it.
    pub fn closed(&self) -> bool {
        !self.bound && !self.past && self.lost.is_empty()
    }

    /// Whether `p`, a place on the set, is on this piece of it.
    pub fn passes(&self, p: P3) -> bool {
        self.pts.iter().any(|&q| distance(p, q) <= 1.5 * self.cell)
    }
}

type Corner = [i32; 3];

/// A corner of the lattice: how far the set is from it, on which side, the unknowns read there, and
/// the set's normal.
type Side = Option<(f64, Vec<f64>, P3)>;

struct Mesher<'l, 's> {
    l: &'l Local<'s>,
    h: f64,
    /// Where the point stands, and whether the body is one statement of it alone.
    from: P3,
    reach: f64,
    plain: bool,
    sides: BTreeMap<Corner, Side>,
    /// Each edge the set crosses, its place among `states`.
    cuts: BTreeMap<(Corner, Corner), Option<usize>>,
    /// Each edge of the mesh that leaves the set's bounds, where it does.
    ends: BTreeMap<(usize, usize), usize>,
    states: Vec<Vec<f64>>,
    pts: Vec<P3>,
    normals: Vec<P3>,
    kept: Vec<Kept>,
    sheet: (Vec<[u32; 3]>, bool, bool, Vec<P3>),
}

/// What of the set a place of the mesh is.
#[derive(Clone, Copy, PartialEq)]
enum Kept {
    In,
    Beyond(Stop),
}

/// The set beside a place on it: its normal, the two ways the unknowns go along it, and the way the
/// point goes with each.
struct Flat {
    normal: P3,
    ways: [Vec<f64>; 2],
    point: [P3; 2],
}

impl Flat {
    /// `z` with its point moved by `d`, along the set.
    fn along(&self, z: &[f64], d: P3) -> Vec<f64> {
        let [a, b] = self.point;
        let across = crate::space::cross(a, b);
        let area = dot3(across, across);
        let by = [
            dot3(crate::space::cross(d, b), across) / area,
            dot3(crate::space::cross(a, d), across) / area,
        ];
        z.iter().zip(&self.ways[0]).zip(&self.ways[1])
            .map(|((z, a), b)| z + by[0] * a + by[1] * b).collect()
    }
}

/// The set beside `z`, its normal on the side `toward` is — or, asked first, the side that keeps the
/// statements in the order written right-handed, which for one statement is the way it grows.
/// `None` where it does not go two ways.
fn flat(l: &Local, z: &[f64], toward: Option<P3>) -> Option<Flat> {
    let (_, j) = l.read(z);
    let n = l.n();
    let s = svd(&j, false);
    let rank = s.s.iter().filter(|&&x| x > SINGULAR).count();
    if !s.converged || rank + 2 != n {
        return None;
    }
    let ways = [s.vt.row(n - 2).to_vec(), s.vt.row(n - 1).to_vec()];
    let point = [0, 1]
        .map(|k| (0..3).fold([0.0; 3], |w, i| add(w, scale(l.axes[i], ways[k][i]))));
    let way = crate::space::cross(point[0], point[1]);
    if crate::space::norm(way) <= SINGULAR {
        return None;
    }
    let back = match toward {
        Some(t) => dot3(way, t) < 0.0,
        None => turned(n, [independent(&j, n - 2), ways.to_vec()].concat().concat()),
    };
    let normal = crate::space::normalised(if back { scale(way, -1.0) } else { way })?;
    Some(Flat { normal, ways, point })
}

/// The normal alone, which one statement of the point says at once.
fn normal(l: &Local, z: &[f64], toward: Option<P3>) -> Option<P3> {
    if l.n() != 3 {
        return flat(l, z, toward).map(|f| f.normal);
    }
    let (_, j) = l.read(z);
    if j.rows != 1 {
        return flat(l, z, toward).map(|f| f.normal);
    }
    crate::space::normalised([j.data[0], j.data[1], j.data[2]])
        .filter(|_| norm(&j.data) > SINGULAR)
}

impl Mesher<'_, '_> {
    fn corner(&self, c: Corner) -> P3 {
        // off any place a person writes, where a plane of the lattice would lie in one of the
        // drawing's
        [0.371, 0.413, 0.447].iter().zip(c).enumerate()
            .fold([0.0; 3], |mut w, (k, (o, i))| { w[k] = (i as f64 + o) * self.h; w })
    }

    /// `z` with the point at `w`.
    fn at(&self, z: &[f64], w: P3) -> Vec<f64> {
        let mut z = z.to_vec();
        let d = sub(w, self.l.o);
        z.iter_mut().zip(&self.l.axes).for_each(|(x, a)| *x = dot3(d, *a));
        z
    }

    /// Which side of the set the corner `c` is, read from what the body makes at `near`.
    fn side(&mut self, c: Corner, near: &(Vec<f64>, P3)) -> Side {
        if let Some(s) = self.sides.get(&c) {
            return s.clone();
        }
        let w = self.corner(c);
        let side = if self.plain {
            let z = self.at(&near.0, w);
            let (r, j) = self.l.read(&z);
            Some((r[0] / norm(&j.data).max(1e-12), z, near.1)).filter(|s| s.0.is_finite())
        } else {
            self.square(w, near)
        };
        self.sides.insert(c, side.clone());
        side
    }

    /// The same by the place on the set that `w` stands square off, walked to along the set from
    /// `near`: what the body makes goes with the point.
    fn square(&self, w: P3, near: &(Vec<f64>, P3)) -> Side {
        let mut z = near.0.clone();
        for _ in 0..8 {
            let (p, on) = (self.l.world(&z), flat(self.l, &z, Some(near.1))?);
            let d = sub(w, p);
            let off = dot3(d, on.normal);
            let aside = sub(d, scale(on.normal, off));
            let far = crate::space::norm(aside);
            if far <= 0.2 * self.h {
                return (off.abs() <= 3.0 * self.h).then_some((off, z, on.normal));
            }
            z = self.l.onto(&on.along(&z, scale(aside, (1.5 * self.h / far).min(1.0))))?;
        }
        None
    }

    /// Where the set crosses the edge from `a` to `b`, on the set.
    fn cut(&mut self, a: Corner, b: Corner) -> Option<usize> {
        let key = if a < b { (a, b) } else { (b, a) };
        if let Some(&at) = self.cuts.get(&key) {
            return at;
        }
        let at = self.crossed(key.0, key.1);
        self.cuts.insert(key, at);
        at
    }

    fn crossed(&mut self, a: Corner, b: Corner) -> Option<usize> {
        let (sa, za, na) = self.sides.get(&a)?.as_ref()?;
        let (sb, zb, _) = self.sides.get(&b)?.as_ref()?;
        let t = sa / (sa - sb);
        let (wa, wb) = (self.corner(a), self.corner(b));
        let w = add(wa, scale(sub(wb, wa), t));
        // what is read at a corner of one statement is the corner, and of more its foot on the set
        let from = between(za, zb, t);
        let z = self.l.onto(&from)?;
        if distance(self.l.world(&z), w) > 0.75 * self.h {
            return None;
        }
        let n = *na;
        self.place(z, n)
    }

    /// A place on the set, made a corner of the mesh.
    fn place(&mut self, z: Vec<f64>, toward: P3) -> Option<usize> {
        let n = normal(self.l, &z, Some(toward).filter(|_| !self.plain))?;
        let w = self.l.world(&z);
        self.kept.push(if !self.l.inside(&z) {
            Kept::Beyond(Stop::Bound)
        } else if distance(w, self.from) > self.reach {
            Kept::Beyond(Stop::Past)
        } else {
            Kept::In
        });
        self.pts.push(w);
        self.normals.push(n);
        self.states.push(z);
        Some(self.pts.len() - 1)
    }

    /// The last place kept from corner `a` of the mesh toward `b`, which is not.
    fn end(&mut self, a: usize, b: usize) -> Option<usize> {
        if let Some(&at) = self.ends.get(&(a, b)) {
            return Some(at);
        }
        let (l, from, reach) = (self.l, self.from, self.reach);
        let left = |z: &[f64]| reach - distance(l.world(z), from);
        let (za, zb) = (&self.states[a], &self.states[b]);
        // the distance left runs nearly straight along an edge; a bound the set lies on all along is
        // no distance at all, so where one ends it the stretch is halved
        let past = self.kept[b] == Kept::Beyond(Stop::Past);
        let (mut z, mut lo, mut hi) = (za.clone(), (0.0, left(za)), (1.0, left(zb)));
        for _ in 0..TRIES {
            if (past && lo.1 <= ENDED * self.h) || hi.0 - lo.0 <= ENDED {
                break;
            }
            let t = if past { (lo.1 / (lo.1 - hi.1)).clamp(0.05, 0.95) } else { 0.5 };
            let t = lo.0 + (hi.0 - lo.0) * t;
            match l.onto(&between(za, zb, t)) {
                Some(to) if l.inside(&to) && left(&to) >= 0.0 => (lo, z) = ((t, left(&to)), to),
                Some(to) if past && left(&to) < 0.0 => hi = (t, left(&to)),
                _ => hi.0 = t,
            }
        }
        let at = self.place(z, self.normals[a])?;
        self.kept[at] = Kept::In;
        self.ends.insert((a, b), at);
        Some(at)
    }

    /// The triangle of three places on the set, cut to what is kept of it; `false` where its corners
    /// face too far apart for one to be drawn between them.
    fn triangle(&mut self, t: [usize; 3]) -> bool {
        let n = t.map(|i| self.normals[i]);
        if (0..3).any(|k| dot3(n[k], n[(k + 1) % 3]) < BENT) {
            return false;
        }
        let mut poly: Vec<usize> = Vec::new();
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if self.kept[a] == Kept::In {
                poly.push(a);
            }
            let ends = match (self.kept[a], self.kept[b]) {
                (Kept::In, Kept::Beyond(s)) => Some((a, b, s)),
                (Kept::Beyond(s), Kept::In) => Some((b, a, s)),
                _ => None,
            };
            if let Some((a, b, stop)) = ends {
                match stop {
                    Stop::Bound => self.sheet.1 = true,
                    Stop::Past => self.sheet.2 = true,
                }
                let Some(at) = self.end(a, b) else { return false };
                poly.push(at);
            }
        }
        let faces = add(add(n[0], n[1]), n[2]);
        for k in 1..poly.len().saturating_sub(1) {
            let (a, b, c) = (poly[0], poly[k], poly[k + 1]);
            let (pa, pb, pc) = (self.pts[a], self.pts[b], self.pts[c]);
            let face = crate::space::cross(sub(pb, pa), sub(pc, pa));
            if crate::space::norm(face) <= 1e-12 * self.h * self.h {
                continue;
            }
            let back = dot3(face, faces) < 0.0;
            // what lies across a point of the set faces away from some corner of it
            if [a, b, c].iter().any(|&i| (dot3(face, self.normals[i]) < 0.0) != back) {
                return false;
            }
            let (b, c) = if back { (c, b) } else { (b, c) };
            self.sheet.0.push([a as u32, b as u32, c as u32]);
        }
        true
    }

    /// The set in the cell at `c`; whether any of it kept is there, and whether some was left out.
    fn cell(&mut self, c: Corner, near: &(Vec<f64>, P3)) -> (bool, bool) {
        let corners: Vec<Corner> =
            (0..8).map(|b| [c[0] + (b & 1), c[1] + (b >> 1 & 1), c[2] + (b >> 2)]).collect();
        let sides: Vec<Option<f64>> =
            corners.iter().map(|&k| self.side(k, near).map(|s| s.0)).collect();
        let (mut met, mut lost) = (false, false);
        for [a, b] in [[0, 1], [0, 2], [1, 0], [1, 2], [2, 0], [2, 1]] {
            let ends = [0, 1 << a, 1 << a | 1 << b, 7];
            let Some(s) = ends.iter().map(|&e| sides[e]).collect::<Option<Vec<f64>>>() else {
                lost = true;
                continue;
            };
            let (out, inn): (Vec<usize>, Vec<usize>) = (0..4).partition(|&k| s[k] >= 0.0);
            if out.is_empty() || inn.is_empty() {
                continue;
            }
            let mut cut = |i: usize, o: usize| self.cut(corners[ends[i]], corners[ends[o]]);
            // one corner apart from three is a triangle, two from two a quadrilateral
            let ring: Vec<Option<usize>> = match (&out[..], &inn[..]) {
                ([o], [i, j, k]) | ([i, j, k], [o]) => vec![cut(*o, *i), cut(*o, *j), cut(*o, *k)],
                ([o, p], [i, j]) => vec![cut(*o, *i), cut(*o, *j), cut(*p, *j), cut(*p, *i)],
                _ => unreachable!("four corners on two sides"),
            };
            let Some(ring) = ring.iter().copied().collect::<Option<Vec<usize>>>() else {
                lost |= ring.iter().any(|r| r.is_some());
                continue;
            };
            met |= ring.iter().any(|&i| self.kept[i] == Kept::In);
            for k in 1..ring.len() - 1 {
                lost |= !self.triangle([ring[0], ring[k], ring[k + 1]]);
            }
        }
        (met, lost)
    }

    /// Follow the set from the cell its point is in: how many cells it is in, and in how many some
    /// of it was left out.
    fn follow(&mut self, z0: &(Vec<f64>, P3)) -> (usize, usize) {
        let (h, from) = (self.h, self.from);
        let o = self.corner([0; 3]);
        let first: Corner = std::array::from_fn(|k| ((from[k] - o[k]) / h).floor() as i32);
        let mut seen = BTreeSet::from([first]);
        let mut next = VecDeque::from([(first, z0.clone())]);
        let (mut met, mut lost) = (0, 0);
        while let Some((c, near)) = next.pop_front() {
            let (is, short) = self.cell(c, &near);
            if short && (is || c == first) {
                lost += 1;
                self.sheet.3.push(add(self.corner(c), [0.5 * h; 3]));
            }
            met += usize::from(is);
            if !is || seen.len() > CELLS {
                continue;
            }
            for axis in 0..3 {
                for up in [0, 1] {
                    let mut to = c;
                    to[axis] += 2 * up - 1;
                    let face: Vec<Corner> = (0..4).map(|b| {
                        let mut k = c;
                        k[axis] += up;
                        k[(axis + 1) % 3] += b & 1;
                        k[(axis + 2) % 3] += b >> 1;
                        k
                    }).collect();
                    let read: Vec<&(f64, Vec<f64>, P3)> =
                        face.iter().filter_map(|k| self.sides.get(k)?.as_ref()).collect();
                    let sides = read.iter().filter(|s| s.0 >= 0.0).count();
                    if sides == 0 || sides == read.len() || !seen.insert(to) {
                        continue;
                    }
                    let near = (read[0].1.clone(), read[0].2);
                    next.push_back((to, near));
                }
            }
        }
        (met, lost)
    }
}

/// The surface the use `u` puts its point on.
fn mesh(sk: &Sketch, u: &SetUse) -> Result<Sheet, Why> {
    let l = Local::new(sk, u)?;
    if l.axes.len() != 3 || l.rows.is_empty() {
        return Err(Why::Surface);
    }
    let z0 = l.onto(&l.home()).ok_or(Why::Broken)?;
    let from = l.world(&z0);
    let Some(n) = normal(&l, &z0, None) else { return Err(Why::Crossing(from)) };
    let start = (z0, n);
    let plain = l.n() == 3 && l.read(&start.0).0.len() == 1;
    let costly = usize::from(!plain);
    let on = |h: f64, reach: f64| {
        let mut m = Mesher {
            l: &l, h, from, reach, plain, sides: BTreeMap::new(), cuts: BTreeMap::new(),
            ends: BTreeMap::new(), states: Vec::new(), pts: Vec::new(), normals: Vec::new(),
            kept: Vec::new(), sheet: (Vec::new(), false, false, Vec::new()),
        };
        let (met, lost) = m.follow(&start);
        (m, met == 0 || lost as f64 > LOST[costly] * met as f64)
    };
    // one that closes or ends within `FAR` is drawn whole, in cells its own size asks for
    let (whole, _) = on(LOOK * l.size, FAR * l.size);
    let shut = !whole.sheet.0.is_empty() && !whole.sheet.2;
    let across = |k: usize| {
        let on = whole.pts.iter().map(|p| p[k]);
        on.clone().fold(f64::NEG_INFINITY, f64::max) - on.fold(f64::INFINITY, f64::min)
    };
    let (mut h, reach) = match shut {
        true => (0.5 * CELL[costly] * (0..3).map(across).fold(0.0, f64::max), FAR * l.size),
        false => (CELL[costly] * l.size, REACH * l.size),
    };
    for finer in 0..=FINER {
        let (m, short) = on(h, reach);
        if short && finer < FINER && m.sides.len() < CELLS / 4 {
            h *= 0.5;
            continue;
        }
        if m.sheet.0.is_empty() {
            break;
        }
        return Ok(m.done());
    }
    Err(Why::Crossing(from))
}

impl Mesher<'_, '_> {
    /// The mesh, of the corners its triangles are of.
    fn done(self) -> Sheet {
        let (mut tris, bound, past, lost) = self.sheet;
        let mut to: Vec<Option<u32>> = vec![None; self.pts.len()];
        let (mut pts, mut normals) = (Vec::new(), Vec::new());
        for i in tris.iter_mut().flatten() {
            let k = *i as usize;
            *i = *to[k].get_or_insert_with(|| {
                pts.push(self.pts[k]);
                normals.push(self.normals[k]);
                pts.len() as u32 - 1
            });
        }
        Sheet { pts, normals, tris, bound, past, lost, cell: self.h }
    }
}

/// **The surface the use `i` puts its point on, meshed from that point** (#106) — remembered against
/// what it reads, as `traced` is.
pub fn meshed(sk: &Sketch, i: usize) -> Rc<Result<Sheet, Why>> {
    let u = &sk.set_uses[i];
    let k = key(sk, u);
    if let Some((was, sheet)) = sk.caches.set_sheets.borrow().get(&i) {
        if *was == k {
            return sheet.clone();
        }
    }
    let sheet = Rc::new(mesh(sk, u));
    sk.caches.set_sheets.borrow_mut().insert(i, (k, sheet.clone()));
    sheet
}

/// **The surfaces a drawing shows** (#106), by use: each once, however many points stand on it.
pub fn sheets(sk: &Sketch) -> Vec<(usize, Rc<Result<Sheet, Why>>)> {
    let mut out: Vec<(usize, Rc<Result<Sheet, Why>>)> = Vec::new();
    for (i, piece) in pieces(sk) {
        let u = &sk.set_uses[i];
        if !matches!(piece.as_ref(), Err(Why::Surface)) || sk.points[u.point as usize].z.is_none() {
            continue;
        }
        let at = sk.world_point(u.point as usize);
        let same = |(k, sheet): &(usize, Rc<Result<Sheet, Why>>)| {
            sk.set_uses[*k].set == u.set && sheet.as_ref().as_ref().is_ok_and(|s| s.passes(at))
        };
        if !out.iter().any(same) {
            out.push((i, meshed(sk, i)));
        }
    }
    out
}

/// **Another piece of the surface**, where one is found, as `elsewhere` finds a curve's.
pub fn beyond(sk: &Sketch, i: usize, sheet: &Sheet) -> Option<P3> {
    let l = Local::new(sk, &sk.set_uses[i]).ok()?;
    let near_lost = |w: P3| sheet.lost.iter().any(|&p| distance(p, w) <= 3.0 * sheet.cell);
    about(&l, &|w| sheet.passes(w) || near_lost(w))
}
