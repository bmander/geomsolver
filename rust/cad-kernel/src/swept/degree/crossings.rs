//! Where two sheets of the sweep cross, sought in space.
//!
//! A box of space is done with when the source holds all of it at one pose,
//! when no two sheets cross in it, or when it is as small as boxes get. Any
//! other is halved each way. What is not covered is therefore looked into
//! however thin it is and wherever it lies, and no choice of lines or of
//! where they start can step over it.
//!
//! The index has every sheet in cells small enough to be read as flat. Two
//! are paired by those flat pieces, each grown a little past its cell. Where
//! a pair crosses in one of the last boxes, the crossing is cut where other
//! sheets pass through it, because it can only go in or out of sight there,
//! and each part gives one start, solved on the original equations. Whether
//! it is exposed is asked of it like of any other station.
use super::*;
use index::Seed;
use Generator::*;

/// Boxes the search is shared out in, along the size of the source.
const TILES: f64 = 40.;
/// How often such a box is halved at most.
const DEPTH: usize = 3;
/// Sheets a box may have before it is halved without pairing them.
const MANY: usize = 32;
/// How far a flat piece goes on past its cell, of the cell.
const OVER: f64 = 0.1;

/// The flat image of a cell: a convex polygon, the corners in order.
struct Piece {
    id: usize,
    corners: Vec<V>,
    normal: V,
    lo: V,
    hi: V,
}

impl Piece {
    fn new(id: usize, corners: Vec<V>) -> Self {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in &corners {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let fan = corners.windows(2).map(|w| cross(sub(w[0], corners[0]), sub(w[1], corners[0])));
        let normal = fan.fold([0.; 3], add);
        Self { id, corners, normal, lo, hi }
    }

    fn height(&self, p: V) -> f64 {
        dot(self.normal, sub(p, self.corners[0]))
    }

    fn sides(&self) -> impl Iterator<Item = [V; 2]> + '_ {
        let n = self.corners.len();
        (0..n).map(move |i| [self.corners[i], self.corners[(i + 1) % n]])
    }

    /// Whether the piece comes into a cube about c of half its side.
    fn enters(&self, c: V, half: f64) -> bool {
        (0..3).all(|k| self.lo[k] <= c[k] + half && self.hi[k] >= c[k] - half)
            && self.height(c).abs() <= half * self.normal.iter().map(|x| x.abs()).sum::<f64>()
    }

    /// The segment two pieces have in common where they cross.
    fn crossing(&self, other: &Self) -> Option<[V; 2]> {
        if (0..3).any(|k| self.lo[k] > other.hi[k] || other.lo[k] > self.hi[k]) {
            return None;
        }
        // Where the outline of one goes through the plane of the other. Both
        // pairs of points are on the line of the two planes.
        let through = |a: &Self, b: &Self, d: V| {
            let mut ends: Option<[V; 2]> = None;
            for [p, q] in b.sides() {
                let (f, g) = (a.height(p), a.height(q));
                if (f > 0.) != (g > 0.) {
                    let x = add(p, scale(sub(q, p), f / (f - g)));
                    let e = ends.get_or_insert([x, x]);
                    if dot(x, d) < dot(e[0], d) {
                        e[0] = x;
                    }
                    if dot(x, d) > dot(e[1], d) {
                        e[1] = x;
                    }
                }
            }
            ends
        };
        let d = cross(self.normal, other.normal);
        let ([a, b], [p, q]) = (through(self, other, d)?, through(other, self, d)?);
        let first = if dot(a, d) > dot(p, d) { a } else { p };
        let last = if dot(b, d) < dot(q, d) { b } else { q };
        (dot(first, d) < dot(last, d)).then_some([first, last])
    }

    /// Where along a segment it goes through the piece.
    fn pierced(&self, [a, b]: [V; 2]) -> Option<f64> {
        let (f, g) = (self.height(a), self.height(b));
        if (f > 0.) == (g > 0.) {
            return None;
        }
        let at = f / (f - g);
        let x = add(a, scale(sub(b, a), at));
        let inside = |[p, q]: [V; 2]| dot(cross(self.normal, sub(q, p)), sub(x, p)) >= 0.;
        self.sides().all(inside).then_some(at)
    }
}

/// What a cube about c of half its side has of a segment.
fn within([a, b]: [V; 2], c: V, half: f64) -> Option<[V; 2]> {
    let d = sub(b, a);
    let (mut from, mut to) = (0f64, 1f64);
    for k in 0..3 {
        if d[k] == 0. {
            if (a[k] - c[k]).abs() > half {
                return None;
            }
            continue;
        }
        let at = [-half, half].map(|h| (c[k] + h - a[k]) / d[k]);
        from = from.max(at[0].min(at[1]));
        to = to.min(at[0].max(at[1]));
    }
    (from < to).then(|| [from, to].map(|x| add(a, scale(d, x))))
}

/// The eight halves of a cube each way.
fn halves(c: V, half: f64) -> [V; 8] {
    std::array::from_fn(|i| [0, 1, 2].map(|k| c[k] + if i >> k & 1 == 0 { -0.5 } else { 0.5 } * half))
}

/// Two pieces and the segment they cross in.
type Pair = (usize, usize, [V; 2]);

impl Envelope<'_> {
    /// Stations on every crossing of two sheets that no pose is known to
    /// cover. Whether each is exposed is left to be seen.
    pub fn crossings(&self) -> Vec<Seam> {
        // Made here, where every core is free to help.
        if self.held().is_none() {
            return vec![];
        }
        let (half, tiles) = self.tiles();
        let found = crate::util::par::indices(tiles.len(), |i| {
            let (c, mut last) = tiles[i];
            let cells = self.index.within(c.map(|x| x - half), c.map(|x| x + half));
            let pieces = cells.into_iter().filter_map(|id| Some(Piece::new(id, self.flat(self.index.seed(id))?)));
            let pieces = pieces.filter(|p| p.enters(c, half)).collect::<Vec<_>>();
            let mut out = vec![];
            let all = (0..pieces.len()).collect();
            self.search(&pieces, (c, half, 0), all, None, &mut last, &mut out);
            out
        });
        found.into_iter().flatten().collect()
    }

    /// The boxes a sheet comes into that no pose is known to cover, half
    /// their side, and a pose that covers much of each.
    fn tiles(&self) -> (f64, Vec<(V, usize)>) {
        let (low, high) = self.reach();
        let c = scale(add(low, high), 0.5);
        let mut half = 0.5 * self.size / TILES;
        let mut tiles = vec![(c, 0)];
        let wide = (0..3).map(|k| 0.5 * (high[k] - low[k])).fold(0., f64::max);
        let levels = (wide / half).log2().ceil().max(0.) as i32;
        half *= 2f64.powi(levels);
        for _ in 0..levels {
            let next = crate::util::par::indices(tiles.len(), |i| {
                let (c, last) = tiles[i];
                let kept = halves(c, half).into_iter().filter_map(|c| {
                    let (half, mut last) = (0.5 * half, last);
                    let met = self.index.meets(c.map(|x| x - half), c.map(|x| x + half));
                    (met && !(half < self.size && self.holds(c, half * 3f64.sqrt(), &mut last))).then_some((c, last))
                });
                kept.collect::<Vec<_>>()
            });
            tiles = next.into_iter().flatten().collect();
            half *= 0.5;
        }
        (half, tiles)
    }

    /// The crossings of pieces in a box, `pairs` once they are few enough to
    /// be paired.
    fn search(
        &self,
        pieces: &[Piece],
        (c, half, depth): (V, f64, usize),
        here: Vec<usize>,
        pairs: Option<Vec<Pair>>,
        last: &mut usize,
        out: &mut Vec<Seam>,
    ) {
        let pairs = pairs.or_else(|| {
            (here.len() <= MANY || depth == DEPTH).then(|| self.paired(pieces, &here, c, half))
        });
        if here.len() < 2 || pairs.as_ref().is_some_and(Vec::is_empty) {
            return;
        }
        if let Some(pairs) = pairs.as_ref().filter(|_| depth == DEPTH) {
            for &(i, j, s) in pairs {
                let Some(s) = within(s, c, half) else { continue };
                let others = here.iter().filter(|&&k| k != i && k != j);
                let mut cuts = others.filter_map(|&k| pieces[k].pierced(s)).collect::<Vec<_>>();
                cuts.extend([0., 1.]);
                cuts.sort_by(f64::total_cmp);
                for w in cuts.windows(2).filter(|w| w[1] - w[0] > 1e-3) {
                    let p = add(s[0], scale(sub(s[1], s[0]), 0.5 * (w[0] + w[1])));
                    out.extend(self.start([&pieces[i], &pieces[j]], p, last));
                }
            }
            return;
        }
        for c in halves(c, half) {
            let half = 0.5 * half;
            let left = pairs.as_ref().map(|p| {
                p.iter().filter(|p| within(p.2, c, half).is_some()).copied().collect::<Vec<_>>()
            });
            if left.as_ref().is_some_and(Vec::is_empty) {
                continue;
            }
            let mut last = *last;
            if self.holds(c, half * 3f64.sqrt(), &mut last) {
                continue;
            }
            let here = here.iter().copied().filter(|&i| pieces[i].enters(c, half)).collect();
            self.search(pieces, (c, half, depth + 1), here, left, &mut last, out);
        }
    }

    fn paired(&self, pieces: &[Piece], here: &[usize], c: V, half: f64) -> Vec<Pair> {
        let mut out = vec![];
        for (k, &i) in here.iter().enumerate() {
            for &j in &here[..k] {
                let (a, b) = (self.index.seed(pieces[i].id), self.index.seed(pieces[j].id));
                // Beside each other on one sheet, they only join.
                if a.g == b.g && (0..3).all(|k| a.lo[k] <= b.hi[k] && b.lo[k] <= a.hi[k]) {
                    continue;
                }
                if let Some(s) = pieces[i].crossing(&pieces[j]) {
                    if within(s, c, half).is_some() {
                        out.push((i, j, s));
                    }
                }
            }
        }
        out
    }

    /// The station two pieces have by p, on the sheets themselves.
    fn start(&self, pieces: [&Piece; 2], p: V, last: &mut usize) -> Option<Seam> {
        let hit = |s: &Piece| {
            let seed = self.index.seed(s.id);
            self.solve(seed, Line::new(p, s.normal)?, scale(add(seed.lo, seed.hi), 0.5))
        };
        let sides = [hit(pieces[0])?, hit(pieces[1])?];
        let axis = normalised(cross(sides[0].normal, sides[1].normal))?;
        let s = self.untrimmed_crossing(sides, p, axis)?;
        // At one instant the source meets itself only where its own faces
        // join. Those trims are found on its edges.
        if (s.sides[0].args[2] - s.sides[1].args[2]).abs() < 1e-7 * (self.span[1] - self.span[0])
        {
            return None;
        }
        (!self.holds(s.point, 0., last)).then_some(s)
    }

    /// Where a face starts and stops to be in contact at either end of the
    /// motion, its cap on one side and its path on the other.
    pub fn rests(&self) -> Vec<[Hit; 2]> {
        let found = crate::util::par::indices(self.index.len(), |id| self.rest(self.index.seed(id)));
        found.into_iter().flatten().collect()
    }

    fn rest(&self, s: &Seed) -> Option<[Hit; 2]> {
        let Face(i) = s.g else { return None };
        let end = [s.lo[2] == self.span[0], s.hi[2] == self.span[1]];
        let (at, w, gradient) = *self.index.contacts.get(s.center).filter(|_| end[0] || end[1])?;
        let (_, a, b) = self.index.first[at];
        let half = scale(sub(s.hi, s.lo), 0.5 * (1. + OVER));
        let g = [0, 1, 2].map(|k| gradient[k] * half[k]);
        let value = dot(cross(a, b), w) + if end[0] { -g[2] } else { g[2] };
        // Where the line value + g x = 0 cuts the outline of the square.
        let mut ends = vec![];
        for k in 0..2 {
            for side in [-1., 1.] {
                let x = -(value + g[1 - k] * side) / g[k];
                if x.abs() <= 1. {
                    ends.push(if k == 0 { [x, side] } else { [side, x] });
                }
            }
        }
        let (p, q) = (*ends.first()?, *ends.last()?);
        let uv = [0, 1].map(|k| 0.5 * (s.lo[k] + s.hi[k]) + 0.5 * (p[k] + q[k]) * half[k]);
        let t = self.span[usize::from(!end[0])];
        let m = self.pose(t)?;
        let f = &self.tool.faces()[i];
        let n = scale(f.surface.normal(uv)?, if f.reversed { -1. } else { 1. });
        let hit = |generator| Hit {
            generator,
            args: [uv[0], uv[1], t],
            normal: m.vector(n),
            point: m.point(f.surface.point(uv)),
            distance: 0.,
        };
        Some([hit(if end[0] { Start(i) } else { End(i) }), hit(s.g)])
    }

    /// The corners of a cell's flat image. None where a face has no contact
    /// in it.
    fn flat(&self, s: &Seed) -> Option<Vec<V>> {
        let mid = scale(add(s.lo, s.hi), 0.5);
        let half = scale(sub(s.hi, s.lo), 0.5 * (1. + OVER));
        let m = self.pose(mid[2])?;
        const ROUND: [[f64; 2]; 4] = [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]];
        let across = |p: V, a: V, b: V| ROUND.map(|[x, y]| add(p, add(scale(a, x), scale(b, y)))).to_vec();
        if let Face(_) = s.g {
            let (at, w, gradient) = *self.index.contacts.get(s.center)?;
            let (p, a, b) = self.index.first[at];
            let value = dot(cross(a, b), w);
            let columns = [a, b, w].map(|x| m.vector(x));
            let g = [0, 1, 2].map(|k| gradient[k] * half[k]);
            // The contact is a plane through the cell, cut by its twelve edges.
            let mut corners = vec![];
            for k in 0..3 {
                for [i, j] in ROUND {
                    let mut x = [0.; 3];
                    (x[(k + 1) % 3], x[(k + 2) % 3]) = (i, j);
                    x[k] = -(value + dot(g, x)) / g[k];
                    if x[k].abs() <= 1. {
                        let step = (0..3).map(|k| scale(columns[k], x[k] * half[k]));
                        corners.push(step.fold(m.point(p), add));
                    }
                }
            }
            return round(corners);
        }
        let (p, a, b) = *self.index.first.get(s.center)?;
        Some(match s.g {
            Start(_) | End(_) => across(m.point(p), scale(m.vector(a), half[0]), scale(m.vector(b), half[1])),
            _ => {
                let a = if matches!(s.g, Knot(_, 0, _)) { b } else { a };
                across(m.point(p), scale(m.vector(a), half[0]), scale(m.velocity(p), half[2]))
            }
        })
    }
}

/// The corners of a plane polygon in order around it.
fn round(mut corners: Vec<V>) -> Option<Vec<V>> {
    if corners.len() < 3 {
        return None;
    }
    let mid = scale(corners.iter().copied().fold([0.; 3], add), 1. / corners.len() as f64);
    let x = normalised(sub(corners[0], mid))?;
    let normals = corners.iter().map(|&p| cross(x, sub(p, mid)));
    let y = cross(normalised(normals.max_by(|a, b| norm(*a).total_cmp(&norm(*b)))?)?, x);
    let angle = |p: V| dot(sub(p, mid), y).atan2(dot(sub(p, mid), x));
    corners.sort_by(|&a, &b| angle(a).total_cmp(&angle(b)));
    Some(corners)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The upper edge of this bar crosses its own path ten micrometres from
    /// where it starts, in a notch as wide as that.
    #[test]
    fn a_crossing_far_smaller_than_a_box_is_found() {
        let tool = crate::build::block([-12., -1., -1.], [12., 1., 1.]).unwrap();
        let ends = [[0.; 3], [10., 0., 0.], [20., 5., 40.], [30., 5., 40.]];
        let path = Trajectory::bezier_tumble([0.; 3], ends, [0.9, 0.7, 0.5]).unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 192).unwrap();
        let near = |s: &&Seam| norm(sub(s.point, [1.796, -1., 0.996])) < 0.01;
        let found = env.crossings();
        let own = found.iter().filter(near).filter(|s| {
            matches!(s.sides.map(|h| h.generator), [Edge(i), Edge(j)] if i == j)
        });
        let own = own.collect::<Vec<_>>();
        assert!(!own.is_empty());
        for s in own {
            // Both visits are to the one point, at their own times.
            assert!(s.sides[0].args[2] != s.sides[1].args[2]);
            for h in s.sides {
                assert!(norm(sub(h.point, s.point)) < 1e-8);
            }
        }
    }

    #[test]
    fn pieces_cross_in_what_both_have_of_a_line() {
        let square = |id, z: [f64; 2], x: f64| {
            let p = |a: f64, b: f64| if id == 0 { [a, b, 0.] } else { [x, a, if b > 0. { z[1] } else { z[0] }] };
            Piece::new(id, vec![p(-1., -1.), p(1., -1.), p(1., 1.), p(-1., 1.)])
        };
        let floor = square(0, [0.; 2], 0.);
        let [a, b] = floor.crossing(&square(1, [-1., 1.], 0.5)).unwrap();
        assert!((norm(sub(a, b)) - 2.).abs() < 1e-12 && a[0] == 0.5 && a[2] == 0.);
        // Above it, and past its side.
        assert!(floor.crossing(&square(1, [0.5, 1.], 0.5)).is_none());
        assert!(floor.crossing(&square(1, [-1., 1.], 1.5)).is_none());
    }
}
