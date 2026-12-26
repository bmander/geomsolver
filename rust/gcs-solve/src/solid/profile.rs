//! Solved planar profiles, boundary tessellation and provenance.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;

// -- building a primitive out of a face --------------------------------------------------------

/// A face as the classifier wants it: its loop in the plane's own view coordinates, the plane it
/// is on, and where each vertex came from — so a swept side can be named by the edge it was
/// swept from and a tessellated arc's facets can be told from a corner.
#[derive(Clone, Debug)]
pub struct FacePoly {
    /// The loop, closed implicitly, in the plane's 2D view coordinates.
    pub pts: Vec<(f64, f64)>,
    /// Per vertex, the index into `names` of the edge that *leaves* it, and whether the step to
    /// the next vertex is a tessellation chord rather than a drawn straight edge.
    pub of: Vec<(usize, bool)>,
    /// The drawn edges, in traversal order, by the name the document calls them.
    pub names: Vec<String>,
    pub basis: Basis,
}

impl FacePoly {
    /// A closed walk must bound a simple, nonzero region before it can be swept.
    pub(super) fn valid(&self) -> bool {
        let pts = &self.pts;
        let n = pts.len();
        if n < 3 || pts.iter().any(|p| !p.0.is_finite() || !p.1.is_finite()) { return false; }
        let scale = pts.iter().fold(0.0f64, |m, p| m.max((p.0 - pts[0].0).abs()).max((p.1 - pts[0].1).abs()));
        let tol = scale * 1e-12;
        let area_tol = tol * scale;
        if self.area().abs() <= area_tol { return false; }
        let cross = |a: (f64, f64), b: (f64, f64), c: (f64, f64)|
            (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
        for i in 0..n {
            let (a, b, c) = (pts[i], pts[(i + 1) % n], pts[(i + 2) % n]);
            if (b.0 - a.0).dhypot(b.1 - a.1) <= tol { return false; }
            // Collinear forward corners are valid; a retraced spike is not.
            if cross(a, b, c).abs() <= area_tol
                && (b.0 - a.0) * (c.0 - b.0) + (b.1 - a.1) * (c.1 - b.1) < 0.0
            { return false; }
        }
        // no two sides that share no corner meet: the sides in order of where each begins along
        // `x`, each held against those that begin before it ends, the only ones it could meet —
        // a circle's chords a few each, not every pair of them (#534)
        let side = |i: usize| (pts[i], pts[(i + 1) % n]);
        let mut order: Vec<(f64, usize)> = (0..n).map(|i| { let (a, b) = side(i); (a.0.min(b.0), i) }).collect();
        order.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)));
        let meet = |i: usize, j: usize| {
            let ((a, b), (c, d)) = (side(i), side(j));
            if a.1.min(b.1) > c.1.max(d.1) + tol || c.1.min(d.1) > a.1.max(b.1) + tol { return false; }
            let same_side = |x: f64, y: f64| (x > area_tol && y > area_tol) || (x < -area_tol && y < -area_tol);
            !same_side(cross(a, b, c), cross(a, b, d)) && !same_side(cross(c, d, a), cross(c, d, b))
        };
        for (k, &(_, i)) in order.iter().enumerate() {
            let (a, b) = side(i);
            let ends = a.0.max(b.0) + tol;
            for &(_, j) in order[k + 1..].iter().take_while(|s| s.0 <= ends) {
                let (i, j) = (i.min(j), i.max(j));
                if j - i >= 2 && (j + 1) % n != i && meet(i, j) { return false; }
            }
        }
        true
    }

    pub fn area(&self) -> f64 {
        ring_area(&self.pts)
    }

    /// The loop, turned counter-clockwise in view coordinates — the winding every sweep below
    /// assumes, so that a prism's `near` cap faces the viewer.
    pub(super) fn ccw(&self) -> FacePoly {
        if self.area() >= 0.0 {
            return self.clone();
        }
        let n = self.pts.len();
        let mut pts = self.pts.clone();
        pts.reverse();
        // the edge that *leaves* vertex i, reversed, is the one that used to arrive at it
        let mut of = Vec::with_capacity(n);
        for i in 0..n {
            of.push(self.of[(n - 1 - i + n - 1) % n]);
        }
        FacePoly { pts, of, names: self.names.clone(), basis: self.basis }
    }

    pub fn lift(&self, i: usize) -> [f64; 3] {
        let (a, b) = self.pts[i];
        self.basis.lift(a, b)
    }
}

/// Read a face’s outer boundary off the solved drawing, walking its edges, arcs and circles
/// tessellated by the sagitta rule the sheet itself is drawn by.
///
/// `None` when the loop does not close or an edge is degenerate — the elaborator has already
/// refused those (E080), so this is the runtime's own guard rather than a diagnosis.
pub fn face_poly(sk: &Sketch, fi: usize, unit: f64) -> Option<FacePoly> {
    let f = sk.faces.get(fi)?;
    loop_poly(sk, &f.edges, &f.edge_names, f.plane, unit)
}

/// **The box round face `fi`'s outer loop where it is drawn**, in the world: what a measure of it
/// is worked about (`measured`, #312).
pub fn face_reach(sk: &Sketch, fi: usize) -> Result<([f64; 3], [f64; 3]), String> {
    let p = face_poly(sk, fi, super::REPORT_UNIT)
        .ok_or_else(|| format!("`{}` bounds no region of its plane", sk.faces[fi].name))?;
    Ok(p.pts.iter().map(|&(x, y)| p.basis.lift(x, y))
        .fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), q| {
            (std::array::from_fn(|k| lo[k].min(q[k])), std::array::from_fn(|k| hi[k].max(q[k])))
        }))
}

/// **Which way the material of a face lies off its straight edge `line`**, the face known by its
/// boundary's edges alone, outline and holes together, in any order, where they are drawn: the unit
/// direction square to the edge in the plane's own coordinates.  A ray from the middle of the edge
/// crosses the rest of the boundary an odd number of times on that side.  `None` where neither side
/// is it, the edges closing no region as they stand.
pub fn material_side(sk: &Sketch, edges: &[EntRef], line: usize) -> Option<(f64, f64)> {
    let l = sk.lines.get(line)?;
    let [a, b] = [l.p1, l.p2].map(|p| sk.point_xy(p as usize));
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let long = dx.dhypot(dy);
    if long.is_nan() || long <= 0.0 {
        return None;
    }
    let middle = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
    let left = (-dy / long, dx / long);
    // whether the boundary is crossed an odd number of times to the left, and to the right
    let mut crossed = [false; 2];
    for &e in edges.iter().filter(|e| !(e.kind == EntKind::Line && e.i() == line)) {
        let pts = boundary_run(sk, e, super::REPORT_UNIT)?;
        let at = |p: &(f64, f64)| {
            let (x, y) = (p.0 - middle.0, p.1 - middle.1);
            (x * left.0 + y * left.1, (x * dx + y * dy) / long)
        };
        for w in pts.windows(2) {
            let (p, q) = (at(&w[0]), at(&w[1]));
            if (p.1 > 0.0) != (q.1 > 0.0) {
                let out = p.0 - p.1 * (q.0 - p.0) / (q.1 - p.1);
                crossed[usize::from(out < 0.0)] ^= true;
            }
        }
    }
    match crossed {
        [true, false] => Some(left),
        [false, true] => Some((-left.0, -left.1)),
        _ => None,
    }
}

/// **Whether the material of a face lies within its round edge `e`**, on the centre's side of it,
/// the
/// face known as `material_side` knows it: whether the point a little inside the edge's middle is
/// in
/// the region the boundary bounds.  `None` where the edges close no region as they stand.
pub fn material_within(sk: &Sketch, edges: &[EntRef], e: EntRef) -> Option<bool> {
    let (center, radius, mid) = match e.kind {
        EntKind::Circle => (sk.circles[e.i()].center, sk.circles[e.i()].radius, 0.0),
        EntKind::Arc => {
            let (a, b) = sk.arc_angles(e.i());
            (sk.arcs[e.i()].center, sk.arcs[e.i()].radius, 0.5 * (a + b))
        }
        _ => return None,
    };
    let (c, r) = (sk.point_xy(center as usize), sk.params[radius as usize].value.abs());
    if r.is_nan() || r <= 0.0 {
        return None;
    }
    let (sin, cos) = mid.dsin_cos();
    // drawn fine against the edge's own radius, so its chords stand clear of the points tried
    let unit = super::REPORT_UNIT.min(1e-4 * r);
    let tried = [0.98, 1.02].map(|k| (c.0 + k * r * cos, c.1 + k * r * sin));
    let inside = within(sk, edges, tried, unit)?;
    (inside[0] != inside[1]).then_some(inside[0])
}

/// Whether the material of a face lies on the left of its spline edge `e` at `t`, the way the curve
/// runs, the face known as `material_within` knows it.
pub(super) fn material_left(sk: &Sketch, edges: &[EntRef], e: EntRef, t: f64) -> Option<bool> {
    let f = crate::curve::eval(sk, e.i(), t);
    let long = f.d1.0.dhypot(f.d1.1);
    let off = 1e-3 * crate::curve::length(sk, e.i());
    if !(long > 0.0 && off > 0.0) {
        return None;
    }
    let (nx, ny) = (-f.d1.1 / long * off, f.d1.0 / long * off);
    let tried = [(f.p.0 + nx, f.p.1 + ny), (f.p.0 - nx, f.p.1 - ny)];
    let inside = within(sk, edges, tried, super::REPORT_UNIT.min(1e-2 * off))?;
    (inside[0] != inside[1]).then_some(inside[0])
}

/// Whether each of two points is in the region the edges bound.
fn within(sk: &Sketch, edges: &[EntRef], at: [(f64, f64); 2], unit: f64) -> Option<[bool; 2]> {
    let mut inside = [false; 2];
    for &edge in edges {
        let pts = boundary_run(sk, edge, unit)?;
        for (q, inside) in at.into_iter().zip(&mut inside) {
            for w in pts.windows(2) {
                let (a, b) = (w[0], w[1]);
                if (a.1 > q.1) != (b.1 > q.1)
                    && q.0 < a.0 + (q.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                    *inside ^= true;
                }
            }
        }
    }
    Some(inside)
}

/// An edge of a face's boundary as it runs, in its plane's coordinates, a closed one back to its
/// start.
fn boundary_run(sk: &Sketch, e: EntRef, unit: f64) -> Option<Vec<(f64, f64)>> {
    let Some((from, to)) = crate::model::edge_ends(sk, e) else {
        let mut ring = loop_poly(sk, &[e], &[], None, unit)?.pts;
        ring.push(*ring.first()?);
        return Some(ring);
    };
    let (mut pts, mut of) = (Vec::new(), Vec::new());
    walk_edge(sk, e, from, to, 0, unit, &mut pts, &mut of)?;
    pts.push(sk.point_xy(to as usize));
    Some(pts)
}

pub(super) fn loop_poly(sk: &Sketch, edges: &[EntRef], edge_names: &[String], plane: Option<u32>, unit: f64) -> Option<FacePoly> {
    if edges.is_empty() {
        return None;
    }
    let basis = match plane {
        Some(p) => { sk.frames.get(p as usize)?; sk.basis(p as usize) }
        None => Basis::page(),
    };

    let names = edge_names.to_vec();
    let mut pts: Vec<(f64, f64)> = Vec::new();
    let mut of: Vec<(usize, bool)> = Vec::new();

    // a circle standing alone is the whole loop
    if edges.len() == 1 && edges[0].kind == EntKind::Circle {
        let c = &sk.circles[edges[0].i()];
        let ctr = sk.point_xy(c.center as usize);
        let r = sk.params[c.radius as usize].value;
        if r.abs() <= 0.0 {
            return None;
        }
        let ring = tessellate_arc(ctr, r.abs(), 0.0, std::f64::consts::TAU, unit);
        for p in ring.iter().take(ring.len() - 1) {
            pts.push(*p);
            of.push((0, true));
        }
        let poly = tidy_poly(FacePoly { pts, of, names, basis });
        return poly.valid().then(|| poly.ccw());
    }

    // a closed curve standing alone is the whole loop, walked within the sheet's sagitta
    if edges.len() == 1 && edges[0].kind == EntKind::Curve
        && sk.curve_ends(edges[0].i()).is_none()
    {
        let i = edges[0].i();
        if !sk.curve_closed(i) {
            return None;
        }
        let ring = sk.curve_polyline_within(i, unit);
        for &(_, p) in ring.iter().take(ring.len().saturating_sub(1)) {
            pts.push(p);
            of.push((0, true));
        }
        let poly = tidy_poly(FacePoly { pts, of, names, basis });
        return poly.valid().then(|| poly.ccw());
    }

    // otherwise: every edge in traversal order, each starting where the last one ended
    for (i, (e, from, to)) in walk_loop(sk, edges)?.into_iter().enumerate() {
        walk_edge(sk, e, from, to, i, unit, &mut pts, &mut of)?;
    }
    if pts.len() < 3 {
        return None;
    }
    let poly = tidy_poly(FacePoly { pts, of, names, basis });
    poly.valid().then(|| poly.ccw())
}

/// A loop's edges in traversal order, each with the end it is entered by and the end it leaves
/// by, each starting where the last one ended — the first entered by whichever end the *last*
/// edge shares.  `None` where the edges do not run end to end.
pub(crate) fn walk_loop(sk: &Sketch, edges: &[EntRef]) -> Option<Vec<(EntRef, u32, u32)>> {
    let mut at: Option<u32> = None;
    let mut out = Vec::with_capacity(edges.len());
    for &e in edges {
        let (a, b) = crate::model::edge_ends(sk, e)?;
        // which end this edge is entered by: the one the walk is standing on
        let (from, to) = match at {
            None => {
                let (la, lb) = crate::model::edge_ends(sk, *edges.last()?)?;
                if a == la || a == lb { (a, b) } else { (b, a) }
            }
            Some(p) if p == a => (a, b),
            Some(p) if p == b => (b, a),
            Some(_) => return None,
        };
        out.push((e, from, to));
        at = Some(to);
    }
    Some(out)
}

/// **The arcs a face turns into** (#952): each arc of face `fi`'s outer loop that the walk runs
/// against the loop's own winding — clockwise where the loop runs counter-clockwise — so the face
/// is notched there rather than bulging out, each with how far it turns.  The winding is the
/// loop's exact signed area, its chords and each arc's segment, read at the pose the sketch stands
/// in; a loop that does not walk end to end has none.
pub fn arcs_turned_in(sk: &Sketch, fi: usize) -> Vec<(EntRef, f64)> {
    let Some(f) = sk.faces.get(fi).filter(|f| f.edges.iter().any(|e| e.kind == EntKind::Arc))
    else {
        return Vec::new();
    };
    let Some(walk) = walk_loop(sk, &f.edges) else { return Vec::new() };
    // each edge's chord, and each arc's sweep as walked — counter-clockwise from its start, so
    // negative entered at its end — with its segment
    let mut area = 0.0;
    let mut arcs = Vec::new();
    for &(e, from, to) in &walk {
        let (p, q) = (sk.point_xy(from as usize), sk.point_xy(to as usize));
        area += 0.5 * (p.0 * q.1 - q.0 * p.1);
        if e.kind == EntKind::Arc {
            let (arc, (a0, a1)) = (&sk.arcs[e.i()], sk.arc_angles(e.i()));
            let phi = if from == arc.start { a1 - a0 } else { a0 - a1 };
            let r = sk.params[arc.radius as usize].value;
            area += 0.5 * r * r * (phi - phi.dsin());
            arcs.push((e, phi));
        }
    }
    if area == 0.0 || !area.is_finite() {
        return Vec::new();
    }
    arcs.into_iter()
        .filter(|&(_, phi)| (phi > 0.0) != (area > 0.0))
        .map(|(e, phi)| (e, phi.abs()))
        .collect()
}

/// **The rounds an outline loops at** (#373): each arc a chain's `-> tangent` joins to a line at
/// both ends (`RunsOn`, `RunsOn3`) that turns more than half a turn, its two lines crossing within
/// their lengths — with those lines and how far it turns, at the pose the sketch stands in.  The
/// turn alone would take in a teardrop's nose and a belt's pulley, whose lines meet at an end or
/// nowhere.
pub fn arcs_looped(sk: &Sketch) -> Vec<(EntRef, [EntRef; 2], f64)> {
    use crate::constraints::CKind;
    let mut joined: std::collections::BTreeMap<EntRef, Vec<EntRef>> = Default::default();
    for c in sk.constraints.iter().filter(|c| !c.claim) {
        if matches!(c.kind, CKind::RunsOn | CKind::RunsOn3) {
            joined.entry(c.args[1].ent()).or_default().push(c.args[0].ent());
        }
    }
    let mut out = Vec::new();
    for (arc, lines) in joined {
        let (&[l, m], (a0, a1)) = (&lines[..], sk.arc_angles(arc.i())) else { continue };
        if a1 - a0 <= std::f64::consts::PI * (1.0 + 1e-6) {
            continue;
        }
        // in the arc's own plane, which a line that runs on into it lies in
        let center = sk.arcs[arc.i()].center as usize;
        let Some(basis) = sk.plane_of(center).map(|p| sk.basis(p)) else { continue };
        let o = sk.lifted(center);
        let at = |p: u32| -> [f64; 2] {
            let x = sk.lifted(p as usize);
            let d = [x[0] - o[0], x[1] - o[1], x[2] - o[2]];
            [basis.u, basis.v].map(|e| d[0] * e[0] + d[1] * e[1] + d[2] * e[2])
        };
        let ends = |e: EntRef| { let l = &sk.lines[e.i()]; [at(l.p1), at(l.p2)] };
        let ([p, q], [r, s]) = (ends(l), ends(m));
        let side = |a: [f64; 2], b: [f64; 2], c: [f64; 2]|
            (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        // each line's ends on either side of the other, neither on it: lines that share an end, or
        // whose ends touch, do not cross
        let apart = |a, b, c, d| {
            let (x, y) = (side(a, b, c), side(a, b, d));
            x * y < 0.0 && x.abs().min(y.abs()) > 1e-9 * x.abs().max(y.abs())
        };
        if apart(p, q, r, s) && apart(r, s, p, q) {
            out.push((arc, [l, m], a1 - a0));
        }
    }
    out
}

/// A spline's or a curve's parameter where a walk entering it at `from` enters and leaves it.
pub(crate) fn curved_span(sk: &Sketch, e: EntRef, from: u32) -> Option<(EntRef, [f64; 2])> {
    let (a, b) = match e.kind {
        EntKind::Spline => (crate::curve::domain(sk, e.i()), sk.splines[e.i()].ctrl[0] == from),
        EntKind::Curve => (sk.curve_domain(e.i()), sk.curve_ends(e.i())?.0 == from),
        _ => return None,
    };
    let ((lo, hi), forward) = (a, b);
    Some((e, if forward { [lo, hi] } else { [hi, lo] }))
}

/// Where a spline or a curve is at its parameter `t`, on the page.
pub(crate) fn curved_point(sk: &Sketch, e: EntRef, t: f64) -> (f64, f64) {
    match e.kind {
        EntKind::Spline => crate::curve::point_at(sk, e.i(), t),
        _ => sk.curve_point(e.i(), t),
    }
}

/// **An edge of face `fi` of no length** (#962): the first edge of its outline, then of each hole
/// in turn, that a kernel building the face would refuse it for (`brep::build::no_length`, the one
/// test), read at the pose the sketch stands in — as a `FaceFault::NoLength`, with its name in
/// the face (`FaceE::edge_names`, empty where unnamed) and its length (model units).  A line's
/// run, an arc's radius times its turn (none is a whole turn, as the recipe writes it), a
/// circle's round, and a spline's or a curve's widest chord; against the face's own reach from its first corner — a face's size, not
/// how far it stands from the world's origin (a kernel builds a part far out about its own
/// origin, `cad::recipe_about`).  A face's walk drops such an edge as it tessellates
/// (`tidy_poly`), so the face bounds a region all the same, and only a kernel would meet it, in
/// its own terms.
pub fn edge_of_no_length(sk: &Sketch, fi: usize) -> Option<FaceFault> {
    let f = sk.faces.get(fi)?;
    let xy = |p: u32| sk.point_xy(p as usize);
    let first = f.edges.first().and_then(|&e| crate::model::edge_ends(sk, e)).map(|(p, _)| xy(p))
        .or_else(|| f.edges.first().filter(|e| e.kind == EntKind::Circle)
            .and_then(|e| sk.circles.get(e.i())).map(|c| xy(c.center)))?;
    let at = |q: (f64, f64)| (q.0 - first.0).dhypot(q.1 - first.1);
    let span = |q: &[(f64, f64)]| q.iter()
        .map(|a| q.iter().map(|b| (a.0 - b.0).dhypot(a.1 - b.1)).fold(0.0, f64::max))
        .fold(0.0, f64::max);
    let sampled = |e: EntRef| -> Vec<(f64, f64)> {
        let (lo, hi) = match e.kind {
            EntKind::Spline => crate::curve::domain(sk, e.i()),
            _ => sk.curve_domain(e.i()),
        };
        (0..=16).map(|k| curved_point(sk, e, lo + (hi - lo) * k as f64 / 16.0)).collect()
    };
    // each edge's length, and its reach from the profile's origin
    let measure = |e: EntRef| -> Option<(f64, f64)> {
        Some(match e.kind {
            EntKind::Line => {
                let l = sk.lines.get(e.i())?;
                (sk.line_length(e.i()), at(xy(l.p1)).max(at(xy(l.p2))))
            }
            EntKind::Arc => {
                let a = sk.arcs.get(e.i())?;
                let r = sk.params[a.radius as usize].value.abs();
                let (a0, a1) = sk.arc_angles(e.i());
                let turn = (a1 - a0).rem_euclid(std::f64::consts::TAU);
                let turn = if turn == 0.0 { std::f64::consts::TAU } else { turn };
                (r * turn, at(xy(a.center)) + r)
            }
            EntKind::Circle => {
                let c = sk.circles.get(e.i())?;
                let r = sk.params[c.radius as usize].value.abs();
                (r * std::f64::consts::TAU, at(xy(c.center)) + r)
            }
            EntKind::Spline | EntKind::Curve => {
                let q = sampled(e);
                (span(&q), q.iter().map(|&p| at(p)).fold(0.0, f64::max))
            }
            _ => return None,
        })
    };
    let measured: Vec<(EntRef, &str, (f64, f64))> = f.boundaries()
        .flat_map(|(es, names)| es.iter().enumerate()
            .map(move |(k, &e)| (e, names.get(k).map_or("", String::as_str))))
        .filter_map(|(e, name)| Some((e, name, measure(e)?))).collect();
    let size = measured.iter().map(|m| m.2 .1).fold(1e-300, f64::max);
    measured.into_iter().find(|m| crate::brep::build::no_length(m.2 .0, size))
        .map(|(edge, name, (length, _))| {
            FaceFault::NoLength { edge, name: name.to_string(), length }
        })
}

/// **What keeps a face from being any solid's** (#962): an edge of it of no length
/// (`edge_of_no_length`), or a loop that bounds no simple region (`section::face_polys`'s
/// refusal, in its words).  The face's own fault, read at the pose the sketch stands in, whatever
/// is built of it: a primitive swept from it is refused for it (`validate`), and a front end says
/// it once, at the face (`program::solid_diagnostics`).
#[derive(Clone, Debug, PartialEq)]
pub enum FaceFault {
    /// Edge `edge`, the face's `name` for it (empty where unnamed), `length` model units long.
    NoLength { edge: EntRef, name: String, length: f64 },
    /// Its outline or a hole bounds no simple region: why.
    Outline(String),
}

/// Face `fi`'s fault, where it has one (`FaceFault`).
pub fn face_fault(sk: &Sketch, fi: usize) -> Option<FaceFault> {
    edge_of_no_length(sk, fi).or_else(|| {
        super::section::face_polys(sk, fi, super::REPORT_UNIT).err().map(FaceFault::Outline)
    })
}

impl FaceFault {
    /// The fault in the words the sketch has for it: the face's name and its edge's.
    pub fn words(&self, sk: &Sketch, fi: usize) -> String {
        let face = &sk.faces[fi].name;
        match self {
            FaceFault::NoLength { name, length, .. } => {
                let edge = if name.is_empty() { "an edge".to_string() } else { format!("`{name}`") };
                format!("`{face}`'s edge {edge} has no length ({})",
                    crate::units::Dim::LENGTH.number_text(*length, sk.units))
            }
            FaceFault::Outline(why) => format!("`{face}`: {why}"),
        }
    }
}

/// A zero-length side is no side: two coincident vertices would give a facet with no normal and
/// a seam with no direction.  Coordinates are left exactly as the solve found them.
fn tidy_poly(mut f: FacePoly) -> FacePoly {
    let origin = f.pts[0];
    let scale = f.pts.iter().fold(0.0f64, |m, p| m.max((p.0 - origin.0).abs()).max((p.1 - origin.1).abs()));
    let g = scale * SNAP;
    let mut pts = Vec::with_capacity(f.pts.len());
    let mut of = Vec::with_capacity(f.of.len());
    for i in 0..f.pts.len() {
        let j = (i + 1) % f.pts.len();
        let d = (f.pts[j].0 - f.pts[i].0).dhypot(f.pts[j].1 - f.pts[i].1);
        if d > g {
            pts.push(f.pts[i]);
            of.push(f.of[i]);
        }
    }
    if pts.len() >= 3 {
        f.pts = pts;
        f.of = of;
    }
    f
}

fn walk_edge(
    sk: &Sketch,
    e: EntRef,
    from: u32,
    _to: u32,
    idx: usize,
    unit: f64,
    pts: &mut Vec<(f64, f64)>,
    of: &mut Vec<(usize, bool)>,
) -> Option<()> {
    match e.kind {
        EntKind::Line => {
            pts.push(sk.point_xy(from as usize));
            of.push((idx, false));
            Some(())
        }
        EntKind::Arc => {
            let a = &sk.arcs[e.i()];
            let c = sk.point_xy(a.center as usize);
            let r = sk.params[a.radius as usize].value.abs();
            let ang = |p: u32| {
                let q = sk.point_xy(p as usize);
                (q.1 - c.1).datan2(q.0 - c.0)
            };
            let (a0, a1) = (ang(a.start), ang(a.end));
            // **How far an arc goes is the arc's own fact; which way is the walk's.**  An arc
            // runs CCW from start to end, and entered at `end` it is walked the other way — the
            // *same* stretch of the circle backwards, never the complement of it.  Normalising
            // `a0 - a1` instead gave `TAU - extent` there, so a face that happened to enter an
            // arc by its end came out as the rest of the circle: the V-twin plate's plenum, a
            // channel between two concentric arcs, closed as a bowtie of twelve times the area
            // and meshed with seventy-six unpaired edges.
            let ccw = from == a.start;
            let mut extent = a1 - a0;
            while extent <= 0.0 {
                extent += std::f64::consts::TAU;
            }
            let start = if ccw { a0 } else { a1 };
            let step = if ccw { extent } else { -extent };
            let ring = tessellate_arc(c, r, start, step, unit);
            for p in ring.iter().take(ring.len() - 1) {
                pts.push(*p);
                of.push((idx, true));
            }
            // the first vertex of an arc is a real corner, not a chord joint
            if let Some(last) = of.len().checked_sub(ring.len() - 1) {
                of[last].1 = ring.len() > 2;
            }
            Some(())
        }
        EntKind::Curve => {
            // a face's stretch of a curve, or a free curve, from `from` to `to` in its own sense,
            // chords within the sheet's flatness (none where it has no shape to walk)
            let (first, _) = sk.curve_ends(e.i())?;
            let mut ring: Vec<(f64, f64)> = sk.curve_polyline_within(e.i(), crate::curve::flatness(unit))
                .into_iter().map(|(_, p)| p).collect();
            if ring.len() < 2 { return None; }
            if first != from { ring.reverse(); }
            for p in ring.iter().take(ring.len() - 1) {
                pts.push(*p);
                of.push((idx, true));
            }
            if let Some(last) = of.len().checked_sub(ring.len() - 1) {
                of[last].1 = ring.len() > 2;
            }
            Some(())
        }
        EntKind::Spline => {
            // walked from whichever end the loop arrives at; every chord joint a curve point
            let mut ring = crate::curve::tessellate(sk, e.i(), unit);
            if sk.splines[e.i()].ctrl[0] != from { ring.reverse(); }
            for p in ring.iter().take(ring.len() - 1) {
                pts.push(*p);
                of.push((idx, true));
            }
            if let Some(last) = of.len().checked_sub(ring.len() - 1) {
                of[last].1 = ring.len() > 2;
            }
            Some(())
        }
        _ => None,
    }
}

/// A circle or arc as chords no further from it than the sheet's own flatness — `overview::round`'s
/// rule, said here in page coordinates so the solid and the drawing round a corner alike.
pub(super) fn tessellate_arc(c: (f64, f64), r: f64, from: f64, sweep: f64, unit: f64) -> Vec<(f64, f64)> {
    let n = arc_steps(r, sweep, crate::curve::flatness(unit));
    (0..=n)
        .map(|k| {
            let a = from + sweep * k as f64 / n as f64;
            (c.0 + r * a.dcos(), c.1 + r * a.dsin())
        })
        .collect()
}

/// How many chords a circular sweep of `sweep` on radius `r` is cut into so none strays more than
/// `tol` from it (`tessellate_arc`'s rule, and a face family's samples of an arc).  Bound angular
/// error too: below the absolute flatness a circle still needs a region, with the same relative
/// area accuracy as a larger circular profile.
pub(super) fn arc_steps(r: f64, sweep: f64, tol: f64) -> usize {
    let step = (if r > tol { 2.0 * (1.0 - tol / r).dacos() } else { std::f64::consts::TAU })
        .min(std::f64::consts::TAU / 64.0);
    ((sweep.abs() / step).ceil() as usize).clamp(2, 4096)
}

/// A closed ring's signed area, positive counter-clockwise: the shoelace about its first point,
/// so a ring far from the origin keeps its digits.
pub fn ring_area(pts: &[(f64, f64)]) -> f64 {
    let n = pts.len();
    let Some(&(ox, oy)) = pts.first() else { return 0.0 };
    let mut a = 0.0;
    for i in 0..n {
        let (x0, y0) = (pts[i].0 - ox, pts[i].1 - oy);
        let (x1, y1) = (pts[(i + 1) % n].0 - ox, pts[(i + 1) % n].1 - oy);
        a += x0 * y1 - x1 * y0;
    }
    a / 2.0
}

/// A closed ring's area centroid, measured about its first point as `ring_area` is, or the mean
/// of its corners where it encloses nothing.
pub fn ring_centroid(pts: &[(f64, f64)]) -> (f64, f64) {
    let n = pts.len();
    let Some(&(ox, oy)) = pts.first() else { return (0.0, 0.0) };
    let (mut a, mut x, mut y) = (0.0, 0.0, 0.0);
    for i in 0..n {
        let (x0, y0) = (pts[i].0 - ox, pts[i].1 - oy);
        let (x1, y1) = (pts[(i + 1) % n].0 - ox, pts[(i + 1) % n].1 - oy);
        let w = x0 * y1 - x1 * y0;
        a += w;
        x += (x0 + x1) * w;
        y += (y0 + y1) * w;
    }
    if a != 0.0 {
        return (ox + x / (3.0 * a), oy + y / (3.0 * a));
    }
    let k = n as f64;
    (pts.iter().map(|p| p.0).sum::<f64>() / k, pts.iter().map(|p| p.1).sum::<f64>() / k)
}

/// Cut a planar region into convex strips between vertex ordinates. Within a strip no
/// boundary vertices or crossings occur, so sorted intersections pair by even/odd fill.
/// This handles any number of holes without subtracting two nearly coincident swept shells.
pub(super) fn cap(polys: &[&FacePoly]) -> Vec<Vec<(f64, f64)>> {
    let mut ys: Vec<f64> = polys
        .iter()
        .flat_map(|p| p.pts.iter().map(|p| p.1))
        .collect();
    ys.sort_by(f64::total_cmp);
    let tol = (ys.last().unwrap() - ys[0]).abs() * 1e-12;
    ys.dedup_by(|a, b| (*a - *b).abs() <= tol);
    let mut out = Vec::new();
    for band in ys.windows(2) {
        let (lo, hi) = (band[0], band[1]);
        let mid = (lo + hi) * 0.5;
        let mut hits = Vec::new();
        for p in polys {
            for i in 0..p.pts.len() {
                let (a, b) = (p.pts[i], p.pts[(i + 1) % p.pts.len()]);
                if (a.1 > mid) == (b.1 > mid) {
                    continue;
                }
                let at = |y: f64| {
                    if (y - a.1).abs() <= tol {
                        a
                    } else if (y - b.1).abs() <= tol {
                        b
                    } else {
                        (a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1), y)
                    }
                };
                hits.push((at(mid).0, at(lo), at(hi)));
            }
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        for interval in hits.chunks_exact(2) {
            let (l, r) = (interval[0], interval[1]);
            let mut quad = vec![l.1, r.1, r.2, l.2];
            quad.dedup_by(|a, b| (a.0 - b.0).dhypot(a.1 - b.1) <= tol);
            if quad.len() > 2
                && (quad[0].0 - quad.last().unwrap().0).dhypot(quad[0].1 - quad.last().unwrap().1)
                    <= tol
            {
                quad.pop();
            }
            if quad.len() >= 3 {
                out.push(quad);
            }
        }
    }
    out
}
