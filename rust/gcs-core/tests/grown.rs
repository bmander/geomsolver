//! **A body grown** (`std.rounds.Grown`): the points within `d` of a body, `{ p | distance(p,
//! within) <= d }` over `within := { c | c inside B }`, built exactly (`solid::grown`) as the body
//! and what lies within reach of each face, edge and corner glued to it, every convex corner the
//! ball's sector (a prism's turned, any other the ball cut back to its wedges' ends), every other a
//! concave one or a boss's foot, the prisms beside a concave edge cut back to its bisector, at a
//! boss's foot or a post's to a cone; shrunk read by the field and refused by name.  Held to
//! closed forms: Steiner's for a polytope, its concave edges' and corners' terms negative, Pappus's
//! for a band's rims and its foot.
use gcs_core::brep::geom::Surface;
use gcs_core::brep::props::volume;
use gcs_core::program::Elaborated;
use gcs_core::solid::Exact;
use gcs_core::solid::region::{route, Route};
use gcs_core::solid::MaterialField;
use std::f64::consts::PI;

use crate::common::{ent, text::solved};

/// A block 40 × 24 × 12 drawn on the front plane (x, z), standing 12 deep along y; a second one
/// 20 along x from it; an L of two steps whose inner edge is concave.
const BLOCKS: &str = "unit mm\nuse std\nuse std.solids (cut, union)\nuse std.rounds\nin std.front {\n\
    b0 := point\nb1 := point\nb2 := point\nb3 := point\n\
    fix((0, 0)) b0\nfix((40, 0)) b1\nfix((40, 24)) b2\nfix((0, 24)) b3\n\
    (south := line(b0, b1)) -> (east := line(b1, b2)) -> (north := line(b2, b3)) -> \
    (west := line(b3, b0)) -> close\n\
    outline := face(south, east, north, west)\n\
    c0 := point\nc1 := point\nc2 := point\nc3 := point\n\
    fix((60, 0)) c0\nfix((100, 0)) c1\nfix((100, 24)) c2\nfix((60, 24)) c3\n\
    (s2 := line(c0, c1)) -> (e2 := line(c1, c2)) -> (n2 := line(c2, c3)) -> (w2 := line(c3, c0)) -> close\n\
    beside := face(s2, e2, n2, w2)\n\
    l0 := point\nl1 := point\nl2 := point\nl3 := point\nl4 := point\nl5 := point\n\
    fix((0, 100)) l0\nfix((20, 100)) l1\nfix((20, 110)) l2\nfix((10, 110)) l3\nfix((10, 120)) l4\n\
    fix((0, 120)) l5\n\
    (ls := line(l0, l1)) -> (le := line(l1, l2)) -> (lt := line(l2, l3)) -> (lr := line(l3, l4)) -> \
    (ln := line(l4, l5)) -> (lw := line(l5, l0)) -> close\n\
    ell := face(ls, le, lt, lr, ln, lw)\n}\n\
    construction block := solid(std.solids.Prism(outline, from: -12mm, to: 0))\n\
    construction pair := solid(std.solids.Prism(outline, from: -12mm, to: 0))\nother := solid(std.solids.Prism(beside, from: -12mm, to: 0))\n\
    other union pair\n\
    construction step := solid(std.solids.Prism(ell, from: -12mm, to: 0))\n";

/// On the top plane: a post of radius 5 and 10 tall; a hex bar 6 to its corners and 8 tall; a
/// plate 40 square and 5 thick with a bore of radius 6 through it.
const TURNED: &str = "unit mm\nuse std\nuse std.solids (cut, union)\nuse std.rounds\nuse std.shapes\nin std.top {\n\
    o := point\nfix((0, 0)) o\nrim := radius(5mm) circle(center: o)\n\
    h := point\nfix((40, 0)) h\nhx := point\nfix((50, 0)) hx\nref := line(h, hx)\n\
    hexes := std.shapes.Polygon(h, ref, n: 6, r: 6mm, phase: 0deg)\n\
    hex := face(hexes.e)\n\
    p0 := point\np1 := point\np2 := point\np3 := point\n\
    fix((80, -20)) p0\nfix((120, -20)) p1\nfix((120, 20)) p2\nfix((80, 20)) p3\n\
    (ps := line(p0, p1)) -> (pe := line(p1, p2)) -> (pn := line(p2, p3)) -> (pw := line(p3, p0)) -> close\n\
    plate := face(ps, pe, pn, pw)\n\
    bc := point\nfix((100, 0)) bc\nbore := radius(6mm) circle(center: bc)\nhole := face(bore)\n}\n\
    construction post := solid(std.solids.Prism(face(rim), from: 0mm, to: 10mm))\n\
    construction bar := solid(std.solids.Prism(hex, from: 0mm, to: 8mm))\n\
    construction slab := solid(std.solids.Prism(plate, from: 0mm, to: 5mm))\n\
    drill := solid(std.solids.Prism(hole, from: -1mm, to: 6mm))\ndrill cut slab\n";

/// On the top plane, a slab 40 square and 10 thick four times over: a tray, a pocket 20 × 16 and
/// 4 deep cut into its top; a plinth, a boss 10 square standing 5 on it; a base, a post of radius
/// 5 standing 5 on it; a cup, a bore of radius 6 sunk 5 into it.
const STANDING: &str = "unit mm\nuse std\nuse std.solids (cut, union)\nuse std.rounds\nin std.top {\n\
    q0 := point\nq1 := point\nq2 := point\nq3 := point\n\
    fix((0, 0)) q0\nfix((40, 0)) q1\nfix((40, 40)) q2\nfix((0, 40)) q3\n\
    (qs := line(q0, q1)) -> (qe := line(q1, q2)) -> (qn := line(q2, q3)) -> (qw := line(q3, q0)) -> close\n\
    slab := face(qs, qe, qn, qw)\n\
    k0 := point\nk1 := point\nk2 := point\nk3 := point\n\
    fix((10, 12)) k0\nfix((30, 12)) k1\nfix((30, 28)) k2\nfix((10, 28)) k3\n\
    (ks := line(k0, k1)) -> (ke := line(k1, k2)) -> (kn := line(k2, k3)) -> (kw := line(k3, k0)) -> close\n\
    pocket := face(ks, ke, kn, kw)\n\
    m0 := point\nm1 := point\nm2 := point\nm3 := point\n\
    fix((15, 15)) m0\nfix((25, 15)) m1\nfix((25, 25)) m2\nfix((15, 25)) m3\n\
    (ms := line(m0, m1)) -> (me := line(m1, m2)) -> (mn := line(m2, m3)) -> (mw := line(m3, m0)) -> close\n\
    stud := face(ms, me, mn, mw)\n\
    o := point\nfix((20, 20)) o\nrim := radius(5mm) circle(center: o)\nlip := radius(6mm) circle(center: o)\n}\n\
    construction tray := solid(std.solids.Prism(slab, from: 0mm, to: 10mm))\n\
    cavity := solid(std.solids.Prism(pocket, from: 6mm, to: 11mm))\ncavity cut tray\n\
    construction plinth := solid(std.solids.Prism(slab, from: 0mm, to: 10mm))\n\
    boss := solid(std.solids.Prism(stud, from: 9mm, to: 15mm))\nboss union plinth\n\
    construction base := solid(std.solids.Prism(slab, from: 0mm, to: 10mm))\n\
    post := solid(std.solids.Prism(face(rim), from: 9mm, to: 15mm))\npost union base\n\
    construction cup := solid(std.solids.Prism(slab, from: 0mm, to: 10mm))\n\
    well := solid(std.solids.Prism(face(lip), from: 5mm, to: 11mm))\nwell cut cup\n";

/// `name` built as a body grown, exactly.
fn exact(e: &Elaborated, name: &str) -> std::rc::Rc<Exact> {
    let s = ent(e, name).i();
    let r = route(&e.sketch, s).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    match r {
        Route::Grown(Ok(_)) => {}
        Route::Grown(Err(why)) => panic!("`{name}`: {why}"),
        _ => panic!("`{name}` is not built as a body grown"),
    }
    e.sketch.exact_solid(s).unwrap_or_else(|m| panic!("`{name}`: {m}"))
}

/// Steiner's for a box `a × b × c` grown by `r`.
fn steiner(a: f64, b: f64, c: f64, r: f64) -> f64 {
    a * b * c + 2.0 * (a * b + b * c + c * a) * r + PI * r * r * (a + b + c) + 4.0 / 3.0 * PI * r.powi(3)
}

/// A block grown by 2 is its faces' prisms, its edges' quarter cylinders and its corners' eighths
/// of a ball glued to it: Steiner's volume, and six planes, twelve cylinders and eight spheres.
#[test]
fn a_block_grown_is_built_exactly() {
    let e = solved(&format!("{BLOCKS}g := std.rounds.Grown(block, d: 2mm)\n"));
    let x = exact(&e, "g.body");
    let (got, want) = (volume(&x.brep), steiner(40.0, 24.0, 12.0, 2.0));
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    let count = |k: fn(&Surface) -> bool| x.brep.faces().iter().filter(|f| k(&f.surface)).count();
    assert_eq!(count(|s| matches!(s, Surface::Plane(_))), 6);
    assert_eq!(count(|s| matches!(s, Surface::Cylinder(..))), 12);
    assert_eq!(count(|s| matches!(s, Surface::Sphere(..))), 8);
}

/// A post's band grows its radius, its rims are quarters of a torus (Pappus: the quarter disc's
/// centroid `4d/3π` out from the rim); a hex bar's corners are a prism's, the ball's sector between
/// two sides turned about the top's normal; a bore's band shrinks its radius, its rims' tori
/// within it.
#[test]
fn curved_and_slanted_faces_grown_are_built_exactly() {
    let e = solved(&format!("{TURNED}gp := std.rounds.Grown(post, d: 1mm)\ngb := std.rounds.Grown(bar, d: 1mm)\n\
                             gs := std.rounds.Grown(slab, d: 1mm)\n"));
    let d = 1.0;
    let quarter = PI * d * d / 4.0;
    let (r, h) = (5.0, 10.0);
    let post = PI * (r + d) * (r + d) * h + 2.0 * (PI * r * r * d + quarter * 2.0 * PI * (r + 4.0 * d / (3.0 * PI)));
    let s = 6.0;
    let (area, perimeter, tall) = (3.0 * 3f64.sqrt() / 2.0 * s * s, 6.0 * s, 8.0);
    // each edge's wedge its length times its turn times `d²/2`: the caps' a quarter turn, the
    // sides' a sixth
    let wedges = 12.0 * s * PI / 2.0 + 6.0 * tall * PI / 3.0;
    let bar = area * tall + (2.0 * area + perimeter * tall) * d + d * d / 2.0 * wedges + 4.0 / 3.0 * PI * d.powi(3);
    let (w, t, b) = (40.0, 5.0, 6.0);
    let slab = steiner(w, w, t, d) - PI * b * b * t - 2.0 * PI * b * b * d + PI * (b * b - (b - d) * (b - d)) * t
        + 2.0 * quarter * 2.0 * PI * (b - 4.0 * d / (3.0 * PI));
    for (name, want) in [("gp.body", post), ("gb.body", bar), ("gs.body", slab)] {
        let got = volume(&exact(&e, name).brep);
        assert!((got - want).abs() <= 1e-9 * want, "{name}: {got} against {want}");
    }
}

/// The tetrahedron on (3, 3, 3), (3, −3, −3), (−3, 3, −3), (−3, −3, 3) and the octahedron
/// |x| + |y| + |z| ≤ 10, each the half-spaces behind the planes through its faces' corners.
const POLYHEDRA: &str = "unit mm\nuse std\nuse std.rounds\n\
    a := point\nb := point\nc := point\nd := point\n\
    fix((3, 3, 3)) a\nfix((3, -3, -3)) b\nfix((-3, 3, -3)) c\nfix((-3, -3, 3)) d\n\
    ab := line(a, b)\nac := line(a, c)\nad := line(a, d)\nbc := line(b, c)\nbd := line(b, d)\n\
    fa := plane(u: bd, v: bc)\nfb := plane(u: ac, v: ad)\nfc := plane(u: ad, v: ab)\nfd := plane(u: ab, v: ac)\n\
    tetrahedron := solid({ p |\n  p distance(<= 0mm, along: n) fa\n  p distance(<= 0mm, along: n) fb\n\
      p distance(<= 0mm, along: n) fc\n  p distance(<= 0mm, along: n) fd\n})\n\
    xp := point\nxn := point\nyp := point\nyn := point\nzp := point\nzn := point\n\
    fix((10, 0, 0)) xp\nfix((-10, 0, 0)) xn\nfix((0, 10, 0)) yp\nfix((0, -10, 0)) yn\n\
    fix((0, 0, 10)) zp\nfix((0, 0, -10)) zn\n\
    pp := line(xp, yp)\npn := line(xp, yn)\nnp := line(xn, yp)\nnn := line(xn, yn)\n\
    pu := line(xp, zp)\npd := line(xp, zn)\nnu := line(xn, zp)\nnd := line(xn, zn)\n\
    o1 := plane(u: pp, v: pu)\no2 := plane(u: pd, v: pp)\no3 := plane(u: pu, v: pn)\no4 := plane(u: pn, v: pd)\n\
    o5 := plane(u: nu, v: np)\no6 := plane(u: np, v: nd)\no7 := plane(u: nn, v: nu)\no8 := plane(u: nd, v: nn)\n\
    octahedron := solid({ p |\n  p distance(<= 0mm, along: n) o1\n  p distance(<= 0mm, along: n) o2\n\
      p distance(<= 0mm, along: n) o3\n  p distance(<= 0mm, along: n) o4\n  p distance(<= 0mm, along: n) o5\n\
      p distance(<= 0mm, along: n) o6\n  p distance(<= 0mm, along: n) o7\n  p distance(<= 0mm, along: n) o8\n})\n";

/// **A convex corner that is no prism's is the ball cut back to its wedges' ends**: a tetrahedron
/// grown by 1 (brep-bench's offset/tetrahedron-grown, three faces at each corner, none square to
/// another) and an octahedron grown by 2 (four at each), each to Steiner's: `V + S d + ½ Σ ℓ (π −
/// θ) d² + 4π d³ / 3` over its edges' lengths `ℓ` and dihedral angles `θ` — its corners' sectors
/// one whole ball.
#[test]
fn convex_corners_of_any_faces_grown_are_built_exactly() {
    let e = solved(&format!("{POLYHEDRA}gt := std.rounds.Grown(tetrahedron, d: 1mm)\n\
                             go := std.rounds.Grown(octahedron, d: 2mm)\n"));
    let steiner = |v: f64, s: f64, edges: f64, length: f64, theta: f64, d: f64| {
        v + s * d + edges * length * (PI - theta) / 2.0 * d * d + 4.0 / 3.0 * PI * d.powi(3)
    };
    let tetrahedron = steiner(72.0, 72.0 * 3f64.sqrt(), 6.0, 6.0 * 2f64.sqrt(), (1f64 / 3.0).acos(), 1.0);
    assert!((tetrahedron - 249.53323018738044).abs() <= 1e-12 * tetrahedron, "the bench's closed form");
    let octahedron = steiner(4000.0 / 3.0, 400.0 * 3f64.sqrt(), 12.0, 10.0 * 2f64.sqrt(), (-1f64 / 3.0).acos(), 2.0);
    for (name, want, corners) in [("gt.body", tetrahedron, 4), ("go.body", octahedron, 6)] {
        let x = exact(&e, name);
        let got = volume(&x.brep);
        assert!((got - want).abs() <= 1e-9 * want, "{name}: {got} against {want}");
        let spheres = x.brep.faces().iter().filter(|f| matches!(f.surface, Surface::Sphere(..))).count();
        assert_eq!(spheres, corners, "{name}: a sector of the ball at each corner");
    }
}

/// A body in two pieces is grown piece by piece: twice Steiner's.  Its field reads the distance
/// from the nearer piece, where within both pieces at once is within neither.
#[test]
fn a_body_in_pieces_is_grown_piece_by_piece() {
    let e = solved(&format!("{BLOCKS}g := std.rounds.Grown(pair, d: 2mm)\n"));
    let want = 2.0 * steiner(40.0, 24.0, 12.0, 2.0);
    let got = volume(&exact(&e, "g.body").brep);
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    let field = MaterialField::read(&e.sketch, ent(&e, "g.body").i(), 1e-10).unwrap();
    // under each block's south face, within and beyond the reach
    for (p, inside) in [([20.0, 6.0, -1.9], true), ([80.0, 6.0, -1.9], true), ([20.0, 6.0, -2.1], false),
                        ([50.0, 6.0, 12.0], false), ([41.9, 6.0, 12.0], true)] {
        assert_eq!(field.side(p) < 0.0, inside, "{p:?}: {}", field.side(p));
    }
}

/// Beside a concave edge the two faces' prisms are cut back to its bisector, so each concave edge
/// of length `L` takes `d² L` (a square's): Steiner's edge term negative.  An L-block's step: at
/// each end of its inner edge the two wedges along the end face are cut back to the bisector too
/// (each losing `d³/3`), and no sector of the ball stands there.  A tray's pocket: its rim's corners
/// are the step's, its floor's three prisms meeting in a cube counted three times less three (`+d³`).
#[test]
fn concave_edges_grown_are_built_exactly() {
    let d = 1.0;
    let e = solved(&format!("{BLOCKS}gl := std.rounds.Grown(step, d: 1mm)\n"));
    // the L 80 round and 300 square, 12 deep: five convex edges along its depth and one
    // concave, five prism's corners and one concave at each end
    let step = 3600.0 + (2.0 * 300.0 + 80.0 * 12.0) * d + PI / 4.0 * (2.0 * 80.0 + 5.0 * 12.0) * d * d
        - 12.0 * d * d + (10.0 * PI / 6.0 - 4.0 / 3.0) * d.powi(3);
    let got = volume(&exact(&e, "gl.body").brep);
    assert!((got - step).abs() <= 1e-9 * step, "the step: {got} against {step}");
    let e = solved(&format!("{STANDING}gt := std.rounds.Grown(tray, d: 1mm)\n"));
    let (w, t, a, b, h) = (40.0, 10.0, 20.0, 16.0, 4.0);
    let rim = 2.0 * (a + b);
    let tray = w * w * t - a * b * h + (2.0 * (w * w + 2.0 * w * t) + rim * h) * d
        + PI / 4.0 * (4.0 * (2.0 * w + t) + rim) * d * d - (rim + 4.0 * h) * d * d
        + (8.0 * PI / 6.0 - 4.0 * 2.0 / 3.0 + 4.0) * d.powi(3);
    let got = volume(&exact(&e, "gt.body").brep);
    assert!((got - tray).abs() <= 1e-9 * tray, "the tray: {got} against {tray}");
}

/// Within a body with a concave edge no one face's side bounds the material, so its field reads
/// the body's own signed distance: at a convex corner of the step the edge's, never the plane's of
/// a face beside it; shrunk, at its inner corner the corner's.
#[test]
fn a_concave_bodys_field_reads_its_signed_distance() {
    let e = solved(&format!("{BLOCKS}gl := std.rounds.Grown(step, d: 1mm)\n"));
    let field = MaterialField::read(&e.sketch, ent(&e, "gl.body").i(), 1e-10).unwrap();
    // about the edge along y through (0, 100), beside a face, and in the step's inner corner
    for (p, want) in [([-0.8, 8.0, 99.2], 0.8f64.hypot(0.8)), ([-0.6, 8.0, 99.2], 1.0),
                      ([5.0, 8.0, 98.9], 1.1), ([10.8, 8.0, 111.5], 0.8), ([10.5, 8.0, 110.8], 0.5)] {
        let got = field.side(p);
        assert!((got - (want - 1.0)).abs() <= 1e-9, "{p:?}: {got} against {}", want - 1.0);
    }
    // shrunk, beyond it alike: within the step's inner corner, the corner's distance
    let e = solved(&format!("{BLOCKS}gs := std.rounds.Grown(step, d: -1mm)\n"));
    let field = MaterialField::read(&e.sketch, ent(&e, "gs.body").i(), 1e-10).unwrap();
    let (got, want) = (field.side([9.4, 8.0, 109.4]), 1.0 - 0.6 * 2f64.sqrt());
    assert!((got - want).abs() <= 1e-9, "{got} against {want}");
}

/// A boss's foot: where its vertical edge stands on the plate between two concave ones, the edge's
/// wedge is cut back to the cone `z = r` about it and the plate's prism keeps the rest, so each
/// corner gives up the quarter cylinder over `d` the plate's prism and the wedge would both hold
/// (`−πd³/4`: the wedge loses its triangle `d²/2` turned a quarter about its centroid `2d/3` out,
/// `πd³/6`, and the plate's prism the quarter disc over `d` less that triangle turned about its
/// centroid `d/3` out, `πd³/12`), as each foot edge gives up its square: Steiner's, its concave
/// terms negative.  A post's foot: the band and the plate's prism meet in the cone `z = r − R`,
/// holding the square `d × d` about the foot once (Pappus: `2π(R + d/2) d²` less); a bore's floor
/// alike, the cone opening down (`2π(R − d/2) d²`).
#[test]
fn feet_grown_are_built_exactly() {
    let e = solved(&format!("{STANDING}gp := std.rounds.Grown(plinth, d: 1mm)\ngb := std.rounds.Grown(base, d: 1mm)\n\
                             gc := std.rounds.Grown(cup, d: 1mm)\n"));
    let (d, a, t) = (1.0, 40.0, 10.0);
    let quarter = PI * d * d / 4.0;
    // the boss 10 square and 5 tall: its top's face, edges and corners, its walls, and at its foot
    // four edges of 10 and four corners
    let (s, h) = (10.0, 5.0);
    let plinth = steiner(a, a, t, d) + s * s * h + 4.0 * s * h * d + quarter * (4.0 * s + 4.0 * h)
        + PI / 6.0 * d.powi(3) * 4.0 - 4.0 * s * d * d - PI / 4.0 * d.powi(3) * 4.0;
    // the post of radius 5 and 5 tall: its band, its top and its rim's torus
    let r = 5.0;
    let base = steiner(a, a, t, d) + PI * r * r * h + PI * ((r + d) * (r + d) - r * r) * h
        + quarter * 2.0 * PI * (r + 4.0 * d / (3.0 * PI)) - 2.0 * PI * (r + d / 2.0) * d * d;
    // the bore of radius 6 and 5 deep: its floor's face for the top's disc, its band, its rim
    let r = 6.0;
    let cup = steiner(a, a, t, d) - PI * r * r * h + PI * (r * r - (r - d) * (r - d)) * h
        + quarter * 2.0 * PI * (r - 4.0 * d / (3.0 * PI)) - 2.0 * PI * (r - d / 2.0) * d * d;
    for (name, want) in [("gp.body", plinth), ("gb.body", base), ("gc.body", cup)] {
        let got = volume(&exact(&e, name).brep);
        assert!((got - want).abs() <= 1e-9 * want, "{name}: {got} against {want}");
    }
}

/// A body grown is built whatever its faces: a pocket narrower than twice the reach (grown shut),
/// a post no taller than it over its foot, and a body shrunk.  At nothing it is the body.
#[test]
fn what_the_pieces_refused_is_built() {
    // a pocket grown shut, and a post grown past a band shorter than the reach between its feet:
    // the kernel's offsets build each, held to the field
    let e = solved(&format!("{STANDING}gn := std.rounds.Grown(tray, d: 9mm)\ngs := std.rounds.Grown(base, d: 6mm)\n"));
    for name in ["gn.body", "gs.body"] {
        let r = route(&e.sketch, ent(&e, name).i()).unwrap();
        if let Route::Grown(Err(why)) = r { panic!("`{name}`: {why}") }
        e.sketch.exact_solid(ent(&e, name).i()).unwrap_or_else(|why| panic!("`{name}`: {why}"));
    }
    let e = solved(&format!("{BLOCKS}z := std.rounds.Grown(block, d: 0mm)\n"));
    let z = e.sketch.exact_solid(ent(&e, "z.body").i()).unwrap();
    let (got, want) = (volume(&z.brep), 40.0 * 24.0 * 12.0);
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    // a body shrunk is a sealed shell's cavity, built as one (`solid::shelled`): the post of radius 5
    // and height 10 shrunk by 1, the one of radius 4 and height 8
    let e = solved(&format!("{TURNED}sp := std.rounds.Grown(post, d: -1mm)\n"));
    let sp = e.sketch.exact_solid(ent(&e, "sp.body").i()).unwrap_or_else(|why| panic!("`sp.body`: {why}"));
    let (got, want) = (volume(&sp.brep), PI * 16.0 * 8.0);
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
}

/// A prism drawn far from its plane's origin is read within a box of its own size (its profile's
/// box carried by its frame), not within the disc about the origin reaching it.
#[test]
fn a_prism_far_from_its_planes_origin_has_its_own_box() {
    let e = solved("unit mm\nuse std\nuse std.solids (cut, union)\nuse std.rounds\nin std.front {\n\
        b0 := point\nb1 := point\nb2 := point\nb3 := point\n\
        fix((1000, 1000)) b0\nfix((1040, 1000)) b1\nfix((1040, 1024)) b2\nfix((1000, 1024)) b3\n\
        (s := line(b0, b1)) -> (e := line(b1, b2)) -> (n := line(b2, b3)) -> (w := line(b3, b0)) -> close\n\
        outline := face(s, e, n, w)\n}\nblock := solid(std.solids.Prism(outline, from: -12mm, to: 0))\n");
    let field = MaterialField::read(&e.sketch, ent(&e, "block").i(), 1e-10).unwrap();
    let b = field.support_bounds().unwrap().expect("a box");
    let size: Vec<f64> = b.iter().map(|x| x.bounds()[1] - x.bounds()[0]).collect();
    for (k, want) in [40.0, 12.0, 24.0].into_iter().enumerate() {
        assert!(size[k] <= want + 1e-6, "{size:?}");
    }
}

/// **A cone grown about its tip** (brep-bench's offset/cone-grown): the apex is a point of the
/// cone's face no edge holds, and past it the face's own sheet is nearest there, so the field reads
/// the distance from the apex (`BodyFaces::past_apex`) — it once read none, the nearest point's
/// steps swinging across the axis — and agrees with the kernel's offset, built to its closed form:
/// `πR²H/3 + π(R² + RL)d + π(H + R(π − β))d² + 4πd³/3`.
#[test]
fn a_cone_grown_about_its_tip_is_built_exactly() {
    let e = solved("unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids\nuse std.rounds\nin std.front {\n  o := point\n  \
        rim := point hint((3, 0))\n  apex := point hint((0, 4))\n  \
        half := horizontal line(o, rim) -> line(rim, apex) -> vertical line(apex, o) -> close\n  \
        fix((0, 0)) o\n  o distance(3) rim\n  o distance(4) apex\n}\n\
        cone := solid(std.solids.Revolution(half, about: std.z))\ngrown := std.rounds.Grown(cone, d: 1mm)\n");
    let (r, h, l, d, beta) = (3.0, 4.0, 5.0, 1.0, (4.0f64 / 3.0).atan());
    let want = PI * r * r * h / 3.0 + PI * (r * r + r * l) * d + PI * (h + r * (PI - beta)) * d * d
        + 4.0 * PI * d.powi(3) / 3.0;
    let got = volume(&exact(&e, "grown.body").brep);
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    // above the tip, within the ball about it and beyond the cone's grown sheet
    let field = MaterialField::read(&e.sketch, ent(&e, "grown.body").i(), 1e-10).unwrap();
    let p: [f64; 3] = [-0.122914, -0.755438, 4.6025];
    let to_apex = (p[0] * p[0] + p[1] * p[1] + (p[2] - 4.0) * (p[2] - 4.0)).sqrt();
    assert!((field.side(p) - (to_apex - d)).abs() <= 1e-9, "{} against {}", field.side(p), to_apex - d);
}

/// **A cylinder cut aslant grown past its ellipse's curvature** (brep-bench's
/// offset/slant-cut-cylinder-grown-by-four): a point 4 from the ellipse where the cylinder of
/// radius 3 meets the slanted plane is nearest the ellipse, and the field's steps onto the
/// cylinder's tangent plane, each at the last, once swung farther round it and read none; kept as
/// cuts once they do not settle (the conditions convex), they reach it.  Built by the kernel's
/// offset to Steiner's with the ellipse's term `J` read by quadrature.
#[test]
fn a_cylinder_cut_aslant_grown_past_its_curvature_is_built_exactly() {
    let e = solved("unit mm\nuse std\nuse std.sets\nuse std.rounds\no := point\nfix((0, 0, 0)) o\n\
        up := point\nfix((0, 0, 1)) up\nz_axis := line(o, up)\nlean := axis hint(dir: (-0.5, 0, 0.87))\n\
        lean perpendicular std.y\nlean angle(45deg, about: std.y) std.z\ncut_cylinder := solid({ p |\n  \
        p in std.sets.Cylinder(z_axis, r: 3mm)\n  p distance(>= -10mm, along: n) std.top\n  \
        p in std.sets.HalfSpace(o, lean, d: 0mm)\n})\ngrown := std.rounds.Grown(cut_cylinder, d: 4mm)\n");
    let (a, d, n) = (PI / 4.0, 4.0, 4096);
    let j = (0..n).map(|k| {
        let phi = 2.0 * PI * k as f64 / n as f64;
        (-a.sin() * phi.cos()).acos() * 3.0 * (1.0 + a.tan().powi(2) * phi.sin().powi(2)).sqrt()
    }).sum::<f64>() * 2.0 * PI / n as f64;
    let (v0, s0, m) = (90.0 * PI, 69.0 * PI + 9.0 * PI / a.cos(), 10.0 * PI + 1.5 * PI * PI + j / 2.0);
    let want = v0 + s0 * d + m * d * d + 4.0 * PI * d.powi(3) / 3.0;
    let got = volume(&exact(&e, "grown.body").brep);
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    let field = MaterialField::read(&e.sketch, ent(&e, "grown.body").i(), 1e-10).unwrap();
    let v = field.side([6.800641, -0.441038, 3.929878]);
    assert!((v + 0.072066840388743).abs() <= 1e-6, "{v}");
}

/// **A body shrunk is rounded between the faces it lines** ([0.271], `shelled::face_names`): the
/// block 40 × 24 × 12 shrunk by 2, a block 36 × 20 × 8, one upright of it rounded to 3 by the names
/// the block's own walls have.  Its faces had none, and a round between them was refused.
#[test]
fn a_body_shrunk_is_rounded_between_the_faces_it_lines() {
    let blocks = BLOCKS.replace("use std.rounds\n", "use std.rounds\nuse std.rounds (round)\n");
    let e = solved(&format!("{blocks}inner := std.rounds.Grown(block, d: -2mm)\n\
        room := solid(inner.body)\n\
        room.inner.body.south round(r: 3mm) room.inner.body.west\n"));
    let s = e.sketch.exact_solid(ent(&e, "room").i()).unwrap();
    let got = volume(&s.brep) / s.mm.powi(3);
    let want = 36.0 * 20.0 * 8.0 - 9.0 * (1.0 - PI / 4.0) * 8.0;
    assert!((got - want).abs() < 1e-9 * want, "{got} against {want}");
}

/// **A body shrunk is one whichever of its conditions is written first** (P2): the two sets of
/// `std.rounds.Grown` written out, the distance before the membership, came out read point by
/// point under one name, so a round over its faces made nothing.
#[test]
fn a_body_shrunk_is_the_same_whichever_condition_is_first() {
    let of = |set: &str| {
        let e = solved(&format!("{BLOCKS}beyond := {{ c | c not in block }}\n\
            kept := {{ p | {set} }}\nroom := solid(kept)\n"));
        let room = ent(&e, "room").i();
        let s = e.sketch.exact_solid(room).unwrap();
        let v = volume(&s.brep) / s.mm.powi(3);
        assert!((v - 36.0 * 20.0 * 8.0).abs() < 1e-9 * v, "{set}: {v}");
        gcs_core::solid::faces::face_paths(&e.sketch, room).iter().map(|f| f.text())
            .collect::<Vec<_>>()
    };
    let names = of("p in block; distance(p, beyond) >= 2mm");
    assert!(names.iter().any(|n| n == "south"), "{names:?}");
    assert_eq!(of("distance(p, beyond) >= 2mm; p in block"), names);
}
