//! **An edge that turns from convex to concave along its length** (#1975): two walls that pass
//! through each other's tangent plane where they meet.  Read as it is at its middle, an edge gave the
//! distance its sign all along, wrong past the turn.  A mitred elbow has one: two rods of one radius
//! cut at the plane that halves their bend meet in an ellipse, convex round the outside of the bend
//! and concave in its throat.  A Boolean parts it where it turns, the two walls touching there, so an
//! elbow united here has no such edge; one given by a file has the ellipse whole, as another system
//! writes it.  A loft's edge turns too, where a wall twists through the one beside it.
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::rng::Rng;
use gcs_core::solid::faces::BodyFaces;
use gcs_core::solid::MaterialField;
use gcs_core::space::{add, cross, dot, norm, scale, sub};
use std::f64::consts::PI;
use std::fmt::Write;

use crate::body_sides::inside;
use crate::common::{ent, linked::{linked_with, solving}, text::solved};
use crate::grown_leaning::{held_to, least, meshed};

type V = [f64; 3];
const R: f64 = 10.0;
const LONG: f64 = 30.0;

fn unit(v: V) -> V { scale(v, 1.0 / norm(v)) }

/// Two rods of radius `R`, one coming along x to the origin and one going on `LONG` from there, turned
/// up toward z by `bend` (radians), cut where they meet at the plane halving the bend.  Its file has
/// the mitre's one vertex at the turn `from` about it, and so the edge's middle across from there.
#[derive(Clone, Copy)]
struct Elbow { bend: f64, from: f64 }

impl Elbow {
    fn of(degrees: f64) -> Elbow { Elbow { bend: degrees.to_radians(), from: 0.5 * PI } }

    /// The way each rod goes from the mitre.
    fn arms(&self) -> [V; 2] { [[-1.0, 0.0, 0.0], [self.bend.cos(), 0.0, self.bend.sin()]] }

    /// The mitre's ellipse at the turn `t` about it: its throat at a quarter turn, its outside at
    /// three, and its two places where the walls are tangent at none and a half.
    fn mitre(&self, t: f64) -> V {
        let (sin, cos) = (0.5 * self.bend).sin_cos();
        [-R * t.sin() * sin / cos, R * t.cos(), R * t.sin()]
    }

    /// The way out at the mitre's point `at`, between the two walls' normals, `f` of it the first's.
    fn out(&self, at: V, f: f64) -> V {
        let [a, b] = self.arms().map(|a| unit(sub(at, scale(a, dot(at, a)))));
        unit(add(scale(a, f), scale(b, 1.0 - f)))
    }

    /// The signed distance from it: the least from each wall's own foot and each end's, in closed
    /// form where that is on the boundary, and from the mitre, searched for along it.
    fn distance(&self, p: V) -> f64 {
        let arms = self.arms();
        let halving = unit(sub(arms[1], arms[0]));
        // (in two stretches past each other, so its nearest place is within one)
        let mut d = [[-1.0, 4.0], [3.0, 6.0]].map(|over| least(p, [over], 400, &|[t]| Some(self.mitre(t))))
            .into_iter().fold(f64::INFINITY, f64::min);
        let mut within = false;
        for (a, way) in arms.into_iter().zip([-1.0, 1.0]) {
            let s = dot(p, a);
            let w = sub(p, scale(a, s));
            let r = norm(w);
            // (from the axis every way is as near)
            let out = if r > 0.0 { scale(w, 1.0 / r) } else { [0.0, 1.0, 0.0] };
            let at = |r: f64, s: f64| add(scale(a, s), scale(out, r));
            for foot in [at(R, s.min(LONG)), at(r.min(R), LONG)] {
                if way * dot(foot, halving) >= 0.0 { d = d.min(norm(sub(p, foot))) }
            }
            within |= r <= R && s <= LONG && way * dot(p, halving) >= 0.0;
        }
        if within { -d } else { d }
    }

    /// The document of the elbow as two rods united.
    fn united(&self) -> String {
        let ([_, [bx, _, bz]], [wx, _, wz]) = (self.arms(), self.mitre(0.5 * PI));
        format!("unit mm\nuse std\nuse std.solids (union)\nuse std.sets\n\
            o := fix((0, 0, 0)) point\npa := fix((-30, 0, 0)) point\npb := fix(({}, 0, {})) point\n\
            py := fix((0, 10, 0)) point\npw := fix(({wx}, 0, {wz})) point\n\
            la := line(o, pa)\nlb := line(o, pb)\nlu := line(o, py)\nlw := line(o, pw)\n\
            m := plane(u: lu, v: lw)\n\
            part := solid({{ q | q in std.sets.Cylinder(la, r: 10mm); q distance(<= 0mm, along: n) m; \
            o distance(<= 30mm, along: la) q }})\n\
            b := solid({{ q | q in std.sets.Cylinder(lb, r: 10mm); q distance(>= 0mm, along: n) m; \
            o distance(<= 30mm, along: lb) q }})\nb union part\n", LONG * bx, LONG * bz)
    }

    /// The elbow as a file: its walls and its ends, and five edges, each wall's seam from the mitre's
    /// vertex.
    fn file(&self) -> String {
        let mut f = File::default();
        let ([_, b], start) = (self.arms(), self.mitre(self.from));
        let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        // (the way out of each wall there, and the throat's way, the ellipse's long one)
        let [ra, rb] = [x, b].map(|a| unit(sub(start, scale(a, dot(start, a)))));
        let throat = self.mitre(0.5 * PI);
        let (ea, eb) = (scale(x, -LONG), scale(b, LONG));
        let ends = [start, add(ea, scale(ra, R)), add(eb, scale(rb, R))];
        let [v, va, vb] = ends.map(|p| {
            let p = f.triple("CARTESIAN_POINT", p);
            f.put(format!("VERTEX_POINT('',#{p})"))
        });
        let at = f.axes([0.0; 3], unit(cross(throat, scale(y, -1.0))), throat);
        let c = f.put(format!("ELLIPSE('',#{at},{:.15E},{R:.15E})", norm(throat)));
        let mitre = f.edge(v, v, c);
        let [ca, cb] = [(ea, x, ra, va), (eb, b, rb, vb)].map(|(o, a, r, v)| {
            let at = f.axes(o, a, r);
            let c = f.put(format!("CIRCLE('',#{at},{R:.15E})"));
            f.edge(v, v, c)
        });
        let [sa, sb] = [(1, 0, va, v), (0, 2, v, vb)].map(|(i, j, from, to)| {
            let o = f.triple("CARTESIAN_POINT", ends[i]);
            let d = f.triple("DIRECTION", unit(sub(ends[j], ends[i])));
            let d = f.put(format!("VECTOR('',#{d},1.)"));
            let c = f.put(format!("LINE('',#{o},#{d})"));
            f.edge(from, to, c)
        });
        let at = f.axes([0.0; 3], x, ra);
        let wall = f.put(format!("CYLINDRICAL_SURFACE('',#{at},{R:.15E})"));
        let first = f.face(wall, &[(ca, true), (sa, true), (mitre, false), (sa, false)]);
        let at = f.axes([0.0; 3], b, rb);
        let wall = f.put(format!("CYLINDRICAL_SURFACE('',#{at},{R:.15E})"));
        let second = f.face(wall, &[(mitre, true), (sb, true), (cb, false), (sb, false)]);
        let at = f.axes(ea, scale(x, -1.0), z);
        let flat = f.put(format!("PLANE('',#{at})"));
        let low = f.face(flat, &[(ca, false)]);
        let at = f.axes(eb, b, rb);
        let flat = f.put(format!("PLANE('',#{at})"));
        let high = f.face(flat, &[(cb, true)]);
        f.written(&[first, second, low, high])
    }

    /// The document of the elbow given by that file, and `rest` of it.
    fn given(&self, rest: &str) -> Elaborated {
        let (p, diags) = linked_with(
            &format!("unit mm\nuse std\nuse std.rounds\nuse elbow\npart := solid(elbow)\n{rest}"),
            &|name| (name == "elbow").then(|| self.file()));
        assert!(diags.is_empty(), "{diags:?}");
        solving(elaborate(&p))
    }
}

/// A STEP file as it is written, a line an entity.
#[derive(Default)]
struct File { data: String, n: usize }

impl File {
    fn put(&mut self, entity: String) -> usize {
        self.n += 1;
        writeln!(self.data, "#{}={entity};", self.n).unwrap();
        self.n
    }
    fn triple(&mut self, kind: &str, [x, y, z]: V) -> usize {
        self.put(format!("{kind}('',({x:.15E},{y:.15E},{z:.15E}))"))
    }
    fn axes(&mut self, o: V, z: V, x: V) -> usize {
        let (o, z) = (self.triple("CARTESIAN_POINT", o), self.triple("DIRECTION", z));
        let x = self.triple("DIRECTION", unit(x));
        self.put(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }
    fn edge(&mut self, from: usize, to: usize, curve: usize) -> usize {
        self.put(format!("EDGE_CURVE('',#{from},#{to},#{curve},.T.)"))
    }
    fn face(&mut self, surface: usize, edges: &[(usize, bool)]) -> usize {
        let uses: Vec<String> = edges.iter().map(|&(e, along)| {
            let way = if along { "T" } else { "F" };
            format!("#{}", self.put(format!("ORIENTED_EDGE('',*,*,#{e},.{way}.)")))
        }).collect();
        let l = self.put(format!("EDGE_LOOP('',({}))", uses.join(",")));
        let b = self.put(format!("FACE_OUTER_BOUND('',#{l},.T.)"));
        self.put(format!("ADVANCED_FACE('',(#{b}),#{surface},.T.)"))
    }
    /// The file of the one solid these faces shut in, in millimetres.
    fn written(mut self, faces: &[usize]) -> String {
        let faces: Vec<String> = faces.iter().map(|f| format!("#{f}")).collect();
        let shell = self.put(format!("CLOSED_SHELL('',({}))", faces.join(",")));
        let solid = self.put(format!("MANIFOLD_SOLID_BREP('',#{shell})"));
        let at = self.axes([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let [mm, rad, sr] = ["LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.)",
            "NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.)",
            "NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT()"].map(|u| self.put(format!("({u})")));
        let tol = self.put(format!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#{mm},\
            'distance_accuracy_value','')"));
        let about = self.put(format!("(GEOMETRIC_REPRESENTATION_CONTEXT(3) \
            GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{tol})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{mm},#{rad},#{sr})) \
            REPRESENTATION_CONTEXT('',''))"));
        let shape = self.put(format!("ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{at},#{solid}),#{about})"));
        let app = self.put("APPLICATION_CONTEXT('automotive design')".into());
        let to = self.put(format!("PRODUCT_CONTEXT('',#{app},'mechanical')"));
        let part = self.put(format!("PRODUCT('elbow','elbow','',(#{to}))"));
        let form = self.put(format!("PRODUCT_DEFINITION_FORMATION('','',#{part})"));
        let to = self.put(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"));
        let part = self.put(format!("PRODUCT_DEFINITION('design','',#{form},#{to})"));
        let of = self.put(format!("PRODUCT_DEFINITION_SHAPE('','',#{part})"));
        self.put(format!("SHAPE_DEFINITION_REPRESENTATION(#{of},#{shape})"));
        format!("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n\
            FILE_NAME('elbow','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\n\
            DATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n", self.data)
    }
}

/// Which edges of `body` turn: its two faces' normals, taken in order, turning one way about it
/// somewhere along it and the other way elsewhere.
fn turning(body: &BodyFaces) -> Vec<u32> {
    let (b, ..) = body.brep();
    (0..b.edges().len() as u32).filter(|&e| {
        let [fa, fb] = *body.faces_of(e) else { return false };
        let at = |k: usize| body.along(e, k as f64 / 64.0);
        let turn = |k: usize| {
            let x = at(k);
            dot(cross(body.normal(fa, x), body.normal(fb, x)), sub(at(k + 1), x))
        };
        let turns: Vec<f64> = (0..64).map(turn).collect();
        turns.iter().any(|&t| t > 1e-4) && turns.iter().any(|&t| t < -1e-4)
    }).collect()
}

/// `body` held to the signed distance `want` at `p`, by the distance and by its reading, whose
/// gradient goes back to the nearest point.
fn held(body: &BodyFaces, says: &str, p: V, want: f64) {
    let (got, _) = body.signed_distance(p);
    assert!((got - want).abs() <= 1e-7, "{says}: {got} at {p:?}, not {want}");
    let (v, g) = body.reading(p);
    assert!(v == got && (norm(g) - 1.0).abs() < 1e-9, "{says}: {v} by {g:?} at {p:?}");
    let (back, _) = body.signed_distance(sub(p, scale(g, v)));
    assert!(back.abs() <= 1e-7, "{says}: {back} at the nearest point to {p:?}");
}

/// The elbow's points held all round its mitre, as the file has it and as it is united here: out
/// from it between its walls' normals, and in, and any way off it, from a thousandth to six off it
/// and as near as that to the two places it turns at.
#[test]
fn a_mitre_is_read_on_its_side_past_where_it_turns() {
    for bend in [90.0, 30.0, 140.0] {
        let c = Elbow::of(bend);
        for (e, name, turns) in [(c.given(""), "given", 1), (solved(&c.united()), "united", 0)] {
            let says = format!("an elbow of {bend} {name}");
            let body = BodyFaces::whole(&e.sketch, ent(&e, "part").i()).unwrap();
            assert_eq!(turning(&body).len(), turns, "{says}");
            let mut rng = Rng::new(1975);
            let mut signs = [0; 2];
            for k in 0..1200 {
                // (a third of them about a turn, from a ten-thousandth of a radian off it)
                let near = 10f64.powf(rng.uniform(-4.0, -0.5)) * [1.0, -1.0][k / 3 % 2];
                let t = if k % 3 == 0 { [0.0, PI][k / 6 % 2] + near } else { rng.uniform(0.0, 2.0 * PI) };
                let (at, r) = (c.mitre(t), 10f64.powf(rng.uniform(-3.0, 0.78)));
                let off = match k % 4 {
                    0 => unit(std::array::from_fn(|_| rng.uniform(-1.0, 1.0))),
                    // (in from the throat and out from the outside the mitre is the nearest there is)
                    _ => scale(c.out(at, rng.uniform(0.02, 0.98)), -t.sin().signum()),
                };
                let p = add(at, scale(off, r));
                let want = c.distance(p);
                if want.abs() < 1e-5 { continue }
                if k % 4 > 0 && (want.abs() - r).abs() < 1e-9 { signs[usize::from(want > 0.0)] += 1 }
                held(&body, &says, p, want);
            }
            assert!(signs.iter().all(|&n| n > 100), "{says}: {signs:?} nearest the mitre");
        }
    }
}

/// The elbow given with its mitre's vertex in the throat, on the outside and where it turns, so that
/// its edge is concave, convex and neither at its middle.
fn about_the_middle() -> [Elbow; 3] { [1.5 * PI, 0.5 * PI, 0.0].map(|from| Elbow { from, ..Elbow::of(90.0) }) }

/// Those elbows grown or shrunk by `d`, each meshed from its field to the volume of the elbow built
/// so, `at` its vertex where the kernel builds it: its field and its faces held to the distance.
fn grown(d: f64, at: usize) {
    let all = about_the_middle();
    let rest = format!("big := std.rounds.Grown(part, d: {d}mm)\n");
    let far = |p: V| all[at].distance(p);
    let want = held_to(&all[at].given(&rest), &format!("an elbow by {d}"), d, 400, &far, &far);
    for c in all {
        let says = format!("an elbow by {d}, its vertex at {}", c.from);
        let got = meshed(&c.given(&rest), &says);
        assert!((got - want).abs() <= 5e-3 * want, "{says}: {got} against {want}");
    }
}

/// Read by the edge's middle, a field had a pocket of nothing in the throat and no mesh closed.
#[test]
fn a_mitred_elbow_is_grown_wherever_its_edge_has_its_middle() { grown(1.0, 1) }

/// And its walls, taken to meet convex all round, were the two cylinders' common part: the shrunk
/// body was meshed in a ball about the mitre, closed and its two ends missing.
#[test]
fn a_mitred_elbow_is_shrunk_wherever_its_edge_has_its_middle() { grown(-1.0, 0) }

/// What is said of the body's shape from its edges: an elbow is not convex, its walls are no one
/// convex solid's from either side, and the material's angle at the mitre is over a half turn in the
/// throat and under one outside it.
#[test]
fn a_turning_edge_is_neither_convex_nor_concave() {
    for c in about_the_middle() {
        let e = c.given("");
        let body = BodyFaces::whole(&e.sketch, ent(&e, "part").i()).unwrap();
        let says = format!("the vertex at {}", c.from);
        let [edge] = turning(&body)[..] else { panic!("{says}") };
        for k in 0..body.brep().0.edges().len() as u32 { assert_eq!(body.turns(k), k == edge, "{says}: {k}") }
        assert!(!body.is_convex(), "{says}");
        let walls = body.faces_of(edge).to_vec();
        for beyond in [false, true] { assert_eq!(body.bulging(&walls, true, beyond), None, "{says}") }
        let r = inside(&c.given("big := std.rounds.Grown(part, d: -1mm)\n"));
        assert_eq!(r.convex_pieces(), None, "{says}");
        for (t, over) in [(0.5 * PI, 0.5 * PI), (1.5 * PI, -0.5 * PI)] {
            let got = body.angle(&[edge], c.mitre(t)).unwrap_or_else(|| panic!("{says}: no angle at {t}"));
            assert!((got - PI - over).abs() <= 1e-9, "{says}: {got} at {t}");
        }
    }
}

/// A set of points kept by how deep in the elbow they are, and by how far off it, in a block about
/// its throat.
#[test]
fn points_are_kept_by_their_distance_from_a_mitred_elbow() {
    let c = Elbow::of(90.0);
    let e = c.given("use std.solids\nin std.top {\n  \
        loop := step(u: 2mm, v: -12mm) (r := line) -> step(v: 12mm) (b := line) ->\n    \
        step(u: -16mm) (l := line) -> step(v: -12mm) (f := line) -> close\n}\n\
        block := solid(std.solids.Prism(face(loop), from: -2mm, to: 16mm))\n\
        beyond := { c | c not in part }\nwithin := { c | c in part }\n\
        deep := solid({ p | p in block; distance(p, beyond) >= 2mm })\n\
        clear := solid({ p | p in block; distance(p, within) >= 2mm })\n");
    let fields = ["deep", "clear"].map(|name| MaterialField::read(&e.sketch, ent(&e, name).i(), 1e-10).unwrap());
    let mut rng = Rng::new(1975);
    let mut kept = [0; 2];
    for _ in 0..3000 {
        let p = [rng.uniform(-15.0, 1.0), rng.uniform(-11.0, 11.0), rng.uniform(-1.0, 15.0)];
        let d = c.distance(p);
        for (k, want) in [-d - 2.0, d - 2.0].into_iter().enumerate() {
            if want.abs() < 1e-5 { continue }
            kept[k] += usize::from(want > 0.0);
            let got = fields[k].side(p);
            assert!(got * want < 0.0, "{}: {got} at {p:?}, {d} off the elbow", ["deep", "clear"][k]);
        }
    }
    assert!(kept.iter().all(|&n| n > 300), "{kept:?}");
}

/// A block lofted from one end to the other, its top in two: one half flat, the other falling away
/// from it at the first end and rising at the last.  The edge between them, one line, is convex to
/// a third along and concave from there.  Each of its walls ends there, so its foot is on the edge
/// itself and it has the point on its own side.
#[test]
fn a_wall_twisted_through_its_neighbours_plane_is_read_on_its_side() {
    let ends = [("a", -3.0), ("b", 6.0)].map(|(n, z)| {
        let at = [[-15.0, -15.0], [15.0, -15.0], [15.0, z], [0.0, 0.0], [-15.0, 0.0]];
        (0..5).map(|k| format!("  {n}{k} := fix(({}mm, {}mm)) point\n", at[k][0], at[k][1])).collect::<String>()
    });
    let e = solved(&format!("unit mm\nuse std\nuse std.stations\nlast := plane\n\
        fix(origin == (0mm, 30mm, 0mm)) last\nfix(dir == (1, 0, 0)) last.u\nfix(dir == (0, 0, 1)) last.v\n\
        in std.front {{\n{}}}\nin last {{\n{}}}\nfa := face(a0, a1, a2, a3, a4, -> close)\n\
        fb := face(b0, b1, b2, b3, b4, -> close)\nparam s: Scalar over (0, 1)\n\
        part := solid({{ p | some s: p in std.stations.Ruled(fa, fb).f at s }})\n", ends[0], ends[1]));
    let body = BodyFaces::whole(&e.sketch, ent(&e, "part").i()).unwrap();
    assert_eq!(turning(&body).len(), 1);
    let rise = |y: f64| (0.3 * y - 3.0) / 15.0;
    // the top's two halves and its two ends' faces: the rest is farther from every point asked
    let distance = |p: V| {
        let d = [
            least(p, [[-15.0, 0.0], [0.0, 30.0]], 60, &|[x, y]| Some([x, y, 0.0])),
            least(p, [[0.0, 15.0], [0.0, 30.0]], 60, &|[x, y]| Some([x, y, rise(y) * x])),
        ].into_iter().fold(f64::INFINITY, f64::min);
        if p[2] < p[0].max(0.0) * rise(p[1]) { -d } else { d }
    };
    let mut rng = Rng::new(1975);
    for _ in 0..600 {
        let (y, r) = (rng.uniform(4.0, 26.0), 10f64.powf(rng.uniform(-3.0, 0.5)));
        let (flat, twisted) = ([0.0, 0.0, 1.0], unit([-rise(y), 0.0, 1.0]));
        let f = rng.uniform(0.02, 0.98);
        let out = unit(add(scale(flat, f), scale(twisted, 1.0 - f)));
        let p = add([0.0, y, 0.0], scale(out, if y < 10.0 { r } else { -r }));
        let want = distance(p);
        let (got, _) = body.signed_distance(p);
        assert!((got - want).abs() <= 1e-6, "{got} at {p:?}, not {want}");
    }
}
