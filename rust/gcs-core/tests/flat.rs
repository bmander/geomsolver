//! **Parts cut from sheet, written as flat outlines** (#1393, `solventc --flat`): which parts are
//! flat, each outline exact, and the DXF file read back by a reader written here from the format's
//! own reference, so nothing of the writer is asked whether it wrote well.

use crate::common::text::solved;
use gcs_core::brep::affine::Affine;
use gcs_core::brep::build::{prism, Profile, ProfileEdge};
use gcs_core::brep::geom::Frame;
use gcs_core::dxf::{self, Along, Layer, Path, Seg};
use gcs_core::flat::{outline, read, Cut, Flat, INNER, OUTER};
use gcs_core::program::Elaborated;
use gcs_core::solid::Exact;
use std::f64::consts::{PI, TAU};

type P = [f64; 2];

// ---- a reader of DXF ------------------------------------------------------------------------

/// An entity: its kind, its layer, and its group codes from its subclass on.
#[derive(Debug)]
struct Entity {
    kind: String,
    layer: String,
    codes: Vec<(i32, String)>,
}

impl Entity {
    fn all(&self, code: i32) -> Vec<f64> {
        self.codes.iter().filter(|(c, _)| *c == code).map(|(_, v)| v.parse().unwrap()).collect()
    }
    fn one(&self, code: i32) -> f64 { self.all(code)[0] }
    fn points(&self, code: i32) -> Vec<P> {
        self.all(code).into_iter().zip(self.all(code + 10)).map(|(x, y)| [x, y]).collect()
    }

    /// A polyline's vertices, each with its bulge (code 42 follows its vertex, or is left out).
    fn vertices(&self) -> Vec<(P, f64)> {
        let mut out: Vec<(P, f64)> = Vec::new();
        for (c, v) in &self.codes {
            let x = || v.parse::<f64>().unwrap();
            match c {
                10 => out.push(([x(), 0.0], 0.0)),
                20 => out.last_mut().unwrap().0[1] = x(),
                42 => out.last_mut().unwrap().1 = x(),
                _ => {}
            }
        }
        assert_eq!(out.len(), self.one(90) as usize, "the vertices are as many as it says");
        out
    }

    /// What it encloses and how long it is: a polyline's and a circle's by closed form.
    fn measure(&self) -> (f64, f64) {
        match self.kind.as_str() {
            "CIRCLE" => (PI * self.one(40).powi(2), TAU * self.one(40)),
            "LWPOLYLINE" => {
                assert_eq!(self.one(70), 1.0, "closed");
                let v = self.vertices();
                let (mut area, mut long) = (0.0, 0.0);
                for (i, &(a, bulge)) in v.iter().enumerate() {
                    let b = v[(i + 1) % v.len()].0;
                    let chord = (b[0] - a[0]).hypot(b[1] - a[1]);
                    area += (a[0] * b[1] - a[1] * b[0]) / 2.0;
                    let t = 4.0 * bulge.atan();
                    if t == 0.0 { long += chord; continue }
                    let r = chord / (2.0 * (t / 2.0).sin()).abs();
                    area += r * r * (t - t.sin()) / 2.0;
                    long += r * t.abs();
                }
                (area, long)
            }
            _ => chords(&self.walk()),
        }
    }

    /// A piecewise contour's entity as points close along it.
    fn walk(&self) -> Vec<P> {
        const N: usize = 4000;
        let along = |f: &dyn Fn(f64) -> P| (0..=N).map(|i| f(i as f64 / N as f64)).collect();
        match self.kind.as_str() {
            "LINE" => vec![self.points(10)[0], self.points(11)[0]],
            "ARC" => {
                let (c, r) = (self.points(10)[0], self.one(40));
                let (a, b) = (self.one(50).to_radians(), self.one(51).to_radians());
                let turn = (b - a).rem_euclid(TAU);
                along(&|s| { let t = a + s * turn; [c[0] + r * t.cos(), c[1] + r * t.sin()] })
            }
            "ELLIPSE" => {
                let (c, m, k) = (self.points(10)[0], self.points(11)[0], self.one(40));
                assert!(k <= 1.0, "the major axis is the longer");
                let (a, b) = (self.one(41), self.one(42));
                along(&|s| {
                    let (sn, cs) = (a + s * (b - a)).sin_cos();
                    [c[0] + cs * m[0] - sn * k * m[1], c[1] + cs * m[1] + sn * k * m[0]]
                })
            }
            "SPLINE" => {
                let (n, knots, poles) = (self.one(71) as usize, self.all(40), self.points(10));
                assert_eq!((knots.len(), poles.len()), (self.one(72) as usize, self.one(73) as usize));
                assert_eq!(knots.len(), poles.len() + n + 1);
                let w = match self.all(41) { w if w.is_empty() => vec![1.0; poles.len()], w => w };
                along(&|s| de_boor(n, &knots, &poles, &w, s))
            }
            other => panic!("an outline has no {other}"),
        }
    }
}

fn de_boor(n: usize, knots: &[f64], poles: &[P], w: &[f64], s: f64) -> P {
    let (lo, hi) = (knots[n], knots[poles.len()]);
    let t = lo + s * (hi - lo);
    let k = (n..poles.len()).rev().find(|&k| knots[k] <= t && knots[k] < knots[k + 1]).unwrap();
    let mut d: Vec<[f64; 3]> = (0..=n).map(|j| {
        let i = j + k - n;
        [poles[i][0] * w[i], poles[i][1] * w[i], w[i]]
    }).collect();
    for r in 1..=n {
        for j in (r..=n).rev() {
            let i = j + k - n;
            let a = (t - knots[i]) / (knots[i + n - r + 1] - knots[i]);
            d[j] = std::array::from_fn(|c| (1.0 - a) * d[j - 1][c] + a * d[j][c]);
        }
    }
    [d[n][0] / d[n][2], d[n][1] / d[n][2]]
}

fn chords(p: &[P]) -> (f64, f64) {
    p.windows(2).fold((0.0, 0.0), |(a, l), w| (
        a + (w[0][0] * w[1][1] - w[0][1] * w[1][0]) / 2.0,
        l + (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])))
}

/// A file read: `$INSUNITS`, the layers its table declares, and its entities.
struct File {
    units: i32,
    layers: Vec<String>,
    entities: Vec<Entity>,
}

fn parse(text: &str) -> File {
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len() % 2, 0, "a group is a code and a value");
    let pairs: Vec<(i32, &str)> = lines.chunks(2).map(|c| (c[0].trim().parse().unwrap(), c[1])).collect();
    assert_eq!(pairs.last(), Some(&(0, "EOF")));
    let after = |name: &str| pairs[pairs.iter().position(|p| *p == (9, name)).unwrap() + 1].1;
    assert_eq!(after("$ACADVER"), "AC1015");
    // each handle once, and all of them below the one the header offers next
    let handles: Vec<usize> = pairs.windows(1).skip_while(|w| w[0] != (2, "TABLES"))
        .filter(|w| matches!(w[0].0, 5 | 105)).map(|w| usize::from_str_radix(w[0].1, 16).unwrap()).collect();
    let mut once = handles.clone();
    once.sort();
    once.dedup();
    assert_eq!(once.len(), handles.len(), "a handle twice");
    assert!(*once.last().unwrap() < usize::from_str_radix(after("$HANDSEED"), 16).unwrap());
    let mut layers = Vec::new();
    for (i, p) in pairs.iter().enumerate() {
        if *p == (0, "LAYER") { layers.push(pairs[i..].iter().find(|p| p.0 == 2).unwrap().1.to_string()); }
    }
    let start = pairs.iter().position(|p| *p == (2, "ENTITIES")).unwrap() + 1;
    let mut entities: Vec<Entity> = Vec::new();
    for &(c, v) in &pairs[start..] {
        match (c, v) {
            (0, "ENDSEC") => break,
            (0, kind) => entities.push(Entity { kind: kind.into(), layer: String::new(), codes: vec![] }),
            (8, l) => entities.last_mut().unwrap().layer = l.into(),
            (5 | 100 | 330, _) => {}
            _ => entities.last_mut().unwrap().codes.push((c, v.into())),
        }
    }
    assert!(entities.iter().all(|e| layers.contains(&e.layer)), "an entity on a layer not declared");
    File { units: after("$INSUNITS").parse().unwrap(), layers, entities }
}

impl File {
    fn on(&self, layer: &str) -> Vec<&Entity> { self.entities.iter().filter(|e| e.layer == layer).collect() }
    fn kinds(&self, layer: &str) -> Vec<&str> { self.on(layer).iter().map(|e| e.kind.as_str()).collect() }
}

// ---- the documents --------------------------------------------------------------------------

fn cut_of(e: &Elaborated) -> Cut {
    read(&e.sketch, &gcs_core::overview::objects(&e.sketch)).unwrap()
}

fn part<'a>(cut: &'a Cut, name: &str) -> &'a Flat {
    cut.parts.iter().find(|p| p.objects.iter().any(|o| o == name))
        .unwrap_or_else(|| panic!("no flat part {name}: {:?} {:?}",
            cut.parts.iter().map(|p| &p.objects).collect::<Vec<_>>(), cut.refused))
}

#[track_caller]
fn near(a: f64, b: f64, tol: f64) { assert!((a - b).abs() <= tol, "{a} is not {b}"); }

#[track_caller]
fn sized(f: &Flat, size: [f64; 3]) { for k in 0..3 { near(f.outline.size[k], size[k], 1e-7); } }

/// A closed polygon `name` through `at`, its corners fixed, as `face`'s arguments.
fn polygon(name: &str, at: &[P]) -> String {
    let n = at.len();
    let mut s = String::new();
    for (i, p) in at.iter().enumerate() {
        s += &format!("  {name}p{i} := point\n  fix(({}, {})) {name}p{i}\n", p[0], p[1]);
    }
    for i in 0..n { s += &format!("  {name}{i} := line({name}p{i}, {name}p{})\n", (i + 1) % n); }
    s
}

fn sides(name: &str, n: usize) -> String {
    (0..n).map(|i| format!("{name}{i}")).collect::<Vec<_>>().join(", ")
}

fn circle(name: &str, at: P, r: f64) -> String {
    format!("  {name}o := point\n  fix(({}, {})) {name}o\n  {name} := radius({r}) circle(center: {name}o)\n", at[0], at[1])
}

/// A 40 × 30 × 3 plate, `more` drawn beside it in its plane, and `after` past that.
fn plate(more: &str, after: &str) -> Elaborated {
    solved(&format!("unit mm\nuse std\nuse std.solids (cut, union)\nin std.front {{\n{}{more}}}\n\
        body := solid(std.solids.Prism(face({}), from: 0mm, to: 3mm))\n{after}",
        polygon("s", &[[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]]), sides("s", 4)))
}

fn hole(k: &str) -> String {
    format!("hole{k} := solid(std.solids.Prism(face({k}), from: -1mm, to: 4mm))\nhole{k} cut body\n")
}

fn read_back(e: &Elaborated, f: &Flat) -> File { parse(&f.dxf(&e.sketch).unwrap()) }

// ---- the tests ------------------------------------------------------------------------------

/// A plate with a hole is one closed polyline on `OUTER` and one `CIRCLE` on `INNER`, in the
/// document's unit, its corner at the origin; areas and lengths are the closed forms.
#[test]
fn a_plate_is_its_outline_and_its_hole() {
    let e = plate(&circle("k", [12.0, 9.0], 4.0), &hole("k"));
    let cut = cut_of(&e);
    let f = part(&cut, "body");
    sized(f, [40.0, 30.0, 3.0]);
    let d = read_back(&e, f);
    assert_eq!((d.units, d.kinds(OUTER), d.kinds(INNER)), (4, vec!["LWPOLYLINE"], vec!["CIRCLE"]));
    assert_eq!(d.layers, ["0", OUTER, INNER]);
    let (area, long) = d.on(OUTER)[0].measure();
    near(area, 1200.0, 1e-9);
    near(long, 140.0, 1e-9);
    assert_eq!(d.on(OUTER)[0].vertices().len(), 4);
    let c = d.on(INNER)[0];
    near(c.one(40), 4.0, 1e-9);
    // seen from the part's own front, as it is drawn
    near(c.points(10)[0][0], 12.0, 1e-9);
    near(c.points(10)[0][1], 9.0, 1e-9);
    near(f.outline.inner[0].area(), -16.0 * PI, 1e-9);
}

/// A notch by a circle across the edge leaves an arc in the outline, one of more than half a turn
/// written as two; each bulge is the arc's.
#[test]
fn a_notch_is_an_arc_of_the_outline() {
    // the circle of radius 5 about (20, 3): 2·acos(−3/5) of it lies in the plate
    let e = plate(&circle("k", [20.0, 3.0], 5.0), &hole("k"));
    let cut = cut_of(&e);
    let d = read_back(&e, part(&cut, "body"));
    assert_eq!((d.kinds(OUTER), d.kinds(INNER)), (vec!["LWPOLYLINE"], vec![]));
    let turn = 2.0 * (-3.0f64 / 5.0).acos();
    assert!(turn > PI);
    let (area, long) = d.on(OUTER)[0].measure();
    near(area, 1200.0 - 12.5 * (turn - turn.sin()), 1e-8);
    near(long, 140.0 - 8.0 + 5.0 * turn, 1e-8);
    let bulges: Vec<f64> = d.on(OUTER)[0].vertices().iter().map(|v| v.1).filter(|b| *b != 0.0).collect();
    assert_eq!(bulges.len(), 2);
    for b in bulges { near(b, -(turn / 8.0).tan(), 1e-9); }
}

/// A hole touching the edge at a point is still a hole, whole: a circle tangent to it, and a
/// corner standing on it.
#[test]
fn a_hole_touching_the_edge_is_a_hole() {
    let e = plate(&circle("k", [20.0, 5.0], 5.0), &hole("k"));
    let d = read_back(&e, part(&cut_of(&e), "body"));
    assert_eq!(d.kinds(INNER), ["CIRCLE"]);
    near(d.on(OUTER)[0].measure().0, 1200.0, 1e-6);
    let e = plate(&polygon("t", &[[0.0, 15.0], [10.0, 10.0], [10.0, 20.0]]),
        "hole := solid(std.solids.Prism(face(t0, t1, t2), from: -1mm, to: 4mm))\nhole cut body\n");
    let d = read_back(&e, part(&cut_of(&e), "body"));
    assert_eq!((d.kinds(OUTER).len(), d.kinds(INNER)), (1, vec!["LWPOLYLINE"]));
    near(d.on(OUTER)[0].measure().0, 1200.0, 1e-8);
    near(d.on(INNER)[0].measure().0.abs(), 50.0, 1e-8);
}

/// A tab joined flush leaves no line where it joins and no vertex where an edge runs on.
#[test]
fn a_flush_tab_is_one_outline() {
    let e = plate(&polygon("t", &[[40.0, 0.0], [60.0, 0.0], [60.0, 10.0], [40.0, 10.0]]),
        "tab := solid(std.solids.Prism(face(t0, t1, t2, t3), from: 0mm, to: 3mm))\ntab union body\n");
    let cut = cut_of(&e);
    let f = part(&cut, "body");
    sized(f, [60.0, 30.0, 3.0]);
    let d = read_back(&e, f);
    assert_eq!((d.kinds(OUTER), d.kinds(INNER)), (vec!["LWPOLYLINE"], vec![]));
    let (area, long) = d.on(OUTER)[0].measure();
    near(area, 1400.0, 1e-8);
    near(long, 180.0, 1e-8);
    assert_eq!(d.on(OUTER)[0].vertices().len(), 6);
}

/// The thickness is the least of the pairs that will do: a block's shortest side, a cube's any.
#[test]
fn a_block_lies_on_its_largest_face() {
    let e = solved(&format!("unit mm\nuse std\nuse std.solids\nin std.front {{\n{}{}}}\n\
        block := solid(std.solids.Prism(face(a0, a1, a2, a3), from: 0mm, to: 25mm))\n\
        cube := solid(std.solids.Prism(face(b0, b1, b2, b3), from: 0mm, to: 20mm))\n",
        polygon("a", &[[0.0, 0.0], [20.0, 0.0], [20.0, 30.0], [0.0, 30.0]]),
        polygon("b", &[[50.0, 0.0], [70.0, 0.0], [70.0, 20.0], [50.0, 20.0]])));
    let cut = cut_of(&e);
    sized(part(&cut, "block"), [30.0, 25.0, 20.0]);
    sized(part(&cut, "cube"), [20.0, 20.0, 20.0]);
}

/// A chiral board and its hole, placed where `frames` stands each.
fn boards(frames: &str) -> Elaborated {
    solved(&format!("unit mm\nuse std\nuse std.solids\n\
        component Board(hx: Length) {{\n in std.front {{\n{}  o := point\n  fix((hx, 20)) o\n\
        \x20 k := radius(4) circle(center: o)\n\
        \x20 body := solid(std.solids.Prism(face({}, holes: k), from: 0mm, to: 3mm))\n }}\n}}\n{frames}",
        polygon("s", &[[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [10.0, 40.0], [0.0, 25.0]]), sides("s", 5)))
}

const TILTED: &str = "in (f := frame) { one := Board(hx: 30mm) }\n\
    fix(origin == (0, 0, 100), dir == (0.6, 0.64, 0.48)) f.u\nfix(dir == (0, -0.6, 0.8)) f.v\n";
const LEVEL: &str = "in (h := frame) { three := Board(hx: 30mm) }\nfix(origin == (0, 0, 300)) h\n";

/// A part leaning in the assembly is its own outline, the same as the level one's: one file, its
/// hand kept.  The corner is cut at the top left, as it is drawn.
#[test]
fn a_part_at_an_angle_is_its_own_outline() {
    let e = boards(&format!("{TILTED}{LEVEL}"));
    let cut = cut_of(&e);
    assert_eq!(cut.parts.len(), 1);
    let f = &cut.parts[0];
    assert_eq!((f.file.as_str(), f.objects.as_slice(), f.turned.len()),
        ("body.dxf", &["one.body".to_string(), "three.body".into()][..], 0));
    sized(f, [60.0, 40.0, 3.0]);
    let d = read_back(&e, f);
    near(d.on(OUTER)[0].measure().0, 2325.0, 1e-7);
    let v = d.on(OUTER)[0].vertices();
    for want in [[0.0, 25.0], [10.0, 40.0]] {
        assert!(v.iter().any(|(p, _)| (p[0] - want[0]).hypot(p[1] - want[1]) < 1e-7), "{want:?} {v:?}");
    }
}

/// A mirrored pair is one part, the second turned over; a board whose hole is moved has the same
/// box and volume, so the cut list counts it with them, and is an outline of its own here.
#[test]
fn a_mirrored_pair_is_one_part_and_a_look_alike_is_not() {
    let e = boards("in (f := frame) { one := Board(hx: 30mm) }\nfix(origin == (0, 0, 100)) f\n\
        in (g := frame) { two := Board(hx: 30mm) mirrored(side) }\nfix(origin == (0, 0, 200)) g\n\
        in (h := frame) { three := Board(hx: 32mm) }\nfix(origin == (0, 0, 300)) h\n");
    let cut = cut_of(&e);
    assert_eq!(gcs_core::stock::cut_list(&e.sketch).unwrap().len(), 1);
    let two = part(&cut, "one.body");
    assert_eq!((two.objects.len(), two.turned.as_slice()), (2, &["two.body".to_string()][..]));
    let other = part(&cut, "three.body");
    assert_eq!((other.objects.len(), other.turned.len()), (1, 0));
    // both are called `body`: each file is its first object's
    assert_eq!((two.file.as_str(), other.file.as_str()), ("one.body.dxf", "three.body.dxf"));
    let said = gcs_core::flat::text(&e.sketch, &cut, "out");
    assert_eq!(said[0], "flat parts in out: 2 files, 3 objects (length × width × thickness, mm)");
    assert!(said[1].ends_with("one.body, two.body; turned over: two.body"), "{said:?}");
}

/// A copy's index is kept in its file's name and no bracket is, and names told apart by case alone
/// are two files on a system that tells none.
#[test]
fn files_are_named_for_any_system() {
    let e = solved(&format!("unit mm\nuse std\nuse std.solids\nin std.front {{\n{}{}{}}}\n\
        Con := solid(std.solids.Prism(face(a0, a1, a2), from: 0mm, to: 2mm))\n\
        lid := solid(std.solids.Prism(face(b0, b1, b2), from: 0mm, to: 2mm))\n\
        Lid := solid(std.solids.Prism(face(c0, c1, c2), from: 0mm, to: 2mm))\n",
        polygon("a", &[[0.0, 0.0], [10.0, 0.0], [0.0, 20.0]]),
        polygon("b", &[[20.0, 0.0], [31.0, 0.0], [20.0, 20.0]]),
        polygon("c", &[[40.0, 0.0], [52.0, 0.0], [40.0, 20.0]])));
    let mut files: Vec<String> = cut_of(&e).parts.iter().map(|p| p.file.to_lowercase()).collect();
    files.sort();
    assert_eq!(files, ["lid-2.dxf", "lid.dxf", "part-con.dxf"]);
}

/// A drafted part and a pocketed one are refused with the reason; the flat one beside them is read.
#[test]
fn a_part_that_is_not_flat_is_refused_by_name() {
    let e = plate(&circle("k", [20.0, 15.0], 4.0), &format!(
        "well := solid(std.solids.Prism(face(k), from: 1mm, to: 9mm))\n\
         pocketed := solid(std.solids.Prism(face({0}), from: 0mm, to: 3mm))\nwell cut pocketed\n\
         leaning := solid(std.solids.Drafted(face({0}), from: 0mm, to: 3mm, draft: 5deg))\n", sides("s", 4)));
    let cut = cut_of(&e);
    assert_eq!(cut.parts.iter().flat_map(|p| &p.objects).collect::<Vec<_>>(), ["body"]);
    let why = |name: &str| {
        let r = cut.refused.iter().find(|r| r.name == name).unwrap_or_else(|| panic!("{:?}", cut.refused));
        assert!(r.said().starts_with(&format!("`{name}` is no flat part: ")), "{}", r.said());
        r.why.clone()
    };
    assert!(why("pocketed").contains("not one thickness"), "{}", why("pocketed"));
    assert!(why("leaning").contains("leans 5° from square to the flat faces"), "{}", why("leaning"));
}

/// The unit is the document's, and the header says which: the same plate in inches.
#[test]
fn the_unit_is_the_documents() {
    for (unit, code) in [("in", 1), ("cm", 5), ("m", 6)] {
        let e = solved(&format!("unit {unit}\nuse std\nuse std.solids\nin std.front {{\n{}}}\n\
            body := solid(std.solids.Prism(face(s0, s1, s2, s3), from: 0{unit}, to: 0.25{unit}))\n",
            polygon("s", &[[0.0, 0.0], [4.0, 0.0], [4.0, 2.0], [0.0, 2.0]])));
        let d = read_back(&e, part(&cut_of(&e), "body"));
        assert_eq!(d.units, code);
        near(d.on(OUTER)[0].measure().0, 8.0, 1e-9);
    }
}

/// A side that is a spline is a `SPLINE`, exact and nothing fitted, and the pieces of its contour
/// join end to end; the area is the cubic's own.
#[test]
fn a_spline_side_is_a_spline() {
    let e = solved(&format!("unit mm\nuse std\nuse std.solids\nin std.front {{\n{}\
        \x20 m := point\n  fix((40, 45)) m\n  n := point\n  fix((20, 15)) n\n  top := spline(sp2, m, n, sp3)\n}}\n\
        body := solid(std.solids.Prism(face(s0, s1, top, s3), from: 0mm, to: 3mm))\n",
        polygon("s", &[[0.0, 0.0], [60.0, 0.0], [60.0, 30.0], [0.0, 30.0]])));
    let cut = cut_of(&e);
    let f = part(&cut, "body");
    assert_eq!(f.outline.fitted, 0.0);
    let d = read_back(&e, f);
    let mut kinds = d.kinds(OUTER);
    let walks: Vec<Vec<P>> = d.on(OUTER).iter().map(|e| e.walk()).collect();
    for (i, w) in walks.iter().enumerate() {
        assert_eq!(*w.last().unwrap(), walks[(i + 1) % walks.len()][0], "piece {i} meets the next");
    }
    kinds.sort();
    assert_eq!(kinds, ["LINE", "LINE", "LINE", "SPLINE"]);
    // x falls evenly from 60 to 0, so under it is 60 times the mean of the ordinates 30, 45, 15, 30
    let area: f64 = walks.iter().map(|w| chords(w).0).sum();
    near(area, 60.0 * 30.0, 1e-3);
    near(f.outline.outer[0].area(), 1800.0, 1e-7);
}

/// A plate squashed along its length: its round hole is an `ELLIPSE`, whole, and its half-round
/// end an arc of one, in a contour of pieces that meet.
#[test]
fn an_ellipse_is_an_ellipse() {
    let at = |x: f64, y: f64| [x, y, 0.0];
    let line = |a, b| ProfileEdge::Line { a, b };
    let arc = |c: [f64; 3], r, span| ProfileEdge::Arc { frame: Frame::new(c, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), r, span };
    let p = Profile { origin: at(0.0, 0.0), normal: [0.0, 0.0, 1.0], names: Vec::new(), loops: vec![
        vec![line(at(0.0, -5.0), at(20.0, -5.0)), arc(at(20.0, 0.0), 5.0, Some([-PI / 2.0, PI / 2.0])),
             line(at(20.0, 5.0), at(0.0, 5.0)), line(at(0.0, 5.0), at(0.0, -5.0))],
        vec![arc(at(10.0, 0.0), 2.0, None)]] };
    let squash = Affine::new([[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0; 3]).unwrap();
    let brep = prism(&p, 0.0, 3.0).unwrap().mapped(&squash);
    let named = brep.faces().iter().map(|_| Default::default()).collect();
    let x = Exact { brep, mm: 1.0, origin: [0.0; 3], leading: Default::default(), named };
    let base = Frame::new([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let o = outline(&x, &base, "mm").unwrap();
    near(o.size[0], 50.0, 1e-7);
    near(o.size[1], 10.0, 1e-7);
    let layer = |name: &str, paths: &[Path]| Layer { name: name.into(), colour: 7, paths: paths.to_vec() };
    let d = parse(&dxf::write("mm", &[layer(OUTER, &o.outer), layer(INNER, &o.inner)]).unwrap());
    assert_eq!(d.kinds(INNER), ["ELLIPSE"]);
    near(d.on(INNER)[0].measure().0.abs(), 8.0 * PI, 1e-4);
    assert_eq!(d.kinds(OUTER).iter().filter(|k| **k == "ELLIPSE").count(), 1);
    let walks: Vec<Vec<P>> = d.on(OUTER).iter().map(|e| e.walk()).collect();
    for (i, w) in walks.iter().enumerate() {
        let (a, b) = (*w.last().unwrap(), walks[(i + 1) % walks.len()][0]);
        near((a[0] - b[0]).hypot(a[1] - b[1]), 0.0, 1e-9);
    }
    near(walks.iter().map(|w| chords(w).0).sum::<f64>(), 400.0 + 25.0 * PI, 1e-3);
    near(o.outer[0].area(), 400.0 + 25.0 * PI, 1e-7);
}

/// One document is one file, byte for byte, however many times it is built.
#[test]
fn a_file_is_the_same_every_time() {
    let write = || {
        let e = boards(&format!("{TILTED}{LEVEL}"));
        cut_of(&e).parts.iter().map(|p| p.dxf(&e.sketch).unwrap()).collect::<Vec<_>>()
    };
    assert_eq!(write(), write());
}

/// A further layer takes open curves, each kind: a chain of a line and an arc past half a turn is
/// one open polyline, an arc met by a spline its own `ARC`.
#[test]
fn a_layer_of_open_paths_is_written() {
    let turn = 1.5 * PI;
    let bend = Seg { a: [10.0, 0.0], b: [5.0, 5.0], on: Along::Arc { centre: [10.0, 5.0], radius: 5.0, turn } };
    let open = Path { segs: vec![Seg::line([0.0, 0.0], [10.0, 0.0]), bend.clone()], closed: false };
    let mark = |paths| [Layer { name: "MARK".into(), colour: 3, paths }];
    let d = parse(&dxf::write("mm", &mark(vec![open])).unwrap());
    assert_eq!((d.kinds("MARK"), d.on("MARK")[0].one(70)), (vec!["LWPOLYLINE"], 0.0));
    let v = d.on("MARK")[0].vertices();
    assert_eq!(v.len(), 4);
    assert_eq!((v[0].1, v[3]), (0.0, ([5.0, 5.0], 0.0)));
    // half way round: 135° on from straight down
    near(v[2].0[0], 10.0 + 5.0 * (PI / 4.0).cos(), 1e-12);
    near(v[2].0[1], 5.0 + 5.0 * (PI / 4.0).sin(), 1e-12);
    assert!(dxf::write("mm", &mark(vec![])).is_err(), "nothing to write");
    assert!(dxf::write("furlong", &mark(vec![Path { segs: vec![bend], closed: false }])).is_err());
}
