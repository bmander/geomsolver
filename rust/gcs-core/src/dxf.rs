//! **Paths of the plane, and the DXF file they are written in** (#1393): what a laser, a waterjet
//! or a router cuts along.  A path is a chain of lines, arcs, ellipse arcs and splines, each held
//! as what it is and never as chords, closed or open; a file is any number of named layers of
//! them.  What the paths mean is the caller's (`flat`: a part's outline and its holes; a further
//! layer of open curves is one more [`Layer`]).
//!
//! The file is ASCII DXF of AutoCAD 2000 (`AC1015`), the oldest that has an ellipse, a spline and
//! `$INSUNITS`:
//!
//! * a path of lines and arcs is **one `LWPOLYLINE`**, closed where the path is, an arc its bulge
//!   (the tangent of a quarter of its turn) — so a contour is one entity and cannot come apart.  An
//!   arc of more than half a turn is written as its two halves, since a bulge past 1 puts the centre
//!   where few digits hold it;
//! * a whole circle is a `CIRCLE`, a whole ellipse an `ELLIPSE`;
//! * a path with an ellipse arc or a spline in it, which no polyline holds, is an entity a piece —
//!   `LINE`, `ARC`, `ELLIPSE`, `SPLINE` — in order, each ending where the next begins.
//!
//! Nothing of the run is in the file (no date, no name of a machine), so one drawing is one file,
//! byte for byte.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::brep::nurbs::BSpline;
use crate::integral::GAUSS8;
use std::f64::consts::{PI, TAU};
use std::fmt::Write;

/// A point of the plane.
pub type P = [f64; 2];

pub(crate) fn sub(a: P, b: P) -> P { [a[0] - b[0], a[1] - b[1]] }
pub(crate) fn cross(a: P, b: P) -> f64 { a[0] * b[1] - a[1] * b[0] }
pub(crate) fn dot(a: P, b: P) -> f64 { a[0] * b[0] + a[1] * b[1] }
pub(crate) fn distance(a: P, b: P) -> f64 { let d = sub(a, b); d[0].dhypot(d[1]) }

/// What a piece of a path runs along, from its first point to its last.  A turn is in radians,
/// counter-clockwise where positive, a whole one where the piece closes on itself.
#[derive(Clone, Debug, PartialEq)]
pub enum Along {
    Line,
    Arc { centre: P, radius: f64, turn: f64 },
    /// `centre + cos t · major + sin t · ratio · major⊥`, `major⊥` the major semi-axis turned a
    /// quarter counter-clockwise and `ratio` at most 1, over `t` from `from` by `turn`.
    Ellipse { centre: P, major: P, ratio: f64, from: f64, turn: f64 },
    /// A clamped spline over its whole domain, its poles' third coordinate 0.
    Spline(Box<BSpline>),
}

/// A piece of a path: from `a` to `b` along `on`.
#[derive(Clone, Debug, PartialEq)]
pub struct Seg {
    pub a: P,
    pub b: P,
    pub on: Along,
}

impl Seg {
    pub fn line(a: P, b: P) -> Seg { Seg { a, b, on: Along::Line } }

    /// The point the fraction `s` of the way along its parameter.
    pub fn point(&self, s: f64) -> P {
        match &self.on {
            _ if s == 0.0 => self.a,
            _ if s == 1.0 => self.b,
            Along::Line => std::array::from_fn(|k| self.a[k] + s * (self.b[k] - self.a[k])),
            Along::Arc { centre, turn, .. } => {
                let (sn, c) = (s * turn).dsin_cos();
                let r = sub(self.a, *centre);
                [centre[0] + c * r[0] - sn * r[1], centre[1] + sn * r[0] + c * r[1]]
            }
            Along::Ellipse { centre, major: m, ratio, from, turn } => {
                let (sn, c) = (from + s * turn).dsin_cos();
                [centre[0] + c * m[0] - sn * ratio * m[1], centre[1] + c * m[1] + sn * ratio * m[0]]
            }
            Along::Spline(b) => {
                let [lo, hi] = b.domain();
                let p = b.point(lo + s * (hi - lo));
                [p[0], p[1]]
            }
        }
    }

    /// The same piece run the other way.
    pub fn reversed(&self) -> Seg {
        let on = match &self.on {
            Along::Line => Along::Line,
            &Along::Arc { centre, radius, turn } => Along::Arc { centre, radius, turn: -turn },
            &Along::Ellipse { centre, major, ratio, from, turn } =>
                Along::Ellipse { centre, major, ratio, from: from + turn, turn: -turn },
            Along::Spline(b) => Along::Spline(Box::new(b.reversed())),
        };
        Seg { a: self.b, b: self.a, on }
    }

    /// `∫ (x dy − y dx) / 2` along it: what it gives to the area of a loop it is a piece of.
    fn swept(&self) -> f64 {
        let chord = cross(self.a, self.b) / 2.0;
        match &self.on {
            Along::Line => chord,
            Along::Arc { centre, radius, turn } =>
                (cross(*centre, sub(self.b, self.a)) + radius * radius * turn) / 2.0,
            Along::Ellipse { centre, major, ratio, turn, .. } =>
                (cross(*centre, sub(self.b, self.a)) + dot(*major, *major) * ratio * turn) / 2.0,
            Along::Spline(s) => {
                let mut sum = 0.0;
                for k in crate::brep::nurbs::distinct(&s.knots).windows(2) {
                    let (m, h) = ((k[0].0 + k[1].0) / 2.0, (k[1].0 - k[0].0) / 2.0);
                    for (x, w) in GAUSS8 {
                        let (p, d) = s.d1(m + h * x);
                        sum += w * h * (p[0] * d[1] - p[1] * d[0]);
                    }
                }
                sum / 2.0
            }
        }
    }

    /// The least and most of `d · p` along it, `d` a unit direction.
    fn reach(&self, d: P) -> [f64; 2] {
        let (a, b) = (dot(self.a, d), dot(self.b, d));
        let mut out = [a.min(b), a.max(b)];
        let mut take = |p: P| { let x = dot(p, d); out = [out[0].min(x), out[1].max(x)]; };
        // where a turn from `from` by `turn` passes the angle `at`, as a part of it
        let passes = |at: f64, from: f64, turn: f64| {
            let s = if turn > 0.0 { (at - from).rem_euclid(TAU) } else { (from - at).rem_euclid(TAU) };
            (s < turn.abs()).then(|| s / turn.abs())
        };
        match &self.on {
            Along::Line => {}
            Along::Arc { centre, turn, .. } => {
                let r = sub(self.a, *centre);
                let from = r[1].datan2(r[0]);
                for at in [d[1].datan2(d[0]), (-d[1]).datan2(-d[0])] {
                    if let Some(s) = passes(at, from, *turn) { take(self.point(s)); }
                }
            }
            Along::Ellipse { major, ratio, from, turn, .. } => {
                let at = (ratio * cross(*major, d)).datan2(dot(*major, d));
                for at in [at, at + PI] {
                    if let Some(s) = passes(at, *from, *turn) { take(self.point(s)); }
                }
            }
            Along::Spline(b) => {
                // each stretch's turning points: a sign change of the rate, bisected
                let rate = |t: f64| { let v = b.d1(t).1; v[0] * d[0] + v[1] * d[1] };
                for k in crate::brep::nurbs::distinct(&b.knots).windows(2) {
                    let at = |i: usize| k[0].0 + (k[1].0 - k[0].0) * i as f64 / 16.0;
                    for i in 0..16 {
                        let (mut lo, mut hi) = (at(i), at(i + 1));
                        let p = b.point(hi);
                        take([p[0], p[1]]);
                        let up = rate(lo) > 0.0;
                        if up == (rate(hi) > 0.0) { continue }
                        for _ in 0..60 {
                            let m = (lo + hi) / 2.0;
                            if (rate(m) > 0.0) == up { lo = m } else { hi = m }
                        }
                        let p = b.point(lo);
                        take([p[0], p[1]]);
                    }
                }
            }
        }
        out
    }
}

/// A chain of pieces, each ending where the next begins, and the last where the first began where
/// it is `closed`.
#[derive(Clone, Debug, PartialEq)]
pub struct Path {
    pub segs: Vec<Seg>,
    pub closed: bool,
}

impl Path {
    /// The area a closed path encloses, positive where it runs counter-clockwise.
    pub fn area(&self) -> f64 { self.segs.iter().map(Seg::swept).sum() }

    /// The least and most of `d · p` along it, `d` a unit direction.
    pub fn reach(&self, d: P) -> [f64; 2] {
        self.segs.iter().map(|s| s.reach(d)).fold([f64::INFINITY, f64::NEG_INFINITY],
            |o, r| [o[0].min(r[0]), o[1].max(r[1])])
    }

    /// The path carried by a motion of the plane: `by(p, false)` a point's image, `by(d, true)` a
    /// direction's; `flips` where the motion turns the plane over.
    pub fn moved(&self, by: &dyn Fn(P, bool) -> P, flips: bool) -> Path {
        let way = if flips { -1.0 } else { 1.0 };
        Path { closed: self.closed, segs: self.segs.iter().map(|s| Seg {
            a: by(s.a, false),
            b: by(s.b, false),
            on: match &s.on {
                Along::Line => Along::Line,
                &Along::Arc { centre, radius, turn } =>
                    Along::Arc { centre: by(centre, false), radius, turn: way * turn },
                &Along::Ellipse { centre, major, ratio, from, turn } => Along::Ellipse {
                    centre: by(centre, false), major: by(major, true), ratio,
                    from: way * from, turn: way * turn },
                Along::Spline(b) => {
                    let poles = b.poles.iter()
                        .map(|p| { let q = by([p[0], p[1]], false); [q[0], q[1], 0.0] }).collect();
                    Along::Spline(Box::new((**b).clone().with_poles(poles)))
                }
            },
        }).collect() }
    }

    /// The path run the other way.
    pub fn reversed(&self) -> Path {
        Path { segs: self.segs.iter().rev().map(Seg::reversed).collect(), closed: self.closed }
    }
}

/// A named layer of the file: its colour an AutoCAD colour index (1 red, 7 the page's ink).
#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    pub name: String,
    pub colour: u8,
    pub paths: Vec<Path>,
}

/// `$INSUNITS` for a length unit the language names, and whether it is a metric one.
fn units(name: &str) -> Option<(u8, bool)> {
    Some(match name {
        "in" => (1, false),
        "ft" => (2, false),
        "thou" => (9, false),
        "mm" => (4, true),
        "cm" => (5, true),
        "m" => (6, true),
        "km" => (7, true),
        _ => return None,
    })
}

/// The file being written: group codes and values, and the next handle.
struct Out {
    text: String,
    handle: usize,
}

/// The block records every entity and block belongs to, their handles fixed so what is written
/// before them can name them.
const MODEL: usize = 0x10;
const PAPER: usize = 0x11;
const FIRST: usize = 0x20;

impl Out {
    fn put(&mut self, code: i32, value: impl std::fmt::Display) {
        let _ = write!(self.text, "{code}\n{value}\n");
    }

    fn all(&mut self, pairs: &[(i32, &str)]) {
        for (code, value) in pairs { self.put(*code, value); }
    }

    /// A number in full, as the shortest decimal that reads back as it, never with an exponent.
    fn real(&mut self, code: i32, x: f64) {
        let x = if x == 0.0 { 0.0 } else { x };
        let s = x.to_string();
        let whole = !s.contains('.');
        self.put(code, if whole { s + ".0" } else { s });
    }

    fn point(&mut self, code: i32, p: P) {
        self.real(code, p[0]);
        self.real(code + 10, p[1]);
        self.real(code + 20, 0.0);
    }

    fn handle(&mut self, code: i32) -> usize {
        let h = self.handle;
        self.handle += 1;
        self.put(code, format!("{h:X}"));
        h
    }

    fn table(&mut self, name: &str, count: usize) -> usize {
        self.all(&[(0, "TABLE"), (2, name)]);
        let h = self.handle(5);
        self.all(&[(330, "0"), (100, "AcDbSymbolTable")]);
        self.put(70, count);
        h
    }

    /// A record of table `of`, up to its flags.
    fn record(&mut self, kind: &str, of: usize, class: &str, name: &str) {
        self.put(0, kind);
        self.handle(if kind == "DIMSTYLE" { 105 } else { 5 });
        self.put(330, format!("{of:X}"));
        self.all(&[(100, "AcDbSymbolTableRecord"), (100, class), (2, name), (70, "0")]);
    }

    fn entity(&mut self, kind: &str, layer: &str, classes: &[&str]) {
        self.put(0, kind);
        self.handle(5);
        self.put(330, format!("{MODEL:X}"));
        self.all(&[(100, "AcDbEntity"), (8, layer)]);
        for c in classes { self.put(100, c); }
    }

    fn path(&mut self, layer: &str, path: &Path) {
        let segs = &path.segs;
        let whole = |s: &Seg| matches!(s.on, Along::Arc { turn, .. } if turn.abs() >= TAU);
        if segs.iter().any(|s| matches!(s.on, Along::Ellipse { .. } | Along::Spline(_)) || whole(s)) {
            for s in segs { self.seg(layer, s); }
            return;
        }
        // each vertex with the bulge of the piece leaving it
        let mut at: Vec<(P, f64)> = Vec::new();
        for s in segs {
            match s.on {
                Along::Arc { turn, .. } if turn.abs() > PI => {
                    let bulge = (turn / 8.0).dtan();
                    at.extend([(s.a, bulge), (s.point(0.5), bulge)]);
                }
                Along::Arc { turn, .. } => at.push((s.a, (turn / 4.0).dtan())),
                _ => at.push((s.a, 0.0)),
            }
        }
        if !path.closed { at.extend(segs.last().map(|s| (s.b, 0.0))); }
        self.entity("LWPOLYLINE", layer, &["AcDbPolyline"]);
        self.put(90, at.len());
        self.put(70, path.closed as u8);
        for (p, bulge) in at {
            self.real(10, p[0]);
            self.real(20, p[1]);
            if bulge != 0.0 { self.real(42, bulge); }
        }
    }

    fn seg(&mut self, layer: &str, s: &Seg) {
        // (an arc and an ellipse are written counter-clockwise, whichever way the path runs them)
        match &s.on {
            Along::Line => {
                self.entity("LINE", layer, &["AcDbLine"]);
                self.point(10, s.a);
                self.point(11, s.b);
            }
            Along::Arc { centre, radius, turn } => {
                let whole = turn.abs() >= TAU;
                self.entity(if whole { "CIRCLE" } else { "ARC" }, layer, &["AcDbCircle"]);
                self.point(10, *centre);
                self.real(40, *radius);
                if whole { return }
                let (a, b) = if *turn > 0.0 { (s.a, s.b) } else { (s.b, s.a) };
                self.put(100, "AcDbArc");
                for (code, p) in [(50, a), (51, b)] {
                    let r = sub(p, *centre);
                    self.real(code, r[1].datan2(r[0]).to_degrees().rem_euclid(360.0));
                }
            }
            &Along::Ellipse { centre, major, ratio, from, turn } => {
                self.entity("ELLIPSE", layer, &["AcDbEllipse"]);
                self.point(10, centre);
                self.point(11, major);
                self.all(&[(210, "0.0"), (220, "0.0"), (230, "1.0")]);
                self.real(40, ratio);
                let (lo, turn) = if turn > 0.0 { (from, turn) } else { (from + turn, -turn) };
                let lo = if turn >= TAU { 0.0 } else { lo.rem_euclid(TAU) };
                self.real(41, lo);
                self.real(42, lo + turn.min(TAU));
            }
            Along::Spline(b) => {
                self.entity("SPLINE", layer, &["AcDbSpline"]);
                self.all(&[(210, "0.0"), (220, "0.0"), (230, "1.0")]);
                // planar, rational where it has weights, closed where it ends where it began
                self.put(70, 8 + 4 * b.weights.is_some() as u8 + (s.a == s.b) as u8);
                self.put(71, b.degree);
                self.put(72, b.knots.len());
                self.put(73, b.poles.len());
                self.put(74, 0);
                for &k in &b.knots { self.real(40, k); }
                for &w in b.weights.iter().flatten() { self.real(41, w); }
                // (its ends the vertices themselves, so the next piece begins where it ends)
                let last = b.poles.len() - 1;
                for (i, p) in b.poles.iter().enumerate() {
                    self.point(10, if i == 0 { s.a } else if i == last { s.b } else { [p[0], p[1]] });
                }
            }
        }
    }
}

/// **The layers as a DXF file**, their coordinates in `unit` (a length unit the language names),
/// which the header says.  Refused where DXF has no name for the unit, or there is nothing to write
/// or a number that is none.
pub fn write(unit: &str, layers: &[Layer]) -> Result<String, String> {
    let (insunits, metric) = units(unit).ok_or_else(|| format!("DXF has no unit for `{unit}`"))?;
    let paths = || layers.iter().flat_map(|l| &l.paths);
    let reach = |d: P| paths().map(|p| p.reach(d))
        .fold([f64::INFINITY, f64::NEG_INFINITY], |o, r| [o[0].min(r[0]), o[1].max(r[1])]);
    let (x, y) = (reach([1.0, 0.0]), reach([0.0, 1.0]));
    if [x, y].iter().flatten().any(|v| !v.is_finite()) {
        return Err("a DXF file needs a path to write, its coordinates finite".into());
    }
    let mut o = Out { text: String::new(), handle: FIRST };
    // the tables, blocks and entities first, so the header can say the next handle
    o.all(&[(0, "SECTION"), (2, "TABLES")]);
    let t = o.table("VPORT", 1);
    o.record("VPORT", t, "AcDbViewportTableRecord", "*Active");
    let (w, h) = (x[1] - x[0], y[1] - y[0]);
    for (code, p) in [(10, [0.0; 2]), (11, [1.0; 2]), (12, [(x[0] + x[1]) / 2.0, (y[0] + y[1]) / 2.0])] {
        o.real(code, p[0]);
        o.real(code + 10, p[1]);
    }
    o.real(40, (h.max(w / 1.5) * 1.1).max(1e-6));
    o.real(41, 1.5);
    o.put(0, "ENDTAB");
    let t = o.table("LTYPE", 3);
    for (name, says) in [("ByBlock", ""), ("ByLayer", ""), ("Continuous", "Solid line")] {
        o.record("LTYPE", t, "AcDbLinetypeTableRecord", name);
        o.all(&[(3, says), (72, "65"), (73, "0"), (40, "0.0")]);
    }
    o.put(0, "ENDTAB");
    let t = o.table("LAYER", layers.len() + 1);
    for (name, colour) in std::iter::once(("0", 7)).chain(layers.iter().map(|l| (l.name.as_str(), l.colour))) {
        o.record("LAYER", t, "AcDbLayerTableRecord", name);
        o.put(62, colour);
        o.put(6, "Continuous");
    }
    o.put(0, "ENDTAB");
    let t = o.table("STYLE", 1);
    o.record("STYLE", t, "AcDbTextStyleTableRecord", "Standard");
    o.all(&[(40, "0.0"), (41, "1.0"), (50, "0.0"), (71, "0"), (42, "1.0"), (3, "txt"), (4, "")]);
    o.put(0, "ENDTAB");
    for name in ["VIEW", "UCS"] { o.table(name, 0); o.put(0, "ENDTAB"); }
    let t = o.table("APPID", 1);
    o.record("APPID", t, "AcDbRegAppTableRecord", "ACAD");
    o.put(0, "ENDTAB");
    let t = o.table("DIMSTYLE", 1);
    o.put(100, "AcDbDimStyleTable");
    o.record("DIMSTYLE", t, "AcDbDimStyleTableRecord", "Standard");
    o.put(0, "ENDTAB");
    let t = o.table("BLOCK_RECORD", 2);
    for (handle, name) in [(MODEL, "*Model_Space"), (PAPER, "*Paper_Space")] {
        o.put(0, "BLOCK_RECORD");
        o.put(5, format!("{handle:X}"));
        o.put(330, format!("{t:X}"));
        o.all(&[(100, "AcDbSymbolTableRecord"), (100, "AcDbBlockTableRecord"), (2, name)]);
    }
    o.all(&[(0, "ENDTAB"), (0, "ENDSEC"), (0, "SECTION"), (2, "BLOCKS")]);
    for (of, name) in [(MODEL, "*Model_Space"), (PAPER, "*Paper_Space")] {
        for kind in ["BLOCK", "ENDBLK"] {
            o.put(0, kind);
            o.handle(5);
            o.put(330, format!("{of:X}"));
            o.all(&[(100, "AcDbEntity"), (8, "0")]);
            if kind == "ENDBLK" { o.put(100, "AcDbBlockEnd"); continue }
            o.all(&[(100, "AcDbBlockBegin"), (2, name), (70, "0")]);
            o.point(10, [0.0; 2]);
            o.all(&[(3, name), (1, "")]);
        }
    }
    o.all(&[(0, "ENDSEC"), (0, "SECTION"), (2, "ENTITIES")]);
    for l in layers { for p in &l.paths { o.path(&l.name, p); } }
    o.all(&[(0, "ENDSEC"), (0, "SECTION"), (2, "OBJECTS")]);
    let mut dictionary = |of: usize| {
        o.put(0, "DICTIONARY");
        let h = o.handle(5);
        o.put(330, format!("{of:X}"));
        o.all(&[(100, "AcDbDictionary"), (281, "1")]);
        // the root names its one entry, which is written next
        if of == 0 { o.put(3, "ACAD_GROUP"); o.put(350, format!("{:X}", h + 1)); }
        h
    };
    let root = dictionary(0);
    dictionary(root);
    o.all(&[(0, "ENDSEC"), (0, "EOF")]);

    let mut head = Out { text: String::new(), handle: 0 };
    head.all(&[(0, "SECTION"), (2, "HEADER"), (9, "$ACADVER"), (1, "AC1015"),
               (9, "$DWGCODEPAGE"), (3, "ANSI_1252"), (9, "$HANDSEED")]);
    head.put(5, format!("{:X}", o.handle));
    head.put(9, "$INSUNITS");
    head.put(70, insunits);
    head.put(9, "$MEASUREMENT");
    head.put(70, metric as u8);
    head.put(9, "$EXTMIN");
    head.point(10, [x[0], y[0]]);
    head.put(9, "$EXTMAX");
    head.point(10, [x[1], y[1]]);
    head.put(0, "ENDSEC");
    Ok(head.text + &o.text)
}
