//! **A drawing's sheet as pixels** (`solventc drawing.svd --png sheet.png`, #319): the SVG the core
//! writes of it, rasterised without a browser, so a sheet can be looked at from a terminal.
//!
//! It draws what the core's writer writes and nothing else: `line`, `polyline`, `polygon`,
//! `circle`, a `path` of moves, lines and arcs, and `text` — an element it does not know is
//! refused by name, never left out, so the picture is of the whole sheet or is none.  A stroke is
//! the distance to it, its caps and corners round as the sheet's are; a fill is sampled.  Lettering
//! is a single-stroke hand of the module's own (`glyph`), as a plotter's is: the SVG names the
//! reader's own font, and a terminal has none to ask for.

use gcs_core::fmath::Det;

/// A sheet's pixels: its width, its height, and three bytes a pixel, row by row from the top.
pub struct Pixels {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

type P = (f64, f64);

/// The sheet `svg` drawn on white, its longer side `size` pixels.
pub fn render(svg: &str, size: usize) -> Result<Pixels, String> {
    let mut canvas: Option<Canvas> = None;
    let mut groups: Vec<Vec<(String, String)>> = Vec::new();
    let mut rest = svg;
    while let Some(lo) = rest.find('<') {
        let end = rest[lo..].find('>').ok_or("the sheet's SVG ends inside an element")? + lo;
        let tag = &rest[lo + 1..end];
        rest = &rest[end + 1..];
        if let Some(name) = tag.strip_prefix('/') {
            if name == "g" { groups.pop(); }
            continue;
        }
        let closed = tag.ends_with('/');
        let (name, own) = element(tag.trim_end_matches('/'))?;
        // what an element says of itself, else what the groups it stands in say
        let attr = |key: &str| own.iter().chain(groups.iter().rev().flatten())
            .find(|(k, _)| k == key).map(|(_, v)| v.as_str());
        // a coordinate is an element's own; left out it is 0
        let number = |key: &str| match own.iter().find(|(k, _)| k == key) {
            Some((_, v)) => numbers(v)?.first().copied().ok_or(format!("`{key}` is no number")),
            None => Ok(0.0),
        };
        if name == "svg" {
            let page = numbers(attr("viewBox").ok_or("the sheet's SVG has no viewBox")?)?;
            let [_, _, w, h] = page[..] else { return Err("the sheet's viewBox is not four numbers".into()) };
            canvas = Some(Canvas::new(w, h, size)?);
            continue;
        }
        let canvas = canvas.as_mut().ok_or("the sheet's SVG begins with no `svg`")?;
        match name {
            "g" => if !closed { groups.push(own); },
            "title" => rest = &rest[rest.find('<').unwrap_or(rest.len())..],
            "text" => {
                let to = rest.find('<').ok_or("a text has no end")?;
                let words = unescape(&rest[..to]);
                rest = &rest[to..];
                let at = placed(attr("transform").unwrap_or(""))?;
                let ink = colour(attr("fill").unwrap_or("#000000"))?;
                let set = Lettering { size: number("font-size")?, at: (number("x")?, number("y")?),
                    middle: attr("text-anchor") == Some("middle"),
                    centred: attr("dominant-baseline") == Some("middle") };
                for line in set.strokes(&words) {
                    canvas.pen(&line.into_iter().map(&at).collect::<Vec<_>>(), 0.09 * set.size);
                }
                canvas.ink(ink);
            }
            "line" | "polyline" | "polygon" | "circle" | "path" => {
                let mut runs = match name {
                    "line" => vec![vec![(number("x1")?, number("y1")?), (number("x2")?, number("y2")?)]],
                    "circle" => {
                        let (c, r) = ((number("cx")?, number("cy")?), number("r")?);
                        vec![arc(c, r, 0.0, std::f64::consts::TAU)]
                    }
                    "path" => path(attr("d").unwrap_or(""))?,
                    _ => vec![numbers(attr("points").unwrap_or(""))?.chunks_exact(2)
                        .map(|p| (p[0], p[1])).collect()],
                };
                match attr("fill").unwrap_or("#000000") {
                    "none" => {}
                    // a circle the writer strokes stands in a group that fills nothing
                    fill => { canvas.fill(&runs); canvas.ink(colour(fill)?); }
                }
                let Some(stroke) = attr("stroke").filter(|s| *s != "none") else { continue };
                if name == "polygon" {
                    for r in &mut runs { r.extend(r.first().copied()); }
                }
                let width = numbers(attr("stroke-width").unwrap_or("1"))?.first().copied().unwrap_or(1.0);
                let dash = numbers(attr("stroke-dasharray").unwrap_or(""))?;
                for r in &runs {
                    for piece in dashed(r, &dash) { canvas.pen(&piece, width); }
                }
                canvas.ink(colour(stroke)?);
            }
            other => return Err(format!("a sheet's `{other}` cannot be drawn as pixels")),
        }
    }
    let c = canvas.ok_or("the drawing wrote no SVG")?;
    Ok(Pixels { width: c.w, height: c.h, rgb: c.rgb })
}

/// An element's name and its attributes, their values unescaped.
fn element(tag: &str) -> Result<(&str, Vec<(String, String)>), String> {
    let (name, mut rest) = tag.split_once(char::is_whitespace).unwrap_or((tag, ""));
    let mut out = Vec::new();
    while let Some((key, after)) = rest.split_once("=\"") {
        let (value, after) = after.split_once('"').ok_or("an attribute has no closing quote")?;
        out.push((key.trim().to_string(), unescape(value)));
        rest = after;
    }
    Ok((name, out))
}

fn unescape(s: &str) -> String {
    s.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'")
        .replace("&amp;", "&")
}

/// The numbers of a list, separated by commas or spaces.
fn numbers(s: &str) -> Result<Vec<f64>, String> {
    s.split([',', ' ']).filter(|t| !t.is_empty())
        .map(|t| t.parse::<f64>().ok().filter(|v| v.is_finite())
            .ok_or_else(|| format!("`{t}` is not a number in the sheet's SVG")))
        .collect()
}

/// `#rgb`, `#rrggbb` or `#rrggbbaa`: its colour, and how much of it covers.
fn colour(s: &str) -> Result<([f64; 3], f64), String> {
    let bad = || format!("`{s}` is not a colour in the sheet's SVG");
    let hex = s.strip_prefix('#').filter(|h| h.bytes().all(|b| b.is_ascii_hexdigit())).ok_or_else(bad)?;
    let digits: Vec<f64> = hex.chars().map(|c| c.to_digit(16).unwrap_or(0) as f64).collect();
    let v: Vec<f64> = match digits.len() {
        3 => digits.iter().map(|d| 17.0 * d).collect(),
        6 | 8 => digits.chunks(2).map(|p| 16.0 * p[0] + p[1]).collect(),
        _ => return Err(bad()),
    };
    Ok(([v[0], v[1], v[2]], v.get(3).map_or(1.0, |a| a / 255.0)))
}

/// `translate(x y) rotate(deg)`: where it puts a point, as the callouts' numbers are placed.
fn placed(s: &str) -> Result<impl Fn(P) -> P, String> {
    let (mut o, mut turn) = ((0.0, 0.0), 0.0f64);
    for part in s.split(')').map(str::trim).filter(|p| !p.is_empty()) {
        match part.split_once('(').map(|(w, v)| (w, numbers(v))) {
            Some(("translate", Ok(v))) if v.len() == 2 => o = (v[0], v[1]),
            Some(("rotate", Ok(v))) if v.len() == 1 => turn = v[0].to_radians(),
            _ => return Err(format!("a sheet's `{part})` cannot be drawn as pixels")),
        }
    }
    let (s, c) = turn.dsin_cos();
    Ok(move |p: P| (o.0 + p.0 * c - p.1 * s, o.1 + p.0 * s + p.1 * c))
}

/// An arc about `c` from angle `a` through `sweep`, in chords a hundredth of a page pixel off it.
fn arc(c: P, r: f64, a: f64, sweep: f64) -> Vec<P> {
    let step = 2.0 * (1.0 - 0.01 / r.max(0.02)).dacos();
    let n = (sweep.abs() / step).ceil().clamp(1.0, 4096.0) as usize;
    (0..=n).map(|k| {
        let t = a + sweep * k as f64 / n as f64;
        (c.0 + r * t.dcos(), c.1 + r * t.dsin())
    }).collect()
}

/// A path of moves, lines and circular arcs (`M`, `L`, `A`, absolute), each run a polyline.
fn path(d: &str) -> Result<Vec<Vec<P>>, String> {
    let mut runs: Vec<Vec<P>> = Vec::new();
    let mut rest = d.trim();
    while let Some(op) = rest.chars().next() {
        let end = rest[1..].find(['M', 'L', 'A']).map_or(rest.len(), |i| i + 1);
        let v = if op.is_ascii_alphabetic() { numbers(&rest[1..end])? } else { Vec::new() };
        rest = rest[end..].trim_start();
        match (op, &v[..], runs.last_mut()) {
            ('M', &[x, y], _) => runs.push(vec![(x, y)]),
            ('L', &[x, y], Some(run)) => run.push((x, y)),
            ('A', &[r, _, _, large, sweep, x, y], Some(run)) => {
                let (a, b) = (run[run.len() - 1], (x, y));
                run.extend(circular(a, b, r, large != 0.0, sweep != 0.0));
            }
            _ => return Err(format!("a sheet's path `{d}` cannot be drawn as pixels")),
        }
    }
    Ok(runs)
}

/// The circular arc of radius `r` from `a` to `b` as SVG says one: the long way round or the short,
/// its angle rising (clockwise on the page) or falling.
fn circular(a: P, b: P, r: f64, large: bool, rising: bool) -> Vec<P> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let half = 0.5 * dx.dhypot(dy);
    if half == 0.0 || r <= 0.0 { return vec![b] }
    // ends farther apart than a diameter are on the circle they are a diameter of
    let r = r.max(half);
    let off = (r * r - half * half).max(0.0).sqrt() * if large == rising { -1.0 } else { 1.0 };
    let c = (0.5 * (a.0 + b.0) - off * dy / (2.0 * half), 0.5 * (a.1 + b.1) + off * dx / (2.0 * half));
    let from = (a.1 - c.1).datan2(a.0 - c.0);
    let turn = ((b.1 - c.1).datan2(b.0 - c.0) - from).rem_euclid(std::f64::consts::TAU);
    let mut out = arc(c, r, from, if rising { turn } else { turn - std::f64::consts::TAU });
    out[0] = a;
    out.push(b);
    out
}

/// A polyline cut into its dashes: on and off by the lengths in `dash` in turn, an odd list run
/// twice as SVG runs one; whole where there are none.
fn dashed(run: &[P], dash: &[f64]) -> Vec<Vec<P>> {
    let period: f64 = dash.iter().sum();
    if !(period > 1e-3) { return vec![run.to_vec()] }
    let (mut out, mut k, mut left, mut on) = (Vec::new(), 0, dash[0], true);
    let mut piece: Vec<P> = run.first().copied().into_iter().collect();
    for w in run.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = (b.0 - a.0).dhypot(b.1 - a.1);
        let mut at = 0.0;
        while len - at > left {
            at += left;
            let p = (a.0 + (b.0 - a.0) * at / len, a.1 + (b.1 - a.1) * at / len);
            if on { piece.push(p); out.push(std::mem::take(&mut piece)); } else { piece = vec![p]; }
            on = !on;
            k = (k + 1) % dash.len();
            left = dash[k];
        }
        left -= len - at;
        if on { piece.push(b); }
    }
    if on && piece.len() > 1 { out.push(piece); }
    out
}

/// The page as it is drawn: its pixels, and how much of each the ink being laid covers — one
/// element's strokes together, so where two of them cross is no darker than either.
struct Canvas {
    w: usize,
    h: usize,
    /// Pixels to a page unit.
    scale: f64,
    rgb: Vec<u8>,
    cover: Vec<f32>,
    /// The pixels covered by the ink being laid.
    wet: Vec<usize>,
}

impl Canvas {
    fn new(w: f64, h: f64, size: usize) -> Result<Canvas, String> {
        let scale = size as f64 / w.max(h);
        if !scale.is_finite() || w <= 0.0 || h <= 0.0 { return Err("the sheet has no size".into()) }
        let side = |v: f64| ((v * scale).round() as usize).max(1);
        let (w, h) = (side(w), side(h));
        Ok(Canvas { w, h, scale, rgb: vec![255; 3 * w * h], cover: vec![0.0; w * h], wet: Vec::new() })
    }

    fn wet(&mut self, x: usize, y: usize, amount: f64) {
        let i = y * self.w + x;
        if amount <= 0.0 { return }
        if self.cover[i] == 0.0 { self.wet.push(i); }
        self.cover[i] = self.cover[i].max(amount as f32);
    }

    /// The pixels a box in pixel units reaches, those on the page.
    fn reach(&self, lo: P, hi: P) -> (std::ops::Range<usize>, std::ops::Range<usize>) {
        let span = |lo: f64, hi: f64, n: usize| {
            (lo.floor().clamp(0.0, n as f64) as usize)..(hi.ceil().clamp(0.0, n as f64) as usize)
        };
        (span(lo.0, hi.0, self.w), span(lo.1, hi.1, self.h))
    }

    /// A round pen `width` wide drawn along `run`, in page units.
    fn pen(&mut self, run: &[P], width: f64) {
        let r = 0.5 * width * self.scale;
        let at: Vec<P> = run.iter().map(|p| (p.0 * self.scale, p.1 * self.scale)).collect();
        let ends = match at[..] { [p] => vec![[p, p]], _ => at.windows(2).map(|w| [w[0], w[1]]).collect() };
        for [a, b] in ends {
            let d = (b.0 - a.0, b.1 - a.1);
            let dd = d.0 * d.0 + d.1 * d.1;
            let far = r + 1.0;
            let (_, ys) = self.reach((0.0, a.1.min(b.1) - far), (0.0, a.1.max(b.1) + far));
            for y in ys {
                let py = y as f64 + 0.5;
                // the stretch of the row the stroke can reach: a long slant is not its whole box
                let (mut lo, mut hi) = (a.0.min(b.0), a.0.max(b.0));
                if d.1.abs() > 1e-9 {
                    let t = |q: f64| ((q - a.1) / d.1).clamp(0.0, 1.0);
                    let (s, e) = (a.0 + t(py - far) * d.0, a.0 + t(py + far) * d.0);
                    (lo, hi) = (s.min(e), s.max(e));
                }
                let (xs, _) = self.reach((lo - far, 0.0), (hi + far, 0.0));
                for x in xs {
                    let p = (x as f64 + 0.5 - a.0, py - a.1);
                    let t = if dd > 0.0 { ((p.0 * d.0 + p.1 * d.1) / dd).clamp(0.0, 1.0) } else { 0.0 };
                    let off = (p.0 - t * d.0).dhypot(p.1 - t * d.1);
                    // a line finer than a pixel covers what it is of one
                    self.wet(x, y, (r + 0.5 - off).clamp(0.0, (2.0 * r).min(1.0)));
                }
            }
        }
    }

    /// The inside of `runs`, each closed, in page units: a pixel by sixteen points of it.
    fn fill(&mut self, runs: &[Vec<P>]) {
        let edges: Vec<[P; 2]> = runs.iter().filter(|r| r.len() > 2).flat_map(|r| {
            (0..r.len()).map(|i| [r[i], r[(i + 1) % r.len()]])
        }).map(|e| e.map(|p| (p.0 * self.scale, p.1 * self.scale))).collect();
        let (lo, hi) = edges.iter().flatten().fold(((f64::MAX, f64::MAX), (f64::MIN, f64::MIN)),
            |(lo, hi), p| ((lo.0.min(p.0), lo.1.min(p.1)), (hi.0.max(p.0), hi.1.max(p.1))));
        if edges.is_empty() { return }
        let (xs, ys) = self.reach(lo, hi);
        for y in ys {
            let mut row = vec![0u32; xs.len()];
            for s in 0..4 {
                let v = y as f64 + (s as f64 + 0.5) / 4.0;
                let mut at: Vec<f64> = edges.iter().filter(|[a, b]| (a.1 > v) != (b.1 > v))
                    .map(|[a, b]| a.0 + (v - a.1) / (b.1 - a.1) * (b.0 - a.0)).collect();
                at.sort_by(f64::total_cmp);
                for (k, x) in xs.clone().enumerate() {
                    row[k] += (0..4).filter(|t| {
                        let u = x as f64 + (*t as f64 + 0.5) / 4.0;
                        at.partition_point(|&c| c <= u) % 2 == 1
                    }).count() as u32;
                }
            }
            for (k, x) in xs.clone().enumerate() { self.wet(x, y, row[k] as f64 / 16.0); }
        }
    }

    /// What has been covered since the last ink, inked.
    fn ink(&mut self, (colour, alpha): ([f64; 3], f64)) {
        for i in std::mem::take(&mut self.wet) {
            let a = alpha * std::mem::take(&mut self.cover[i]) as f64;
            for k in 0..3 {
                let under = self.rgb[3 * i + k] as f64;
                self.rgb[3 * i + k] = (under + a * (colour[k] - under)).round() as u8;
            }
        }
    }
}

/// How a line of lettering is set: its size, where it stands, and about what of itself.
struct Lettering {
    size: f64,
    at: P,
    /// About its middle, else from its left.
    middle: bool,
    /// About half its height, else on its baseline.
    centred: bool,
}

/// A glyph's unit across and up, in ems: a capital six units high, its widest four across.
const UNIT: P = (0.1, 0.12);
/// The space between two glyphs, in units.
const GAP: f64 = 1.5;

impl Lettering {
    /// The strokes `words` is written in, in page units.
    fn strokes(&self, words: &str) -> Vec<Vec<P>> {
        let glyphs: Vec<(f64, &str)> = words.chars().map(glyph).collect();
        let wide: f64 = glyphs.iter().map(|g| g.0 + GAP).sum::<f64>() - GAP;
        let (ux, uy) = (UNIT.0 * self.size, UNIT.1 * self.size);
        let mut x = self.at.0 - if self.middle { 0.5 * wide * ux } else { 0.0 };
        let base = self.at.1 + if self.centred { 3.0 * uy } else { 0.0 };
        let mut out = Vec::new();
        for (w, strokes) in glyphs {
            for run in strokes.split('|') {
                let run: Vec<P> = run.split_whitespace().map(|p| {
                    let d = |k: usize| (p.as_bytes()[k] - b'0') as f64;
                    (x + d(0) * ux, base - (d(1) - 2.0) * uy)
                }).collect();
                if !run.is_empty() { out.push(run); }
            }
            x += (w + GAP) * ux;
        }
        out
    }
}

/// **A character in the module's hand**: how wide it is, and its strokes, `|` between two, each the
/// points it runs through as two digits, across from its left and up — 2 the baseline, 6 the
/// height of a small letter, 8 of a capital, 0 the foot of a `p`.  One it has no hand for is a box.
fn glyph(c: char) -> (f64, &'static str) {
    match c {
        ' ' | '\u{a0}' | '\u{202f}' | '\u{2009}' => (1.5, ""),
        'A' => (4.0, "02 28 42|14 34"),
        'B' => (4.0, "02 08 38 47 46 35 05|35 44 43 32 02"),
        'C' => (4.0, "47 38 18 07 03 12 32 43"),
        'D' => (4.0, "02 08 28 46 44 22 02"),
        'E' => (3.0, "38 08 02 32|05 25"),
        'F' => (3.0, "38 08 02|05 25"),
        'G' => (4.0, "47 38 18 07 03 12 32 43 45 25"),
        'H' => (4.0, "02 08|42 48|05 45"),
        'I' => (0.0, "02 08"),
        'J' => (3.0, "38 33 22 12 03"),
        'K' => (4.0, "02 08|48 04|15 42"),
        'L' => (3.0, "08 02 32"),
        'M' => (4.0, "02 08 24 48 42"),
        'N' => (4.0, "02 08 42 48"),
        'O' => (4.0, "12 03 07 18 38 47 43 32 12"),
        'P' => (4.0, "02 08 38 47 46 35 05"),
        'Q' => (4.0, "12 03 07 18 38 47 43 32 12|24 42"),
        'R' => (4.0, "02 08 38 47 46 35 05|25 42"),
        'S' => (4.0, "47 38 18 07 06 15 35 44 43 32 12 03"),
        'T' => (4.0, "08 48|28 22"),
        'U' => (4.0, "08 03 12 32 43 48"),
        'V' => (4.0, "08 22 48"),
        'W' => (4.0, "08 12 26 32 48"),
        'X' => (4.0, "02 48|08 42"),
        'Y' => (4.0, "08 25 48|25 22"),
        'Z' => (4.0, "08 48 02 42"),
        'a' => (3.0, "05 16 26 35 32|34 14 03 12 22 33"),
        'b' => (3.0, "08 02|05 16 26 35 33 22 12 03"),
        'c' => (3.0, "35 26 16 05 03 12 22 33"),
        'd' => (3.0, "38 32|35 26 16 05 03 12 22 33"),
        'e' => (3.0, "04 34 35 26 16 05 03 12 32"),
        'f' => (2.0, "28 18 07 02|06 16"),
        'g' => (3.0, "36 31 20 10|35 26 16 05 03 12 22 33"),
        'h' => (3.0, "08 02|05 16 26 35 32"),
        'i' => (0.0, "02 06|08"),
        'j' => (1.0, "16 11 00|18"),
        'k' => (3.0, "08 02|36 03|14 32"),
        'l' => (0.0, "08 02"),
        'm' => (4.0, "02 06|05 16 25 22|25 36 45 42"),
        'n' => (3.0, "02 06|05 16 26 35 32"),
        'o' => (3.0, "12 03 05 16 26 35 33 22 12"),
        'p' => (3.0, "00 06|05 16 26 35 33 22 12 03"),
        'q' => (3.0, "30 36|35 26 16 05 03 12 22 33"),
        'r' => (2.0, "02 06|04 16 26"),
        's' => (3.0, "35 26 16 05 14 24 33 22 12 03"),
        't' => (2.0, "08 03 12 22|06 16"),
        'u' => (3.0, "06 03 12 22 33|36 32"),
        'v' => (4.0, "06 22 46"),
        'w' => (4.0, "06 12 25 32 46"),
        'x' => (3.0, "02 36|06 32"),
        'y' => (4.0, "06 22|46 10"),
        'z' => (3.0, "06 36 02 32"),
        '0' => (4.0, "12 03 07 18 38 47 43 32 12"),
        '1' => (2.0, "07 18 12|02 22"),
        '2' => (4.0, "07 18 38 47 46 02 42"),
        '3' => (4.0, "07 18 38 47 46 35 15|35 44 43 32 12 03"),
        '4' => (4.0, "32 38 04 44"),
        '5' => (4.0, "48 08 05 35 44 43 32 12 03"),
        '6' => (4.0, "47 38 18 07 03 12 32 43 44 35 15 04"),
        '7' => (4.0, "08 48 12"),
        '8' => (4.0, "15 06 07 18 38 47 46 35 15 04 03 12 32 43 44 35"),
        '9' => (4.0, "46 35 15 06 07 18 38 47 43 32 12 03"),
        '.' => (0.0, "02"),
        ',' => (1.0, "12 01"),
        ':' => (0.0, "02|05"),
        ';' => (1.0, "12 01|15"),
        '\'' | '\u{2018}' | '\u{2019}' | '\u{2032}' => (0.0, "08 06"),
        '"' | '\u{201c}' | '\u{201d}' | '\u{2033}' => (1.0, "08 06|18 16"),
        '`' => (1.0, "08 17"),
        '(' => (1.0, "19 07 03 11"),
        ')' => (1.0, "09 17 13 01"),
        '[' => (1.0, "19 09 01 11"),
        ']' => (1.0, "09 19 11 01"),
        '{' => (2.0, "29 18 16 05 14 12 21"),
        '}' => (2.0, "09 18 16 25 14 12 01"),
        '-' | '\u{2010}' | '\u{2011}' => (2.0, "05 25"),
        '\u{2013}' | '\u{2212}' => (4.0, "05 45"),
        '\u{2014}' => (6.0, "05 65"),
        '_' => (4.0, "01 41"),
        '+' => (4.0, "05 45|27 23"),
        '=' => (4.0, "06 46|04 44"),
        '±' => (4.0, "06 46|28 24|02 42"),
        '×' => (4.0, "03 47|07 43"),
        '÷' => (4.0, "05 45|27|23"),
        '*' => (4.0, "28 24|07 45|05 47"),
        '/' => (3.0, "02 38"),
        '\\' => (3.0, "08 32"),
        '|' => (0.0, "09 01"),
        '<' => (4.0, "47 05 43"),
        '>' => (4.0, "07 45 03"),
        '≤' => (4.0, "48 06 44|02 42"),
        '≥' => (4.0, "08 46 04|02 42"),
        '≈' => (4.0, "06 17 36 47|03 14 33 44"),
        '~' => (4.0, "05 16 35 46"),
        '^' => (4.0, "06 28 46"),
        '!' => (0.0, "08 04|02"),
        '?' => (3.0, "07 18 28 37 36 14|12"),
        '#' => (4.0, "12 18|32 38|06 46|04 44"),
        '$' => (4.0, "47 38 18 07 06 15 35 44 43 32 12 03|29 21"),
        '%' => (4.0, "02 48|08 07 17 18 08|32 33 43 42 32"),
        '&' => (4.0, "42 07 18 27 04 03 12 22 44"),
        '@' => (4.0, "36 33 43 47 38 18 07 03 12 32|36 26 15 14 23 33"),
        '⌀' | 'Ø' | '∅' | 'ø' => (4.0, "12 03 07 18 38 47 43 32 12|02 48"),
        '°' => (2.0, "08 19 28 17 08"),
        '·' | '•' => (0.0, "05"),
        '…' => (4.0, "02|22|42"),
        'µ' | 'μ' => (3.0, "00 06|03 12 22 33|36 32"),
        'π' => (4.0, "06 46|16 12|36 32"),
        '→' => (4.0, "05 45|36 45 34"),
        '←' => (4.0, "05 45|16 05 14"),
        '²' => (2.0, "08 19 28 06 26"),
        '³' => (2.0, "09 29 17 27 26 06"),
        '½' => (4.0, "09 06|02 48|34 44 32 42"),
        _ => (4.0, "02 08 48 42 02"),
    }
}
