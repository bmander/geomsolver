//! **What a document's objects are cut from** (#940, `solventc --parts`): each part — the objects
//! of one binding, and the copies of one solid a motion carries, being one part placed where each
//! stands, as `--step-assembly` writes them — with how many there are and the box it is cut from,
//! its three sides longest first (a board's length, width and thickness), in the document's units.
//! Most of a bill of materials, and a lumber build's cut list.
//!
//! The box is the part's own, whichever way it stands in the assembly: the smallest of the boxes
//! square to its faces (each pair of the largest flat faces' normals, and its own axes), so a
//! rafter pitched at 25° is its board's length, not the box round it in the world.

use crate::model::Sketch;
use crate::solid::ApproximationPolicy;
use crate::plane::Basis;
use crate::space::dot;
use crate::json::{object, Json};

/// One part, and the objects that are it.
#[derive(Clone, Debug, PartialEq)]
pub struct Stock {
    /// What the part is called: an instance's solid by its name in the component (`post`), any
    /// other object by the name the document gives it, a copy by what it is a copy of.
    pub name: String,
    /// The box's sides, longest first, in the document's units.
    pub size: [f64; 3],
    /// Each object that is this part, by the name a reader writes (`bent_a.post`).
    pub objects: Vec<String>,
}

/// **The document's parts and what each is cut from**, longest first, or the first object that
/// would not evaluate, said why.
pub fn cut_list(sk: &Sketch) -> Result<Vec<Stock>, String> {
    Ok(rows(sk, &crate::overview::objects(sk))?.into_iter().map(|r| r.stock).collect())
}

/// A row of the cut list, and the solids it counts: a list for each binding it holds, since two
/// that are one row by name, box and volume need not be one shape (`flat` tells them apart).
#[derive(Clone, Debug)]
pub struct Row {
    pub stock: Stock,
    pub solids: Vec<Vec<usize>>,
}

/// **The cut list of `objects` with what it was read from** (`cut_list`): one reading of what a
/// part is, how many there are and what it is called, for every output that counts parts.
pub fn rows(sk: &Sketch, objects: &[usize]) -> Result<Vec<Row>, String> {
    // by binding first, each part with its volume; a binding's object evaluated once
    let mut parts: Vec<(Row, f64)> = Vec::new();
    // (and only those made alike: one a statement outside its component has changed is its own, #1948)
    let mut by_key: std::collections::BTreeMap<String, Vec<(usize, usize)>> = Default::default();
    for &i in objects {
        let own = crate::colours::built(sk, i);
        let same = by_key.entry(crate::colours::part(sk, own)).or_default();
        let called = sk.solid_name(i);
        if let Some(&(_, k)) = same.iter().find(|&&(j, _)| j == own || sk.alike(j, own)) {
            parts[k].0.stock.objects.push(called);
            parts[k].0.solids[0].push(i);
            continue;
        }
        let solid = sk.evaluated_solid(i, ApproximationPolicy::Report)
            .map_err(|why| format!("`{called}`: {why}"))?;
        let mut points: Vec<[f64; 3]> =
            solid.boundary().iter().flat_map(|p| p.pts.iter().copied()).collect();
        points.sort_by(|a, b| a.iter().zip(b).map(|(x, y)| x.total_cmp(y))
            .find(|o| o.is_ne()).unwrap_or(std::cmp::Ordering::Equal));
        points.dedup();
        // a flat face says which way the box may stand; a curved one's facets do not
        let normals = solid.boundary().iter().filter(|p| !p.smooth).map(|p| (p.n, p.area()));
        // a copy is called what it is a copy of
        let name = match &sk.solids[own].binding {
            Some(b) => crate::vocab::public_path(
                sk.solids[own].name.strip_prefix(b.at.as_str()).unwrap_or(&sk.solids[own].name)),
            None => sk.solid_name(own),
        };
        let size = oriented(&points, normals);
        same.push((own, parts.len()));
        let stock = Stock { name, size, objects: vec![called] };
        parts.push((Row { stock, solids: vec![vec![i]] }, solid.volume()));
    }
    // then the parts no binding made one that are one all the same: called alike in their
    // components (`one.body`, `two.body`), and of one box and one volume — two boards of one cut
    let mut out: Vec<(Row, f64)> = Vec::new();
    for (r, volume) in parts {
        let s = &r.stock;
        let tol = 1e-6 * s.size[0].max(1e-300);
        let alike = |o: &(Row, f64)| leaf(&o.0.stock.name) == leaf(&s.name)
            && (0..3).all(|k| (o.0.stock.size[k] - s.size[k]).abs() <= tol)
            && (o.1 - volume).abs() <= 1e-6 * volume.abs().max(1e-300);
        match out.iter_mut().find(|o| alike(o)) {
            Some((o, _)) => {
                if o.stock.name != s.name { o.stock.name = leaf(&s.name).to_string(); }
                o.stock.objects.extend(r.stock.objects);
                o.solids.extend(r.solids);
            }
            None => out.push((r, volume)),
        }
    }
    let mut out: Vec<Row> = out.into_iter().map(|(r, _)| r).collect();
    out.sort_by(|a, b| b.stock.size[0].total_cmp(&a.stock.size[0])
        .then(a.stock.name.cmp(&b.stock.name)));
    Ok(out)
}

/// What a part is called within whatever holds it: `body` of `one.body`, `post[1]` of
/// `bent.post[1]`.
fn leaf(name: &str) -> &str {
    name.rsplit('.').next().unwrap_or(name)
}

/// How many of the largest face directions the box is tried square to.
const DIRECTIONS: usize = 24;

/// **The smallest box square to a solid's faces** round `points`: its sides, longest first.  Tried
/// square to each pair of the `DIRECTIONS` directions with the most flat face facing them, and to
/// the solid's own axes, and where every flat face faces one way (a disc's two), to that way; a
/// body with no flat face (a ball) is boxed square to its axes.
pub fn oriented(points: &[[f64; 3]], faces: impl Iterator<Item = ([f64; 3], f64)>) -> [f64; 3] {
    // each direction, either way, with the area facing it
    let mut dirs: Vec<([f64; 3], f64)> = Vec::new();
    for (n, a) in faces {
        let Some(n) = crate::plane::unit(n) else { continue };
        match dirs.iter_mut().find(|(d, _)| dot(*d, n).abs() > 1.0 - 1e-9) {
            Some((_, total)) => *total += a,
            None => dirs.push((n, a)),
        }
    }
    dirs.sort_by(|a, b| b.1.total_cmp(&a.1));
    dirs.truncate(DIRECTIONS);
    let mut frames: Vec<[[f64; 3]; 3]> = vec![[[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]];
    for (i, &(a, _)) in dirs.iter().enumerate() {
        for &(b, _) in &dirs[i + 1..] {
            if dot(a, b).abs() > 1.0 - 1e-6 { continue }
            if let Some(f) = Basis::explicit(a, b) { frames.push([f.u, f.v, f.normal()]); }
        }
    }
    // all its flat faces facing one way (a disc's two), any turn about it: a disc stood at an angle
    // is boxed at its own thickness
    if let [(n, _)] = dirs[..] {
        let f = crate::brep::geom::Frame::about([0.0; 3], n);
        frames.push([f.x, f.y, f.z]);
    }
    let mut best: Option<(f64, [f64; 3])> = None;
    for f in frames {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in points {
            for k in 0..3 {
                let t = dot(*p, f[k]);
                lo[k] = lo[k].min(t);
                hi[k] = hi[k].max(t);
            }
        }
        let mut size = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
        if size.iter().any(|s| !s.is_finite()) { continue }
        size.sort_by(|a, b| b.total_cmp(a));
        let volume = size[0] * size[1] * size[2];
        // a smaller box by more than rounding, else the shorter longest side
        let better = best.is_none_or(|(v, s)| volume < v * (1.0 - 1e-9)
            || (volume <= v * (1.0 + 1e-9) && size[0] < s[0] * (1.0 - 1e-9)));
        if better { best = Some((volume, size)); }
    }
    best.map_or([0.0; 3], |(_, s)| s)
}

/// **The cut list as a reader is told it**: a heading, then a line a part — how many, what it
/// is, its sides longest first in the document's unit, and the objects that are it.
pub fn text(sk: &Sketch, parts: &[Stock]) -> Vec<String> {
    let count: usize = parts.iter().map(|p| p.objects.len()).sum();
    let unit = sk.units.name();
    let mut out = vec![format!("cut list: {}, {} (length × width × thickness, {unit})",
        crate::boundary::count(parts.len(), "part"), crate::boundary::count(count, "object"))];
    let fig = |v: f64| crate::expr::reading(crate::constraints::SpecKind::Length, v);
    for p in parts {
        out.push(format!("  {} × {}: {} × {} × {} — {}", p.objects.len(), p.name, fig(p.size[0]),
            fig(p.size[1]), fig(p.size[2]), p.objects.join(", ")));
    }
    out
}

/// **The cut list as JSON**: per part, its `name`, `count`, `length`, `width` and `thickness` in
/// the document's `unit`, and its `objects`.
pub fn json(sk: &Sketch, parts: &[Stock]) -> Json {
    Json::Arr(parts.iter().map(|p| object([
        ("name", p.name.as_str().into()),
        ("count", Json::Int(p.objects.len() as i64)),
        ("length", Json::Num(p.size[0])),
        ("width", Json::Num(p.size[1])),
        ("thickness", Json::Num(p.size[2])),
        ("unit", sk.units.name().into()),
        ("objects", Json::Arr(p.objects.iter().map(|o| o.as_str().into()).collect())),
    ])).collect())
}
