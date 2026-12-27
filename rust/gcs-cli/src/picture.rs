//! **`--png`: what the workspace shows, without a browser or a GPU** (#541).
//!
//! A part is checked by looking at it, and where agents work there is no page to look at.  So
//! the CLI draws what the box draws (`web/src/app/box3d.ts`): the objects the workspace shows
//! (`overview::shown_objects`), each the mesh the core cuts it to there
//! (`ApproximationPolicy::Mesh`, `solid::mesh_unit`; a swept one's of its exact build where the
//! kernel builds one, as the box replaces its field's preview), placed by its own placement,
//! with the edges the box inks over it (`EvaluatedSolid::drawn`: its B-rep's own, the sharp ones
//! dark and the tangent ones lighter, #668) — and its silhouettes, which the box finds a pixel at
//! a time and a picture is given as curves.  Opened on a part file, that is its `preview`: the
//! solids the preview builds, about the world's origin, as the workspace opens the file.
//!
//! **A depth buffer, not a painter's sort.**  Each triangle is scan-converted at twice the
//! picture's resolution and kept per pixel where it is nearest the eye, then the edges are drawn
//! where nothing stands nearer than they do, and the whole is averaged down.  A centroid sort
//! draws a small face behind a big one through it; this cannot.
//!
//! **A section** (`--section`) is the core's too: each solid cut by the plane where it stands
//! (`EvaluatedSolid::section`), the side the plane's normal points to taken away, by the core's
//! rule of what a cut keeps (`Section::height`, `clip`).  What is left is drawn as before, every
//! sample of a triangle the cut takes away left out (its height above the plane is linear across
//! it, so this is the triangle clipped exactly), each edge cut where it crosses; the face the cut
//! leaves is filled hatched, as a draughtsman marks a cut face, and its loops inked as corners.
//! A slab (`PLANE±LENGTH`) is two such cuts facing apart, each drawn under the other: a sample, an
//! edge or a cut face is kept where every cut keeps it but its own.
//!
//! **Nothing here is geometry the core has not already given.**  The eye is the core's
//! (`workspace::eye_frame`, the box's camera; a named view is a sheet's, `drawing::named_view`),
//! the triangles, normals and edges are the evaluated solid's as the box is handed them
//! (`EvaluatedSolid::drawn`), its silhouettes the ones a drawing's views draw
//! (`EvaluatedSolid::outline`), and what is left — projecting, filling, shading and an
//! encoder — is a renderer's.

use gcs_core::model::Sketch;
use gcs_core::overview::workspace::{eye_frame, look_at};
use gcs_core::plane::Basis;
use gcs_core::solid::ApproximationPolicy;
use gcs_core::space::{dot, normalised};

/// The eye a picture is taken from, as the box's orbit holds it: a bearing and an elevation.
#[derive(Clone, Copy, Debug)]
pub struct Eye {
    pub az: f64,
    pub el: f64,
}

/// The eye a document with solids opens with (`view.ts`'s `THREE_QUARTER`): what `--png` draws
/// unless told otherwise.
pub const HOME: Eye = Eye { az: -std::f64::consts::PI / 3.0, el: std::f64::consts::PI / 6.0 };

/// The eye `--view` names: a view a sheet names (`front`, `back`, `right`, `left`, `top`,
/// `bottom`, `isometric`) square on, `home` the workspace's opening view, or a bearing and an
/// elevation in degrees, `az,el`.
pub fn eye(name: &str) -> Result<Eye, String> {
    if name == "home" { return Ok(HOME); }
    if let Some(b) = gcs_core::drawing::named_view(name) {
        let (az, el) = look_at(&b);
        return Ok(Eye { az, el });
    }
    let degrees = |v: &str| v.trim().parse::<f64>().ok().filter(|x| x.is_finite());
    name.split_once(',').and_then(|(az, el)| Some((degrees(az)?, degrees(el)?)))
        .map(|(az, el)| Eye { az: az.to_radians(), el: el.clamp(-90.0, 90.0).to_radians() })
        .ok_or_else(|| format!("--view needs front, back, right, left, top, bottom, isometric, home \
            or az,el in degrees, not `{name}`"))
}

/// What `--png` was asked for.
pub struct Ask<'a> {
    pub eye: Eye,
    /// The picture's longer side, in pixels.
    pub size: usize,
    /// `--solid`: one solid, or the objects of one instance, rather than every object shown.
    pub solid: Option<&'a str>,
    /// `--hide`: the objects to leave out, each by a name and everything under it (a cutaway).
    pub hide: &'a [String],
    /// `--zoom`: the objects the picture is fitted to, each by a name and everything under it, the
    /// rest still drawn where they come into it; none, every object drawn.
    pub zoom: &'a [String],
    /// `--section`: the planes in the world each solid is cut by, each taking away the side its
    /// normal points to — none, one, or two facing apart that keep a slab between them.
    pub section: Vec<Basis>,
    /// Each object's colour, its part's (`colours::parts`, #676): the workspace's.
    pub colours: &'a std::collections::BTreeMap<usize, [u8; 3]>,
    /// The export tolerance a sliver is read against (`--tolerance`; the fabrication tolerance
    /// where none is given).
    pub tolerance: Option<gcs_core::solid::export::Tolerance>,
}

/// The solids a picture draws: the one `--solid` names (else the objects under that name), or
/// every object the workspace shows; less those `--hide` names.
fn chosen(sk: &Sketch, ask: &Ask) -> Result<Vec<usize>, String> {
    let mut v = match ask.solid {
        Some(n) => match crate::pick_solid(sk, Some(n)) {
            Ok(i) => vec![i],
            Err(m) => {
                let v: Vec<usize> = gcs_core::overview::objects(sk).into_iter()
                    .filter(|&i| crate::solid_under(sk, i, n)).collect();
                if v.is_empty() { return Err(m); }
                v
            }
        },
        None => gcs_core::overview::shown_objects(sk),
    };
    for h in ask.hide {
        if !(0..sk.solids.len()).any(|i| crate::solid_under(sk, i, h)) {
            return Err(format!("no solid called `{h}` to hide"));
        }
    }
    v.retain(|&i| !ask.hide.iter().any(|h| crate::solid_under(sk, i, h)));
    if v.is_empty() { return Err("this document has no solid to draw".into()); }
    for z in ask.zoom {
        if !v.iter().any(|&i| crate::solid_under(sk, i, z)) {
            return Err(format!("no solid drawn is called `{z}` to zoom to"));
        }
    }
    Ok(v)
}

/// The paper behind and the ink of an edge, sharp and tangent: the box's background, edge and
/// tangent (`box3d.ts`'s `INK`).
const PAPER: [u8; 3] = [250, 250, 250];
const EDGE: [u8; 3] = [43, 47, 53];
const TANGENT: [u8; 3] = [143, 149, 157];

/// A solid's colour: its part's, as the workspace shades it (`Ask::colours`), so every placement
/// of one part is one colour and a part keeps it in a cutaway or alone.  A solid that is no
/// object (an operand drawn by `--solid`) takes its name's (`colours::of_name`).
fn pigment(colours: &std::collections::BTreeMap<usize, [u8; 3]>, i: usize, name: &str) -> [f64; 3] {
    colours.get(&i).copied().unwrap_or_else(|| gcs_core::colours::of_name(name)).map(f64::from)
}

/// A cut face's hatching: a line every `HATCH` samples across the picture, `HATCH_INK` of them
/// wide, darker by `HATCH_SHADE`.
const HATCH: usize = 14;
const HATCH_INK: usize = 3;
const HATCH_SHADE: f64 = 0.62;

/// How many samples a side each pixel is averaged from.
const SAMPLES: usize = 2;
/// The margin round the drawing, as a fraction of the picture's longer side.
const MARGIN: f64 = 0.04;
/// The light: mostly from over the eye's left shoulder, and how much falls everywhere.
const AMBIENT: f64 = 0.38;
const LIGHT: [f64; 3] = [-0.35, 0.55, 0.76];

/// The eye's coordinates — across, up, toward the viewer — of a solid's own: each a row of the
/// placement's rotation seen by the eye, and where its origin stands along it.
type Frame = [([f64; 3], f64); 3];

fn seen(f: &Frame, p: [f64; 3]) -> [f64; 3] {
    f.map(|(row, at)| dot(row, p) + at)
}

/// What a picture is, beside its PNG: each solid that did not evaluate, with the core's reason
/// (left out of the picture, as the box leaves it out), each drawn from its field or its facet
/// term rather than its exact build, in the core's words (`report::unbuilt_text`, #762), and each
/// sliver a drawn solid's exact build holds (`brep::export::slivers_drawn`, #836).
pub struct Drawn {
    pub png: Vec<u8>,
    pub missing: Vec<String>,
    pub unbuilt: Vec<String>,
    /// Each sliver a drawn solid's exact build holds, in the core's words (#836).
    pub slivers: Vec<String>,
    /// Each solid with no material, so none in the picture, and what emptied it, in the core's
    /// words (`brep::export::empty_drawn`, #1056).
    pub empty: Vec<String>,
}

/// The picture of what `ask` names, seen from `ask.eye` (`Drawn`).  Each solid to be meshed from
/// its material field is given to `ahead` before it is, in the words `Drawn::unbuilt` holds it in
/// after (`Sketch::field_meshed_ahead`, #961): that refinement is what the picture waits on.
pub fn render(sk: &Sketch, ask: &Ask, ahead: &mut dyn FnMut(String)) -> Result<Drawn, String> {
    let axes = eye_frame(ask.eye.az, ask.eye.el);
    let chosen = chosen(sk, ask)?;
    // a swept object drawn from its exact surface where this kernel builds one, as the workspace
    // replaces its field's preview with it, and from its field only where the build is refused
    // (#614): a field the mesher cannot close leaves out a solid the export builds
    gcs_core::brep::export::supply_exact_where(sk, &|i| chosen.contains(&i));
    // each solid evaluated once, its frame, its colour, its cut and its edges in the eye's
    // coordinates; its triangles are read from its own mesh when they are filled, not copied out
    let (mut solids, mut missing, mut unbuilt, mut slivers) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut empty = Vec::new();
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let mut any = false;
    for i in chosen {
        let refused = sk.field_meshed_ahead(i);
        // a part one of whose rounds is refused is drawn without it, every other step built exactly
        // (#961): a round that cannot exist is of no shape to look at, and the field of one not built
        // yet is a look that may take minutes, or never close; what the drawing's own solid says is
        // not asked
        let without = refused.as_ref()
            .and_then(|_| gcs_core::solid::without::refused(sk, i)).map(|(w, _)| w)
            .filter(|w| w.field_meshed_ahead(i).is_none());
        let whole = without.is_none();
        if let Some(u) = &refused {
            let said = if whole { gcs_core::report::unbuilt_text(sk, i, u) } else { gcs_core::report::without_text(sk, i, u) };
            ahead(said.clone());
            if !whole { unbuilt.push(said); }
        }
        let sk = without.as_ref().unwrap_or(sk);
        let solid = match sk.evaluated_solid(i, ApproximationPolicy::Mesh) {
            Ok(s) => s,
            Err(why) => { missing.push(why); continue; }
        };
        // drawn, but not the solid an export builds: said, so a look is not read as a build
        if let Some(u) = solid.unbuilt() {
            unbuilt.push(gcs_core::report::unbuilt_text(sk, i, u));
        }
        // a sliver its exact build holds, thinner than the export's tolerance: said, as an export
        // of it says it, so a look does not hide what a file of it holds (#836)
        if let Some(s) = gcs_core::brep::export::slivers_drawn(sk, i, ask.tolerance) {
            slivers.push(s.message);
        }
        // no material to draw: the statement that left none said, and not a section blamed for it
        if solid.mesh().positions.is_empty() {
            empty.push(gcs_core::brep::export::empty_drawn(sk, i));
            continue;
        }
        // a piece of it that holds no point, said as an export of it says it (#993)
        empty.extend(gcs_core::brep::export::empty_pieces_said(sk, i));
        any = true;
        let o = solid.origin().0;
        let frame: Frame = axes.map(|e| (solid.vector_to_local(e), dot(e, o)));
        let cuts: Vec<_> = ask.section.iter().map(|c| solid.section(c)).collect();
        let kept = |p: [f64; 3]| cuts.iter().all(|c| c.keeps(p));
        // the picture's sides are those of what it is fitted to, its depth everything's
        let framed = ask.zoom.is_empty() || ask.zoom.iter().any(|z| crate::solid_under(sk, i, z));
        let mut fit = |p: [f64; 3]| {
            let q = seen(&frame, p);
            for k in if framed { 0 } else { 2 }..3 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        };
        for p in solid.mesh().positions.as_chunks::<3>().0 {
            if kept(*p) { fit(*p); }
        }
        // an edge clipped by every cut but those it is drawn for: a cut's own outline lies in it
        let clipped = |a: [f64; 3], b: [f64; 3], own: Option<usize>| cuts.iter().enumerate()
            .filter(|&(k, _)| Some(k) != own)
            .try_fold((a, b), |(a, b), (_, c)| c.clip(a, b));
        // the tangent first, so a sharp edge or a silhouette crossing one is inked over it
        let drawn = solid.drawn();
        let outline = solid.outline(frame[2].0, &[]);
        let mut edges: Vec<([[f64; 3]; 2], [u8; 3])> = drawn.tangent.iter().map(|&[a, b]| (a, b, TANGENT))
            .chain(drawn.sharp.iter().map(|&[a, b]| (a, b, EDGE)))
            .chain(outline.iter().map(|e| (e.a, e.b, EDGE)))
            .filter_map(|(a, b, ink)| clipped(a, b, None).map(|(a, b)| ([seen(&frame, a), seen(&frame, b)], ink)))
            .collect();
        for (k, c) in cuts.iter().enumerate() {
            for p in c.triangles.as_chunks::<3>().0 {
                if cuts.iter().enumerate().all(|(j, d)| j == k || d.keeps(*p)) { fit(*p); }
            }
            edges.extend(c.segments().iter().filter_map(|[a, b]| clipped(*a, *b, Some(k)))
                .map(|(a, b)| ([seen(&frame, a), seen(&frame, b)], EDGE)));
        }
        solids.push((solid, frame, pigment(ask.colours, i, &sk.solids[i].name), edges, cuts));
    }
    if !lo[0].is_finite() {
        if any && (ask.zoom.is_empty() || missing.is_empty()) {
            return Err(match ask.zoom {
                [] => "the section takes away everything there is to draw".into(),
                _ => "the section takes away everything --zoom names".into(),
            });
        }
        return Err(missing.first().or(empty.first()).cloned().unwrap_or_else(|| "this document has no solid to draw".into()));
    }
    // the picture fitted to what it draws, its longer side `size` and its shorter at least half
    let span = [(hi[0] - lo[0]).max(1e-12), (hi[1] - lo[1]).max(1e-12)];
    let size = ask.size as f64;
    let aspect = (span[1] / span[0]).clamp(0.5, 2.0);
    let (w, h) = if aspect <= 1.0 { (size, (size * aspect).round()) } else { ((size / aspect).round(), size) };
    let (w, h) = (w as usize, h as usize);
    let margin = 2.0 * MARGIN * size;
    let scale = ((w as f64 - margin) / span[0]).min((h as f64 - margin) / span[1]) * SAMPLES as f64;
    let (cx, cy) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
    let mut canvas = Canvas::new(w * SAMPLES, h * SAMPLES);
    // a point in the eye's coordinates on the canvas, its depth kept
    let (half_w, half_h) = (canvas.w as f64 / 2.0, canvas.h as f64 / 2.0);
    let place = |p: [f64; 3]| [(p[0] - cx) * scale + half_w, half_h - (p[1] - cy) * scale, p[2]];
    let light = normalised(LIGHT).expect("the light has a direction");
    // a cut face wins a tie with a face of the solid lying in the plane it is cut in
    let tie = ((hi[2] - lo[2]) * 1e-6) as f32;
    // each triangle's corners' heights over the cuts it is drawn under
    let mut away: Vec<[f64; 3]> = Vec::new();
    for (solid, frame, pigment, _, cuts) in &solids {
        let m = solid.mesh();
        let normal = |n: [f64; 3]| frame.map(|(row, _)| dot(row, n));
        for (t, n) in m.positions.as_chunks::<9>().0.iter().zip(m.normals.as_chunks::<9>().0) {
            let corner = |k: usize| [t[3 * k], t[3 * k + 1], t[3 * k + 2]];
            let normal_at = |k: usize| normal([n[3 * k], n[3 * k + 1], n[3 * k + 2]]);
            away.clear();
            away.extend(cuts.iter().map(|c| [0, 1, 2].map(|k| c.height(corner(k)))));
            if away.iter().any(|h| h.iter().all(|&x| x >= 0.0)) { continue; }
            canvas.triangle([0, 1, 2].map(|k| place(seen(frame, corner(k)))),
                            [0, 1, 2].map(normal_at), *pigment, light, Fill::Shaded(&away));
        }
        for (own, c) in cuts.iter().enumerate() {
            let facing = normal(c.normal);
            for t in c.triangles.as_chunks::<9>().0 {
                let corner = |k: usize| [t[3 * k], t[3 * k + 1], t[3 * k + 2]];
                away.clear();
                away.extend(cuts.iter().enumerate().filter(|&(j, _)| j != own)
                    .map(|(_, d)| [0, 1, 2].map(|k| d.height(corner(k)))));
                if away.iter().any(|h| h.iter().all(|&x| x >= 0.0)) { continue; }
                canvas.triangle([0, 1, 2].map(|k| place(seen(frame, corner(k)))), [facing; 3],
                                *pigment, light, Fill::Hatched(&away, tie));
            }
        }
    }
    // an edge is drawn where it is no farther than the surface it bounds, give or take what a
    // sample's width of a steep face spans in depth
    let slack = (hi[2] - lo[2]) * 2e-3 + 2.5 / scale;
    for (_, _, _, edges, _) in &solids {
        for (e, ink) in edges {
            canvas.line(place(e[0]), place(e[1]), slack, *ink);
        }
    }
    Ok(Drawn { png: crate::png::encode(w, h, &canvas.down()), missing, unbuilt, slivers, empty })
}

/// How a triangle is filled: shaded, where it is the solid's own surface, or hatched, where it
/// is a face a cut left, winning a tie in depth by the slack given.  Either way each sample a cut
/// takes away is left out, its corners' heights over each plane given (`Section::height`): a
/// face a cut left is given every cut but its own.
#[derive(Clone, Copy)]
enum Fill<'a> {
    Shaded(&'a [[f64; 3]]),
    Hatched(&'a [[f64; 3]], f32),
}

/// The samples being drawn: a colour and a depth each, the depth `-∞` where nothing is.
struct Canvas {
    w: usize,
    h: usize,
    colour: Vec<[u8; 3]>,
    depth: Vec<f32>,
}

impl Canvas {
    fn new(w: usize, h: usize) -> Canvas {
        Canvas { w, h, colour: vec![PAPER; w * h], depth: vec![f32::NEG_INFINITY; w * h] }
    }

    /// One triangle, its corners on the canvas with their depths and its normals the eye's, each
    /// sample it covers kept where it is the nearest yet: shaded by the normal it interpolates,
    /// so a round face reads round and a flat one (whose three normals agree) flat.  Either side
    /// is lit alike, a sheet's back as its front.
    fn triangle(&mut self, p: [[f64; 3]; 3], n: [[f64; 3]; 3], pigment: [f64; 3], light: [f64; 3],
                fill: Fill) {
        let area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
        if !area.is_finite() || area.abs() < 1e-12 { return; }
        let per = 1.0 / area;
        // the samples whose centres the triangle's box reaches, on the canvas
        let reach = |k: usize, limit: usize| {
            let (a, b) = p.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), q| (a.min(q[k]), b.max(q[k])));
            (a.floor().max(0.0) as usize)..(b.ceil().max(0.0) as usize + 1).min(limit)
        };
        let (xs, ys) = (reach(0, self.w), reach(1, self.h));
        // a sample is covered when it is on the inside of all three edges; one exactly on an edge
        // is the triangle's whose side the area's sign puts it, so neighbours leave no crack
        let edge = |a: [f64; 3], b: [f64; 3], x: f64, y: f64| (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
        for y in ys {
            let sy = y as f64 + 0.5;
            for x in xs.clone() {
                let sx = x as f64 + 0.5;
                let w0 = edge(p[1], p[2], sx, sy) * per;
                let w1 = edge(p[2], p[0], sx, sy) * per;
                let w2 = 1.0 - w0 - w1;
                if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 { continue; }
                let (away, tie) = match fill {
                    Fill::Shaded(away) => (away, 0.0),
                    Fill::Hatched(away, tie) => (away, tie),
                };
                if away.iter().any(|h| w0 * h[0] + w1 * h[1] + w2 * h[2] >= 0.0) { continue; }
                let z = (w0 * p[0][2] + w1 * p[1][2] + w2 * p[2][2]) as f32;
                let k = y * self.w + x;
                if z + tie <= self.depth[k] { continue; }
                self.depth[k] = z.max(self.depth[k]);
                let m: [f64; 3] = std::array::from_fn(|c| w0 * n[0][c] + w1 * n[1][c] + w2 * n[2][c]);
                let lit = normalised(m).map_or(1.0, |m| dot(m, light).abs());
                let mut shade = AMBIENT + (1.0 - AMBIENT) * lit;
                if matches!(fill, Fill::Hatched(..)) && (x + y) % HATCH < HATCH_INK {
                    shade *= HATCH_SHADE;
                }
                self.colour[k] = pigment.map(|c| (c * shade).round().clamp(0.0, 255.0) as u8);
            }
        }
    }
    /// An edge in `ink`, three samples wide, inked wherever nothing stands nearer than it by more than
    /// `slack`.  At a silhouette only the outer side survives the test, the surface turning
    /// toward the eye just inside it, so a stroke any thinner would be half a pixel there.
    fn line(&mut self, a: [f64; 3], b: [f64; 3], slack: f64, ink: [u8; 3]) {
        let steps = (b[0] - a[0]).abs().max((b[1] - a[1]).abs()).ceil().max(1.0);
        if !steps.is_finite() { return; }
        // the stretch of it on the canvas, a stroke's width over: an edge of what stands round a
        // picture zoomed in on a small part runs far past it
        let (mut from, mut to) = (0.0f64, 1.0f64);
        for (k, limit) in [(0, self.w), (1, self.h)] {
            let (low, high) = (-3.0 - a[k], limit as f64 + 3.0 - a[k]);
            let d = b[k] - a[k];
            if d == 0.0 {
                if low > 0.0 || high < 0.0 { return; }
                continue;
            }
            let (x, y) = (low / d, high / d);
            from = from.max(x.min(y));
            to = to.min(x.max(y));
        }
        if from > to { return; }
        for s in (from * steps).floor() as usize..=(to * steps).ceil() as usize {
            let t = s as f64 / steps;
            let q: [f64; 3] = std::array::from_fn(|c| a[c] + t * (b[c] - a[c]));
            let (cx, cy) = ((q[0] - 0.5).round() as isize, (q[1] - 0.5).round() as isize);
            for (dx, dy) in (-1..=1).flat_map(|dx| (-1..=1).map(move |dy| (dx, dy))) {
                let (x, y) = (cx + dx, cy + dy);
                if x < 0 || y < 0 || x >= self.w as isize || y >= self.h as isize { continue; }
                let k = y as usize * self.w + x as usize;
                if (q[2] + slack) as f32 >= self.depth[k] {
                    self.colour[k] = ink;
                }
            }
        }
    }

    /// The picture: each `SAMPLES`-square block of samples averaged into a pixel, three bytes
    /// each.
    fn down(&self) -> Vec<u8> {
        let n = SAMPLES;
        let (w, h) = (self.w / n, self.h / n);
        let mut out = Vec::with_capacity(w * h * 3);
        for y in 0..h {
            for x in 0..w {
                let mut sum = [0.0; 3];
                for j in 0..n {
                    for i in 0..n {
                        let c = self.colour[(y * n + j) * self.w + x * n + i];
                        for k in 0..3 { sum[k] += c[k] as f64; }
                    }
                }
                out.extend(sum.map(|v| (v / (n * n) as f64).round().clamp(0.0, 255.0) as u8));
            }
        }
        out
    }
}
