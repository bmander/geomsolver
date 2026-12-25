#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;
use crate::model::{EntKind, EntRef, Sketch};
use crate::plane::Basis;
use crate::program::SourceMap;
use crate::renderer::Renderer;
use crate::solid::{ApproximationPolicy, PageFrame};
use crate::style::{Classes, Display, Presented, Style};
use std::collections::{BTreeMap, BTreeSet};

/// A solved model and the public names from the same elaboration.
#[derive(Clone, Copy)]
pub struct Model<'a> {
    pub sketch: &'a Sketch,
    pub names: &'a SourceMap,
}

const PX_MM: f64 = 96.0 / 25.4;
fn error(span: Span, message: impl Into<String>) -> Error { Error { span, message: message.into() } }
fn n(v: f64) -> String { crate::json::fmt_g(v, 8) }
fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
        .replace('"', "&quot;").replace('\'', "&apos;")
}
fn split<'a>(target: &'a str, models: &BTreeMap<String, Model<'a>>, span: Span)
    -> Result<(&'a str, &'a str, Model<'a>), Error>
{
    if target.contains('#') {
        return Err(error(span, "drawing references use public names and indices, not internal statement identities"));
    }
    let (alias, path) = target.split_once('.').unwrap_or((target, ""));
    let model = models.get(alias).copied()
        .ok_or_else(|| error(span, format!("no model named `{alias}`")))?;
    Ok((alias, path, model))
}
/// The dimension `dimension m.NAME` asks for: the first, in statement order, of the document's
/// own dimensions whose number is written as the bare name — `distance(w)` over `param w := 60`.
fn written_as(sk: &Sketch, names: &SourceMap, name: &str) -> Option<u32> {
    sk.constraints.iter().filter_map(|c| {
        let site = names.site_of_constraint(c.id).filter(|s| s.path.0.is_empty())?;
        let (_, attr, _) = *c.dimensions().first()?;
        let text = c.written.as_deref().or_else(|| c.expr_text(attr))?;
        (text.trim() == name).then_some((site.span.lo, c.id))
    }).min().map(|(_, id)| id)
}
fn under(name: &str, prefix: &str) -> bool {
    name == prefix || name.strip_prefix(prefix).is_some_and(|s| s.starts_with('.') || s.starts_with('['))
}
fn entities(model: Model<'_>, path: &str) -> Vec<EntRef> {
    if model.names.is_private_path(path) { return Vec::new(); }
    if let Some(e) = model.names.entity_path(model.sketch, path) { return vec![e] }
    model.names.names.iter().filter(|(_, names)| path.is_empty() || names.iter().any(|n| under(&crate::program::public_path(n), path)))
        .map(|(&e, _)| e).collect()
}
/// The uses of the sets a path names (`Sketch::set_uses`, #106): of the set it is, `boundary(k)` as
/// `k`, or of every set in the scope it names.  One written where it is used has no name, and is
/// under no path but by its point.
fn sets(model: Model<'_>, path: &str) -> BTreeSet<usize> {
    if model.names.is_private_path(path) { return BTreeSet::new(); }
    let named = |u| crate::overview::set_name(u)
        .is_some_and(|name| path.is_empty() || under(name, path));
    model.sketch.set_uses.iter().enumerate().filter(|(_, u)| named(u)).map(|(i, _)| i).collect()
}
/// Why a rule naming the set `path` alone styles nothing, where no curve of it is drawn in a plane.
fn no_curve(model: Model<'_>, path: &str, selector: &str) -> Option<String> {
    let of = sets(model, path);
    if of.is_empty() {
        return model.names.sets.contains_key(path).then(|| format!("`{selector}` is a set no point \
            is put on, so nothing of it is drawn, and a style of it has nothing to show"));
    }
    if crate::overview::sets_drawn(model.sketch).iter().any(|(i, _, _)| of.contains(i)) {
        return None;
    }
    let surface = crate::overview::surfaces(model.sketch).iter().any(|(i, _)| of.contains(i));
    Some(match surface {
        true => format!("`{selector}` is drawn as a surface, which is on no sheet, so a style of it \
            has nothing to show; a point drawn in a plane and put on the set draws the curve it \
            is there"),
        false => format!("`{selector}` is drawn as no curve in a plane, so a style of it has nothing \
            to show; the model's report says why"),
    })
}
/// **A view named by a word**, through the world origin: `front`, `back`, `right`, `left`,
/// `top`, `bottom` and `isometric`, as a sheet's `view` names them and `solventc --view` does;
/// `None` for any other name.
pub fn named_view(name: &str) -> Option<Basis> {
    let (u, v) = match name {
        "front" => ([1., 0., 0.], [0., 0., 1.]),
        "back" => ([-1., 0., 0.], [0., 0., 1.]),
        "right" => ([0., 1., 0.], [0., 0., 1.]),
        "left" => ([0., -1., 0.], [0., 0., 1.]),
        "top" => ([1., 0., 0.], [0., 1., 0.]),
        "bottom" => ([1., 0., 0.], [0., -1., 0.]),
        "isometric" => return Some(Basis::explicit([1., -1., 0.], [1., 1., 2.])
            .expect("the built-in isometric axes span a plane")),
        _ => return None,
    };
    Some(Basis { u, v, o: [0.; 3] })
}
/// **A plane a reader names outside a drawing** (`solventc --section`): a view's word through the
/// world origin (`named_view`: `front`, `top`, …), its normal toward that view's eye, or a model
/// plane by its path (`std.top`, `bracket.mid`) as the solve left it.
pub fn plane_named(sk: &Sketch, names: &SourceMap, name: &str) -> Result<Basis, String> {
    if let Some(b) = named_view(name) { return Ok(b); }
    names.entity_path(sk, name)
        .filter(|e| e.kind == EntKind::Frame && sk.frames[e.i()].planar())
        .map(|e| sk.basis(e.i()))
        .ok_or_else(|| format!("`{name}` is not a model plane, nor a view's word (front, back, \
            right, left, top, bottom, isometric)"))
}
/// **A plane square to a world axis** (`solventc --section y=-12.5mm`): `x`, `y` or `z` (0, 1,
/// 2) at `at` along it, its normal the axis's way that points toward `toward` (the eye), so a
/// cut by it takes away what is nearer the eye and its face is seen.  An eye looking along the
/// plane sees no side nearer: the normal is then the axis's own.
pub fn plane_across(axis: usize, at: f64, toward: [f64; 3]) -> Basis {
    let e = |k: usize| std::array::from_fn(|j| if j == k % 3 { 1.0 } else { 0.0 });
    // u × v is the axis: y × z = x, z × x = y, x × y = z
    let (u, v) = (e(axis + 1), e(axis + 2));
    let o = std::array::from_fn(|k| if k == axis { at } else { 0.0 });
    let plane = Basis { u, v, o };
    plane.moved_along(0.0, toward[axis] < -1e-9)
}
fn basis(name: &str, models: &BTreeMap<String, Model<'_>>, span: Span) -> Result<Basis, Error> {
    if let Some(b) = named_view(name) { return Ok(b); }
    let (_, path, model) = split(name, models, span)?;
    let e = model.names.entity_path(model.sketch, path).filter(|e| e.kind == EntKind::Frame)
        .ok_or_else(|| error(span, format!("`{name}` is not a model plane")))?;
    Ok(model.sketch.basis(e.i()))
}

/// The planes other than `p` lying in it and facing the same way, each with its map into `p`:
/// its own basis to lift a point by, and `p`'s to read it in.  A plane facing the other way would
/// draw its curves' turns backwards, and is left out as any other plane is.
fn lying_in(sk: &Sketch, p: usize) -> BTreeMap<usize, (Basis, Basis)> {
    let to = sk.basis(p);
    let tol = 1e-9 * (1.0 + sk.extent());
    (0..sk.frames.len()).filter(|&q| q != p && sk.frames[q].planar()).filter_map(|q| {
        let from = sk.basis(q);
        (from.coplanar(&to, tol) && crate::plane::dot(from.normal(), to.normal()) > 0.0)
            .then_some((q, (from, to)))
    }).collect()
}

/// The plane a sketch view draws: a model plane by its path, and `front` the model's
/// `std.front` — or `None`, every plane's geometry, for a model that has no front plane (a
/// sketch built in code).
fn sketch_plane(name: &str, alias: &str, models: &BTreeMap<String, Model<'_>>, span: Span)
    -> Result<Option<usize>, Error>
{
    let target = if name == "front" { format!("{alias}.std.front") } else { name.to_string() };
    let (_, path, model) = split(&target, models, span)?;
    match model.names.entity_path(model.sketch, path).filter(|e| e.kind == EntKind::Frame) {
        Some(e) => Ok(Some(e.i())),
        None if name == "front" => Ok(None),
        None => Err(error(span, format!("`{name}` is not a model plane"))),
    }
}

fn point(model: Model<'_>, path: &str, span: Span) -> Result<((f64, f64), [f64; 3]), Error> {
    let e = model.names.entity_path(model.sketch, path).filter(|e| e.kind == EntKind::Point)
        .ok_or_else(|| error(span, format!("`{path}` is not a point")))?;
    let sk = model.sketch;
    Ok((sk.point_xy(e.i()), sk.world_point(e.i())))
}

/// A curve on the page, named by what it is of, in its style's ink.
fn polyline(out: &mut String, path: &str, pts: &[(f64, f64)], style: &Style) {
    let places: Vec<String> = pts.iter().map(|p| format!("{},{}", n(p.0), n(p.1))).collect();
    out.push_str(&format!("<polyline data-path=\"{}\" points=\"{}\" stroke=\"{}\" stroke-width=\"{}\"",
        esc(path), places.join(" "), esc(style.color.as_deref().unwrap_or("#000000")),
        n(style.width.unwrap_or(1.8))));
    if let Some(dash) = &style.dash {
        let dash: Vec<String> = dash.iter().map(|v| n(*v)).collect();
        out.push_str(&format!(" stroke-dasharray=\"{}\"", dash.join(" ")));
    }
    out.push_str("/>\n");
}

/// How far off an assembly's outline its overall extents stand, in paper millimetres.
const GEN_OFFSET_MM: f64 = 8.0;

/// **The solids a solid view projects** (#940): the solid its target names, or every object
/// under the scope it names — a component's instance, a member, the whole model by its alias —
/// seen together as an assembly is, each part hiding what it stands in front of — and whether
/// it names one solid itself, rather than a scope holding objects.
fn solids_of(model: Model<'_>, path: &str, target: &str, span: Span)
    -> Result<(Vec<usize>, bool), Error>
{
    let named = model.names.entity_path(model.sketch, path);
    if let Some(e) = named.filter(|e| e.kind == EntKind::Solid) {
        return Ok((vec![e.i()], true));
    }
    let objects: BTreeSet<usize> = crate::overview::objects(model.sketch).into_iter().collect();
    let held: BTreeSet<usize> = entities(model, path).into_iter()
        .filter(|e| e.kind == EntKind::Solid && objects.contains(&e.i()))
        .map(|e| e.i()).collect();
    if held.is_empty() {
        return Err(error(span, format!("a solid view names a solid, such as `m.pis.body`, or a \
            model or a component holding objects, which `{target}` does not; use `sketch` for 2D \
            geometry")));
    }
    Ok((held.into_iter().collect(), false))
}

/// The box round what a sketch view draws of `selected` — what its styles show, a point by its
/// own, and the sets `traced` in it — in the plane's coordinates, y up; a plane lying in it mapped
/// there.
fn sketch_bounds(sk: &Sketch, points: &BTreeMap<EntRef, Style>, selected: &[EntRef],
                 lying: &BTreeMap<usize, (Basis, Basis)>,
                 traced: &[(usize, Vec<(f64, f64)>, Style)]) -> Option<[f64; 4]>
{
    let drawn: BTreeSet<EntRef> = sk.drawn().into_iter().collect();
    let corners = selected.iter().copied().filter(|e| drawn.contains(e)).filter(|&e| {
        points.get(&e).cloned().unwrap_or_else(|| sk.style_of(e)).shown()
    }).flat_map(|e| {
        let (x0, y0, x1, y1) = sk.bounds(e);
        let map = crate::program::drawn_plane(sk, e).and_then(|q| lying.get(&q));
        [(x0, y0), (x1, y0), (x0, y1), (x1, y1)].into_iter()
            .filter(|p| p.0.is_finite() && p.1.is_finite())
            .map(move |p| map.map_or(p, |(from, to)| to.view_coords(from.lift(p.0, p.1))))
    });
    let traced = traced.iter().flat_map(|(_, pts, _)| pts.iter().copied());
    crate::renderer::bounds_of(corners.chain(traced))
}

/// The box round what a solid view of `parts` draws, from `frame`, in its coordinates — each
/// part's boundary as the report evaluates it, which a drawing at any scale stands within: what
/// `scale fit` sizes a view by before it is drawn at the scale it finds.
fn solid_bounds(sk: &Sketch, parts: &[usize], frame: Basis, span: Span)
    -> Result<Option<[f64; 4]>, Error>
{
    let solids = parts.iter().map(|&i| sk.evaluated_solid(i, ApproximationPolicy::Report)
        .map_err(|m| error(span, m))).collect::<Result<Vec<_>, _>>()?;
    let page = PageFrame::new(frame);
    Ok(crate::renderer::bounds_of(solids.iter().flat_map(|s| {
        s.boundary().iter().flat_map(|p| p.pts.iter())
            .map(|&p| s.to_page(crate::solid::LocalPoint(p), page).0)
    })))
}

/// The points whose box is the box round what a sketch view strokes of `e`, in the view's
/// coordinates: tight where its plane lies turned in the one drawn, where `sketch_bounds` maps the
/// corners of `e`'s own box.  Nothing for a kind `svg::entity` strokes nothing for.
fn ink(sk: &Sketch, e: EntRef, unit: f64, map: Option<&(Basis, Basis)>,
       polys: &[Vec<(f64, f64)>]) -> Vec<(f64, f64)>
{
    let to = |p: (f64, f64)| map.map_or(p, |(from, to)| to.view_coords(from.lift(p.0, p.1)));
    let i = e.i();
    match e.kind {
        EntKind::Point => vec![to(sk.point_xy(i))],
        EntKind::Line => [sk.lines[i].p1, sk.lines[i].p2].map(|p| to(sk.point_xy(p as usize))).into(),
        EntKind::Circle => {
            let c = to(sk.point_xy(sk.circles[i].center as usize));
            let r = sk.params[sk.circles[i].radius as usize].value.abs();
            vec![(c.0 - r, c.1 - r), (c.0 + r, c.1 + r)]
        }
        EntKind::Arc => {
            let (o, x) = (to((0.0, 0.0)), to((1.0, 0.0)));
            let turn = (x.1 - o.1).datan2(x.0 - o.0);
            sk.arc_extremes_turned(i, turn).into_iter().map(to).collect()
        }
        EntKind::Spline => crate::curve::tessellate(sk, i, unit).into_iter().map(to).collect(),
        EntKind::Curve => polys[i].iter().copied().map(to).collect(),
        EntKind::Face | EntKind::Solid | EntKind::Surface | EntKind::Motion | EntKind::Envelope
        | EntKind::Meshing | EntKind::Traced | EntKind::Axis | EntKind::Frame => Vec::new(),
    }
}

/// How far past an edge of the paper, in millimetres, is past it: well under a stroke's width, and
/// over what a solve or a chord leaves of geometry drawn up to the edge.
const EDGE_MM: f64 = 0.01;

/// **What a view is told whose geometry does not lie within its sheet** (#1373): `drawn` the box
/// round the strokes it shows, on the page in millimetres, y down.  Its dimensions are not
/// weighed: the box `at ANCHOR` and `scale fit` read, which the words offer, is the geometry's.
fn off_sheet(s: &Sheet, v: &View, [x0, y0, x1, y1]: [f64; 4]) -> Option<Warning> {
    let (w, h) = s.size;
    let past: Vec<String> = [(-x0, "left"), (x1 - w, "right"), (-y0, "top"), (y1 - h, "bottom")]
        .into_iter().filter(|&(by, _)| by > EDGE_MM)
        .map(|(by, edge)| format!("{} mm past its {edge} edge", crate::json::fmt_g(by, 4)))
        .collect();
    let (last, rest) = past.split_last()?;
    let past = if rest.is_empty() { last.clone() } else { format!("{} and {last}", rest.join(", ")) };
    let kind = if v.sketch { "sketch" } else if v.cut.is_some() { "section" } else { "view" };
    let off = if x1 < 0.0 || x0 > w || y1 < 0.0 || y0 > h { "lies wholly off" } else { "runs off" };
    Some(Warning { code: OFF_SHEET, span: v.span, message: format!(
        "{kind} `{}` {off} sheet `{}`, reaching {past}: `at center (X, Y)` places what it draws by \
         its middle, and `scale fit (W, H)` sizes it to a box on the paper", v.name, s.name) })
}

/// A sheet drawn, and what it is told though it is.
#[derive(Clone, Debug)]
pub struct Rendered {
    pub svg: String,
    pub warnings: Vec<Warning>,
}

/// `render_sheet`'s SVG alone.
pub fn render(doc: &Document, models: &BTreeMap<String, Model<'_>>, sheet: Option<&str>)
    -> Result<String, Error>
{
    render_sheet(doc, models, sheet).map(|r| r.svg)
}

/// Compile one sheet to SVG. This reads model snapshots, including names and measurements;
/// it never reparses, elaborates, or solves geometry. Paper coordinates are independent of
/// every plane/point in the model. SVG dimensions are physical mm, styles are CSS pixels.
pub fn render_sheet(doc: &Document, models: &BTreeMap<String, Model<'_>>, sheet: Option<&str>)
    -> Result<Rendered, Error>
{
    let s = match sheet {
        Some(name) => doc.sheets.iter().find(|s| s.name == name)
            .ok_or_else(|| error(Span::default(), format!("no sheet named `{name}`")))?,
        None if doc.sheets.len() == 1 => &doc.sheets[0],
        None => return Err(error(Span::default(), "select a sheet when the drawing does not have exactly one")),
    };
    let rules: Vec<_> = doc.styles.iter().chain(&s.styles).collect();
    // An explicit selector is a reference, so misspellings cannot silently lose annotations.
    for r in &rules {
        if !r.selector.starts_with('.') {
            let (_, path, model) = split(&r.selector, models, r.span)?;
            if !entities(model, path).is_empty() { continue }
            if let Some(why) = no_curve(model, path, &r.selector) { return Err(error(r.span, why)) }
            if sets(model, path).is_empty() {
                return Err(error(r.span, format!("style selects no geometry: `{}`", r.selector)));
            }
        }
    }
    let mut out = format!("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{}mm\" height=\"{}mm\" viewBox=\"0 0 {} {}\">\n<title>{}</title>\n",
        n(s.size.0), n(s.size.1), n(s.size.0 * PX_MM), n(s.size.1 * PX_MM), esc(&s.name));
    let mut warnings = Vec::new();
    for v in &s.views {
        // what it draws, each a path of the one model: a picture is of one solved drawing
        let first = v.targets.first().ok_or_else(|| error(v.span, "a view of nothing"))?;
        let (alias, _, model) = split(first, models, v.span)?;
        let mut paths = Vec::new();
        for t in &v.targets {
            let (owner, path, _) = split(t, models, v.span)?;
            if owner != alias {
                return Err(error(v.span, format!("`{first}` and `{t}` are of two models, and a \
                    view is of one")));
            }
            paths.push((path, t));
        }
        let mut selected = Vec::new();
        let mut named_sets = BTreeSet::new();
        for (path, t) in &paths {
            let of = entities(model, path);
            let on = if v.sketch { sets(model, path) } else { BTreeSet::new() };
            if of.is_empty() && on.is_empty() {
                return Err(error(v.span, format!("no geometry named `{t}`")))
            }
            selected.extend(of);
            named_sets.extend(on);
        }
        // a point drawn in several planes is selected with its twins, its images there (§6.7)
        let twins: Vec<EntRef> = model.sketch.twins.iter()
            .filter(|(&p, _)| selected.contains(&EntRef::point(p)))
            .flat_map(|(_, ts)| ts.iter().map(|&t| EntRef::point(t)))
            .collect();
        selected.extend(twins);
        // a sketch draws one plane's geometry in that plane's own coordinates: `from` names it,
        // and the front plane is `std.front` where the model has one
        let plane = if v.sketch {
            sketch_plane(&v.direction, alias, models, v.span)?
        } else {
            None
        };
        // and what is drawn in a plane lying in it, facing the same way — a part drawn in its own
        // frame, turned in the view — mapped into its coordinates, each plane's map read once
        let lying = plane.map(|p| lying_in(model.sketch, p)).unwrap_or_default();
        if let Some(p) = plane {
            let sk = model.sketch;
            selected.retain(|&e| crate::program::drawn_plane(sk, e)
                .is_some_and(|q| q == p || lying.contains_key(&q)));
        }
        // each set the view names, or whose point it draws where the set has no name, traced in the
        // plane drawn or one lying in it (#106)
        let mut traced: Vec<(usize, Vec<(f64, f64)>)> = Vec::new();
        if v.sketch && !model.sketch.set_uses.is_empty() {
            let points: BTreeSet<EntRef> = selected.iter().copied().collect();
            for (i, q, mut pts) in crate::overview::sets_drawn(model.sketch) {
                let u = &model.sketch.set_uses[i];
                let point = EntRef::point(u.point as usize);
                if !named_sets.contains(&i) && !(u.unnamed && points.contains(&point)) { continue }
                if plane.is_some() && q != plane {
                    let Some((from, to)) = q.and_then(|q| lying.get(&q)) else { continue };
                    for p in &mut pts { *p = to.view_coords(from.lift(p.0, p.1)); }
                }
                traced.push((i, pts));
            }
        }
        if selected.is_empty() && traced.is_empty() {
            return Err(error(v.span, format!("no geometry named `{first}`")))
        }
        // The existing sketch/callout painters take presentation on a Sketch. Adapt a private
        // snapshot; the model passed to us stays immutable, even when two drawings disagree.
        let mut sk = model.sketch.clone();
        sk.derived.clear(); sk.placements.clear();
        let mut sheet = crate::style::Sheet::new();
        sheet.insert("point".into(), Style { display: Some(Display::None), ..Style::default() });
        sheet.insert("construction".into(), Style { display: Some(Display::None), ..Style::default() });
        sheet.insert("plane".into(), Style { display: Some(Display::None), ..Style::default() });
        sheet.insert("_svd_unselected".into(), Style { display: Some(Display::None), ..Style::default() });
        // a rule for one view styles that view alone (#461)
        let here = |r: &Rule| r.view.as_ref().is_none_or(|w| *w == v.name);
        for r in rules.iter().filter(|r| here(r)) {
            if let Some(class) = r.selector.strip_prefix('.') {
                sheet.entry(class.into()).or_default().over(&r.style);
            }
        }
        // the whole sheet before any entity is styled by it; a point never carries `_svd…`
        let mut named = Vec::new();
        for (i, r) in rules.iter().enumerate().filter(|(_, r)| !r.selector.starts_with('.'))
            .filter(|(_, r)| here(r))
        {
            let (owner, selector, _) = split(&r.selector, models, r.span)?;
            if owner != alias { continue }
            let class = format!("_svd{i}");
            sheet.insert(class.clone(), r.style.clone());
            named.push((class, selector, &r.style));
        }
        sk.set_sheet(sheet);
        // a set's curve is of no entity: it is drawn as what is `.visible`, and as the rules over it
        // say
        let mut set_classes: BTreeMap<usize, Classes> =
            traced.iter().map(|&(i, _)| (i, Classes::one("visible"))).collect();
        for (class, selector, _) in &named {
            for i in sets(model, selector) {
                if let Some(of) = set_classes.get_mut(&i) { of.0.push(class.clone()); }
            }
        }
        let traced: Vec<(usize, Vec<(f64, f64)>, Style)> = traced.into_iter()
            .map(|(i, pts)| (i, pts, crate::style::resolve(sk.sheet(), &set_classes[&i])))
            .filter(|(_, _, style)| style.shown()).collect();
        let mut point_styles = BTreeMap::<EntRef, Style>::new();
        for (class, selector, style) in named {
            for e in entities(model, selector) {
                if e.kind == EntKind::Point {
                    point_styles.entry(e).or_insert_with(|| sk.style_of(e)).over(style);
                } else { sk.set_class(e, &class, true); }
            }
        }
        let mm_per = model.sketch.units.mm_per();
        let px = |paper: f64| paper * mm_per * PX_MM;
        let mut paper = v.scale.unwrap_or(s.scale);
        // the solids a solid view projects: the one it names, or every object under the scope it
        // names, an assembly's parts seen together (#940)
        let (parts, one) = match v.sketch {
            true => (Vec::new(), false),
            // several are one picture as a scope's are, each part once (#315)
            false => match paths[..] {
                [(path, t)] => solids_of(model, path, t, v.span)?,
                _ => {
                    let mut parts = BTreeSet::new();
                    for (path, t) in &paths { parts.extend(solids_of(model, path, t, v.span)?.0); }
                    (parts.into_iter().collect(), false)
                }
            },
        };
        let frame = if v.sketch { None } else { Some(basis(&v.direction, models, v.span)?) };
        let cut = v.cut.as_ref().map(|p| basis(p, models, v.span)).transpose()?;
        if let (Some(frame), Some(c)) = (frame, cut) {
            if crate::plane::dot(c.normal(), frame.normal()).abs() < 1.0 - 1e-9 {
                return Err(error(v.span, "a section must be viewed parallel to its cutting plane"));
            }
        }
        let project = |paper: f64| -> Result<crate::renderer::Drawing, Error> {
            let unit = 1.0 / px(paper);
            let solids = parts.iter().map(|&i| {
                model.sketch.evaluated_solid(i, ApproximationPolicy::from_unit(unit))
                    .map_err(|m| error(v.span, m))
            }).collect::<Result<Vec<_>, _>>()?;
            let renderers: Vec<Renderer> = solids.iter().map(|s| Renderer::prepare(s)).collect();
            let frame = frame.expect("a solid view has a direction");
            Ok(Renderer::project_together(&renderers, crate::renderer::View {
                frame: PageFrame::new(frame), section: cut,
            }))
        };
        // the box round what the view draws, in the model's units, y up
        let sketch_box = match v.sketch && (v.fit.is_some() || v.anchor.is_some()) {
            true => sketch_bounds(&sk, &point_styles, &selected, &lying, &traced),
            false => None,
        };
        if let Some((w, h)) = v.fit {
            let b = match frame {
                None => sketch_box,
                Some(frame) => solid_bounds(model.sketch, &parts, frame, v.span)?,
            }.ok_or_else(|| error(v.span, "a view drawing nothing has no size to fit"))?;
            let (bw, bh) = ((b[2] - b[0]) * mm_per, (b[3] - b[1]) * mm_per);
            let fits = [(w, bw), (h, bh)].into_iter().filter(|&(_, d)| d > 0.0)
                .map(|(room, d)| room / d).fold(f64::INFINITY, f64::min);
            if !fits.is_finite() {
                return Err(error(v.span, "a view drawing a point has no size to fit"));
            }
            paper = fits;
        }
        let picture = if v.sketch { None } else { Some(project(paper)?) };
        let bbox = if v.sketch { sketch_box } else { picture.as_ref().and_then(|p| p.bounds) };
        let scale = px(paper);
        if !scale.is_finite() || scale <= 0.0 { return Err(error(v.span, "view scale is out of range")) }
        let unit = 1.0 / scale;
        // `at` places the origin, or the point of the view's own box its anchor names (#940)
        let origin = match v.anchor {
            None => (v.at.0 * PX_MM, v.at.1 * PX_MM),
            Some((fx, fy)) => {
                let b = bbox
                    .ok_or_else(|| error(v.span, "a view drawing nothing has no box to place"))?;
                let (x, y) = (b[0] + fx * (b[2] - b[0]), b[3] - fy * (b[3] - b[1]));
                (v.at.0 * PX_MM - x * scale, v.at.1 * PX_MM + y * scale)
            }
        };
        let at = |p: (f64, f64)| (origin.0 + p.0 * scale, origin.1 - p.1 * scale);
        let figure = |value: f64| s.figures.text(value, model.sketch.units);
        // the page points of the geometry it shows, whose box is held to the paper
        let mut shown: Vec<(f64, f64)> = Vec::new();
        out.push_str(&format!("<g id=\"{}\" fill=\"none\" stroke-linecap=\"round\">\n", esc(&v.name)));
        if v.sketch {
            let polys: Vec<_> = (0..sk.curves.len()).map(|i| sk.curve_polyline(i)).collect();
            let wanted: BTreeSet<_> = selected.iter().copied().collect();
            for e in sk.drawn().into_iter().filter(|e| wanted.contains(e)) {
                let style = point_styles.get(&e).cloned().unwrap_or_else(|| sk.style_of(e));
                if !style.shown() { continue }
                let map = crate::program::drawn_plane(&sk, e).and_then(|q| lying.get(&q));
                shown.extend(ink(&sk, e, unit, map, &polys).into_iter().map(at));
                let at = |p: (f64, f64)| {
                    at(map.map_or(p, |(from, to)| to.view_coords(from.lift(p.0, p.1))))
                };
                if e.kind == EntKind::Point {
                    let (x, y) = at(sk.point_xy(e.i()));
                    out.push_str(&format!("<circle cx=\"{}\" cy=\"{}\" r=\"2\" fill=\"{}\"/>\n",
                        n(x), n(y), esc(style.color.as_deref().unwrap_or("#000000"))));
                } else { crate::svg::entity(&mut out, &sk, e, unit, &at, &polys); }
            }
            for (i, pts, style) in &traced {
                let pts: Vec<_> = pts.iter().map(|&p| at(p)).collect();
                polyline(&mut out, &sk.set_uses[*i].set, &pts, style);
                shown.extend(pts);
            }
        } else {
            let picture = picture.expect("a solid view is projected");
            // a section's cut faces first, under the edges that bound them (#315), each part's as
            // its own style hatches it, in a line half its outline's weight
            for &i in parts.iter().filter(|_| cut.is_some()) {
                let e = EntRef::solid(i);
                let mut classes = Classes::one("visible");
                classes.0.push("section".into());
                classes.0.extend(sk.class_of(e).0);
                let style = crate::style::resolve(sk.sheet(), &classes);
                let Some([angle, pitch]) = style.hatch.as_deref() else { continue };
                if !style.shown() { continue }
                let solid = model.sketch
                    .evaluated_solid(i, ApproximationPolicy::from_unit(unit))
                    .map_err(|m| error(v.span, m))?;
                let lines = Renderer::prepare(&solid).hatching(crate::renderer::View {
                    frame: PageFrame::new(frame.expect("a solid view has a direction")),
                    section: cut,
                }, angle.to_radians(), pitch * PX_MM * unit).map_err(|m| {
                    error(v.span, format!("`{}`: {m}", model.sketch.solids[i].name))
                })?;
                if lines.is_empty() { continue }
                let d: String = lines.into_iter().map(|[a, b]| {
                    let (a, b) = (at(a), at(b));
                    format!("M{} {}L{} {}", n(a.0), n(a.1), n(b.0), n(b.1))
                }).collect();
                out.push_str(&format!("<path class=\"hatch\" data-path=\"{}\" d=\"{d}\" \
                                       stroke=\"{}\" stroke-width=\"{}\"/>\n",
                    esc(&model.sketch.solids[i].name),
                    esc(style.color.as_deref().unwrap_or("#000000")),
                    n(0.5 * style.width.unwrap_or(1.8))));
            }
            for stroke in picture.strokes {
                let e = EntRef::solid(parts[stroke.part]);
                let mut classes = Classes::one(if stroke.hidden { "hidden" } else { "visible" });
                if cut.is_some() && !stroke.hidden { classes.0.push("section".into()); }
                classes.0.extend(sk.class_of(e).0);
                let style = crate::style::resolve(sk.sheet(), &classes);
                if !style.shown() { continue }
                let pts: Vec<_> = stroke.pts.into_iter().map(at).collect();
                polyline(&mut out, &stroke.path, &pts, &style);
                shown.extend(pts);
            }
            if v.dimensions {
                let frame = frame.expect("a solid view has a direction");
                match parts.as_slice() {
                    // one solid: its extents and its round features, by the callout engine
                    [i] if one => {
                        let plane = sk.fixed_plane(frame, "_drawing");
                        sk.derived.push(crate::model::DerivedE { solid: *i as u32, plane: Some(plane as u32),
                            at: None, dims: true, name: v.name.clone(), class: Classes::default() });
                    }
                    // an assembly: its overall width and height, stood off below and to the right
                    _ => if let Some([x0, y0, x1, y1]) = bbox {
                        let off = -GEN_OFFSET_MM * PX_MM * unit;
                        for (a, b) in [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1))] {
                            let value = (b.0 - a.0).dhypot(b.1 - a.1);
                            if value <= 0.0 { continue }
                            let text = figure(value);
                            let c = crate::callout::measurement(&sk, unit, a, b, &text, off);
                            if let Some(c) = c.filter(|c| crate::callout::ink(&sk, c).0.dimensioned()) {
                                crate::svg::dimension(&mut out, &sk, &c, unit, &at);
                            }
                        }
                    }
                }
            }
        }
        out.push_str("</g>\n");
        let drawn = crate::renderer::bounds_of(shown.into_iter()
            .filter(|p| p.0.is_finite() && p.1.is_finite()));
        warnings.extend(drawn.and_then(|b| off_sheet(s, v, b.map(|x| x / PX_MM))));
        if !v.annotations.is_empty() && !v.sketch {
            return Err(error(v.span, "named constraint annotations belong in a sketch view; solid views support `dimensions in VIEW`"));
        }
        let mut chosen = BTreeSet::new();
        for a in &v.annotations {
            let (owner, path, _) = split(&a.target, models, a.span)?;
            if owner != alias { return Err(error(a.span, "dimension belongs to a different model")) }
            let id = written_as(&sk, model.names, path)
                .ok_or_else(|| error(a.span, format!("no dimension is written `{path}`")))?;
            chosen.insert(id);
            if let Some(p) = a.at { sk.placements.insert(id, p); }
        }
        // what `dimensions SEL in VIEW` narrows the view's dimensions to (#940): a constraint
        // whose geometry is all under one of the paths, or of one of the classes
        let mut scopes: Vec<BTreeSet<EntRef>> = Vec::new();
        let mut classes: Vec<&str> = Vec::new();
        for f in &v.dimensions_of {
            if let Some(class) = f.strip_prefix('.') { classes.push(class); continue }
            let (owner, path, _) = split(f, models, v.span)?;
            if owner != alias {
                return Err(error(v.span,
                    format!("`dimensions {f}` names another model than the view's")));
            }
            let under: BTreeSet<EntRef> = entities(model, path).into_iter().collect();
            if under.is_empty() { return Err(error(v.span, format!("no geometry named `{f}`"))) }
            scopes.push(under);
        }
        let narrowed = |c: &crate::constraints::Constraint| v.dimensions_of.is_empty()
            || classes.iter().any(|k| c.class.0.iter().any(|x| x == k))
            || scopes.iter().any(|under| {
                let ents = c.entities();
                !ents.is_empty() && ents.iter().all(|e| under.contains(e))
            });
        for c in &mut sk.constraints {
            if chosen.contains(&c.id) || (v.sketch && v.dimensions
                && c.entities().iter().any(|e| selected.contains(e)) && narrowed(c)) {
                // what the sheet asks for is drawn, a module's dimension too
                c.elsewhere = false;
            } else {
                c.class.0.push("_svd_unselected".into());
            }
        }
        for c in crate::callout::layout_figured(&sk, unit, None, &figure) {
            if crate::callout::ink(&sk, &c).0.dimensioned() {
                crate::svg::dimension(&mut out, &sk, &c, unit, &at);
            }
        }
        for m in &v.measurements {
            let (owner_a, a, _) = split(&m.points.0, models, m.span)?;
            let (owner_b, b, _) = split(&m.points.1, models, m.span)?;
            if owner_a != alias || owner_b != alias {
                return Err(error(m.span, "a measurement reads points from its view's model"));
            }
            let ((ax, ay), aw) = point(model, a, m.span)?;
            let ((bx, by), bw) = point(model, b, m.span)?;
            let value = (aw[0] - bw[0]).dhypot(aw[1] - bw[1]).dhypot(aw[2] - bw[2]);
            let (a, b) = match frame {
                None => ((ax, ay), (bx, by)),
                Some(frame) => (frame.view_coords(aw), frame.view_coords(bw)),
            };
            if ((b.0 - a.0).dhypot(b.1 - a.1) - value).abs() > 1e-8 * value.max(1.0) {
                return Err(error(m.span, "this view foreshortens the measured distance; choose a view showing its true length"));
            }
            let off = m.offset * PX_MM * unit;
            let c = crate::callout::measurement(&sk, unit, a, b, &figure(value), off)
                .ok_or_else(|| error(m.span, "a distance annotation needs two distinct projected points"))?;
            if crate::callout::ink(&sk, &c).0.dimensioned() {
                crate::svg::dimension(&mut out, &sk, &c, unit, &at);
            }
        }
    }
    for label in &s.labels {
        out.push_str(&format!("<text x=\"{}\" y=\"{}\" font-family=\"system-ui, sans-serif\" font-size=\"14\">{}</text>\n",
            n(label.at.0 * PX_MM), n(label.at.1 * PX_MM), esc(&label.text)));
    }
    out.push_str("</svg>\n");
    Ok(Rendered { svg: out, warnings })
}

/// **The colours a drawing gives a model's parts** (#677): each rule outside a sheet that states
/// a `fill` and names a path of one of `aliases` (the drawing's names for the model), in the order
/// written, a later rule over an earlier.  A path names the objects it is or holds, and the
/// objects made of a solid it names (a binding's tool, `valve.handle.star`); every object of a
/// part takes the colour any of it was given, as every placement of a part is one part.  By the
/// object's solid; refused where a `fill` names no object.
pub fn fills(doc: &Document, aliases: &[&str], model: Model<'_>)
    -> Result<BTreeMap<usize, [u8; 3]>, Error>
{
    let sk = model.sketch;
    let objects = crate::overview::objects(sk);
    // the objects each solid is, or is an operand of, however deep
    let mut of: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); sk.solids.len()];
    for &o in &objects {
        let mut stack = vec![o];
        while let Some(i) = stack.pop() {
            if of[i].insert(o) {
                stack.extend(sk.solids[i].operands().into_iter().map(|j| j as usize)
                    .filter(|&j| j < sk.solids.len()));
            }
        }
    }
    // each object's part, read once
    let parts: BTreeMap<usize, String> =
        objects.iter().map(|&o| (o, crate::colours::part(sk, o))).collect();
    let mut out = BTreeMap::new();
    for r in &doc.styles {
        let Some(fill) = r.fill else { continue };
        let (alias, path) = r.selector.split_once('.').unwrap_or((r.selector.as_str(), ""));
        if !aliases.contains(&alias) { continue }
        if r.selector.contains('#') {
            return Err(error(r.span, "drawing references use public names and indices, not internal statement identities"));
        }
        let named: BTreeSet<usize> = entities(model, path).into_iter()
            .filter(|e| e.kind == EntKind::Solid)
            .flat_map(|e| of.get(e.i()).into_iter().flatten().copied())
            .collect();
        if named.is_empty() {
            return Err(error(r.span, format!("`fill` names no part: `{}` is no object, nor holds \
                one, nor a solid one is made of", r.selector)));
        }
        let named: BTreeSet<&str> =
            named.iter().filter_map(|o| parts.get(o)).map(String::as_str).collect();
        for (o, p) in &parts {
            if named.contains(p.as_str()) { out.insert(*o, fill); }
        }
    }
    Ok(out)
}
