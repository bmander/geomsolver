//! A gesture that makes a solid: a face, a sweep, an extrusion or a revolution and its size,
//! the body rule, rounds and chamfers.

use super::*;

/// A face bounded by drawn edges, `edges` in walk order, with holes.  A hole that is one circle
/// is named as it stands; any other loop is written first as a face of its own (`f1 :=
/// face(e, f, g, h)`), since a face is a hole as it stands (§6.8).  `names` is the face, then
/// each hole face written for it.
pub fn add_face(
    prog: &Program,
    edges: &[String],
    holes: &[Vec<String>],
    name: Option<&str>,
) -> Edit {
    Edit::refused_or(prog, face_edit(prog, edges, holes, name))
}

fn face_edit(
    prog: &Program,
    edges: &[String],
    holes: &[Vec<String>],
    name: Option<&str>,
) -> Result<Edit, String> {
    let (stmts, names) = face_stmts(&mut taken_names(prog), edges, holes, name)?;
    append_checked(prog, &stmts, names)
}

/// A face's statements — each hole loop that is not one circle written first as a face of its
/// own — and their names, the face first.
fn face_stmts(
    taken: &mut std::collections::BTreeSet<String>,
    edges: &[String],
    holes: &[Vec<String>],
    name: Option<&str>,
) -> Result<(Vec<StmtKind>, Vec<String>), String> {
    if edges.is_empty() || holes.iter().any(Vec::is_empty) {
        return Err("a face and each of its holes name the edges they are bounded by".into());
    }
    let face = chosen_name(taken, name, EntKind::Face)?;
    let mut stmts = Vec::new();
    let mut names = vec![face.clone()];
    let mut hole_refs = Vec::new();
    for hole in holes {
        // a lone edge is a whole loop — a circle, a closed curve — and a hole as it stands
        if hole.len() == 1 {
            hole_refs.push(hole[0].clone());
            continue;
        }
        let h = next_name(taken, EntKind::Face);
        stmts.push(StmtKind::Decl(gesture_decl(EntKind::Face, &h, vec![refs(hole)], &[])));
        names.push(h.clone());
        hole_refs.push(h);
    }
    let d = gesture_decl(EntKind::Face, &face, vec![refs(edges), refs(&hole_refs), Vec::new()], &[]);
    stmts.push(StmtKind::Decl(d));
    Ok((stmts, names))
}

/// How a gesture sweeps a face: along its normal (`depth`, or `from` and `to`), through a body,
/// or turned `about` a line (`sweep` and `sense` beside it).  Extents are the text written —
/// `"20"`, `"20mm"`, `"90deg"` — so a document without a `unit` stays without one.
#[derive(Clone, Debug, Default)]
pub struct SolidSweep {
    pub depth: Option<String>,
    pub from: Option<String>,
    pub to: Option<String>,
    pub through: Option<String>,
    pub about: Option<String>,
    pub sweep: Option<String>,
    pub sense: Option<syntax::Sense>,
}

/// A solid swept from `face`: `b0 := solid(std.solids.Prism(f0, from: -20, to: 0))`, and through
/// a body `b0 := solid(std.solids.Through(f0))` cut from it.  A mixture of sweeps is refused in
/// the parser's own words (`sweep_of`), and a sweep the elaborator refuses (E080, E081) in its.
pub fn add_solid(prog: &Program, face: &str, how: &SolidSweep, name: Option<&str>) -> Edit {
    Edit::refused_or(prog, solid_edit(prog, face, how, name))
}

fn solid_edit(prog: &Program, face: &str, how: &SolidSweep, name: Option<&str>) -> Result<Edit, String> {
    let sweep = how.sweep()?;
    let name = chosen_name(&mut taken_names(prog), name, EntKind::Solid)?;
    let mut stmts = vec![solid_stmt(&name, face, sweep)];
    // a prism through everything (#737, `std.solids.Through`) is bounded by the body it is cut
    // from: through a body, it is cut from that body
    if let Some(body) = &how.through {
        stmts.push(body_word(syntax::BodyWord::Cut, &name, body));
    }
    append_solids(prog, &stmts, vec![name])
}

/// `stmts` appended, each a statement the canonical printer writes over the words of `std.solids`
/// (#737) — the body words among them too (#783 P3) — and `use std.solids` naming the body words
/// they write where the document's does not, held to the elaborator.
fn append_solids(prog: &Program, stmts: &[StmtKind], names: Vec<String>) -> Result<Edit, String> {
    let mut words: Vec<&str> = Vec::new();
    for st in stmts {
        let StmtKind::Relation(r) = st else { continue };
        let Some(w) = r.form.written().and_then(|w| syntax::BodyWord::parse(&w.word.text)) else {
            continue;
        };
        if !words.contains(&w.as_str()) {
            words.push(w.as_str());
        }
    }
    checked_using(prog, appending(prog, stmts)?, "std.solids", &words, names)
}

/// `what WORD body`, a body word of `std.solids` (#783 P3): the relation the word is, written so.
fn body_word(word: syntax::BodyWord, what: &str, body: &str) -> StmtKind {
    StmtKind::Relation(syntax::Relation::of(syntax::RelationForm::Written(syntax::Written {
        word: syntax::Name::new(word.as_str()),
        fixity: crate::constraints::Fixity::Infix,
        ops: vec![syntax::Ref::new(what.to_string()), syntax::Ref::new(body.to_string())],
        args: Vec::new(),
        span: Span::default(),
        rates: Vec::new(),
        lowered: crate::syntax::Lowered::No,
    })))
}

/// `splice`, which writes words of `module`, made — and the `use` of `module` naming the `words`
/// it writes where the document's does not (`append::imported`) — held to the elaborator.
fn checked_using(prog: &Program, splice: Splice, module: &str, words: &[&str], names: Vec<String>)
    -> Result<Edit, String> {
    let splices = vec![splice, imported(prog, module, words)];
    let (text, landed) = splice_landing(prog.text(), splices);
    let regions: Vec<Span> = landed.into_iter()
        .map(|l| l.ok_or("the edit is no place in the source"))
        .collect::<Result<_, _>>()?;
    checked_in(prog, text, &regions, names)
}

/// `name := solid(face, …sweep)`.
fn solid_stmt(name: &str, face: &str, sweep: syntax::Sweep) -> StmtKind {
    let mut d = gesture_decl(EntKind::Solid, name, vec![refs([face])], &[]);
    d.sweep = Some(sweep);
    StmtKind::Decl(d)
}

impl SolidSweep {
    /// The sweep these say, as the parser reads one (`sweep_of`): a mixture is refused in its
    /// words, and so is none at all, since a solid swept from a face says how.
    fn sweep(&self) -> Result<syntax::Sweep, String> {
        let dim = |t: &Option<String>| {
            t.as_ref().map(|text| syntax::Arg::Dim { text: text.clone(), span: Span::default() })
        };
        let reference = |t: &Option<String>| t.as_ref().map(|n| syntax::Ref::new(n.clone()));
        let parts = syntax::SweepParts {
            from: dim(&self.from),
            to: dim(&self.to),
            depth: dim(&self.depth),
            about: reference(&self.about),
            through: reference(&self.through),
            sweep: dim(&self.sweep),
            sense: self.sense,
            ..Default::default()
        };
        match syntax::sweep_of(parts)? {
            syntax::Sweep::Body => Err("a solid swept from a face says how: `depth:`, \
                                        `from:`/`to:`, `through:` or `about:`".into()),
            s => Ok(s),
        }
    }

    /// Prism `was` with the one end these say moved and the other as written — `None` where they
    /// say anything but one end, or `was` is no prism between two.
    fn one_end(&self, was: &syntax::Sweep) -> Option<syntax::Sweep> {
        let syntax::Sweep::Prism { from, to, draft } = was else { return None };
        let moved = |text: &String| syntax::Arg::Dim { text: text.clone(), span: Span::default() };
        let (from, to) = match self {
            SolidSweep { from: Some(a), to: None, depth: None, through: None, about: None,
                         sweep: None, sense: None } => (moved(a), to.clone()),
            SolidSweep { from: None, to: Some(b), depth: None, through: None, about: None,
                         sweep: None, sense: None } => (from.clone(), moved(b)),
            _ => return None,
        };
        Some(syntax::Sweep::Prism { from, to, draft: draft.clone() })
    }

    /// An extrusion `thick` thick (the text written) the `way` it runs from its face: `depth:`
    /// behind, `from: 0, to:` in front, or half each way — halved as a number where it is one,
    /// else as the expression `(thick) / 2`.
    pub fn thick(way: crate::model::Way, thick: &str) -> SolidSweep {
        use crate::model::Way;
        let (thick, n) = (thick.trim(), thick.trim().parse::<f64>().ok().filter(|n| n.is_finite()));
        let half = |sign: f64| match n {
            Some(n) => num(sign * n / 2.0),
            None => format!("{}({thick}) / 2", if sign < 0.0 { "-" } else { "" }),
        };
        let text = |t: &str| Some(t.to_string());
        match way {
            Way::Behind => SolidSweep { depth: text(thick), ..Default::default() },
            Way::Front => SolidSweep { from: text("0"), to: text(thick), ..Default::default() },
            Way::Both => {
                SolidSweep { from: Some(half(-1.0)), to: Some(half(1.0)), ..Default::default() }
            }
        }
    }
}

/// **Extrude** (#162 F2): a click inside a region, as one splice — the face over its loops
/// (`face_stmts`), the solid swept from it, and, with a body selected, the body rule:
/// `f0 := face(…)`, `b0 := solid(f0, depth: D)`, `b0 union body`.  `with` is the word and the
/// body; `through` sweeps the face through that body instead of to a depth (a cut through all).
/// The depth is a round fifth of the drawing's reach, `set_off`'s, a start the gesture then
/// sizes.  `names` is the solid, the face, then any hole faces.
pub fn extrude(
    prog: &Program,
    sk: &Sketch,
    outer: &[String],
    holes: &[Vec<String>],
    with: Option<(syntax::BodyWord, &str)>,
    through: bool,
) -> Edit {
    Edit::refused_or(prog, extrude_edit(prog, sk, outer, holes, with, through))
}

fn extrude_edit(
    prog: &Program,
    sk: &Sketch,
    outer: &[String],
    holes: &[Vec<String>],
    with: Option<(syntax::BodyWord, &str)>,
    through: bool,
) -> Result<Edit, String> {
    let sweep = match (through, with) {
        (true, Some((_, body))) => SolidSweep { through: Some(body.to_string()), ..Default::default() },
        (true, None) => return Err("a cut through all goes through a body: select it first".into()),
        (false, _) => SolidSweep { depth: Some(syntax::num(set_off(sk))), ..Default::default() },
    };
    region_solid(prog, outer, holes, &sweep, with)
}

/// **Revolve** (#162 F3): a click inside a region and the line or axis to turn it about, as one
/// splice — `f0 := face(…)`, `b0 := solid(f0, about: l)`, a full turn, and with a body selected
/// the body rule, as `extrude` writes it.  An axis that does not lie in the face's plane, or a
/// line drawn in another, is refused in the elaborator's words (E081).  `names` is the solid, the
/// face, then any hole faces.
pub fn revolve(
    prog: &Program,
    outer: &[String],
    holes: &[Vec<String>],
    about: &str,
    with: Option<(syntax::BodyWord, &str)>,
) -> Edit {
    let how = SolidSweep { about: Some(about.to_string()), ..Default::default() };
    Edit::refused_or(prog, region_solid(prog, outer, holes, &how, with))
}

/// A region's face, the solid swept from it `how`, and the body rule `with` says, in one splice.
fn region_solid(
    prog: &Program,
    outer: &[String],
    holes: &[Vec<String>],
    how: &SolidSweep,
    with: Option<(syntax::BodyWord, &str)>,
) -> Result<Edit, String> {
    let mut taken = taken_names(prog);
    let (mut stmts, faces) = face_stmts(&mut taken, outer, holes, None)?;
    let solid = chosen_name(&mut taken, None, EntKind::Solid)?;
    stmts.push(solid_stmt(&solid, &faces[0], how.sweep()?));
    if let Some((word, body)) = with {
        stmts.push(body_word(word, &solid, body));
    }
    let mut names = vec![solid];
    names.extend(faces);
    append_solids(prog, &stmts, names)
}

/// **Loft** (#243 L10): a click inside each of two regions, as one splice — a face over each one's
/// corners, `face(a0, a1, a2, a3, -> close)`, and the solid `std.stations.Ruled` sweeps from one to
/// the other as a number runs from 0 to 1, a straight rail from each corner to the other's in the
/// same place of its walk; with a body, the body rule.  Each walk starts at the corner its click
/// was nearest, and the second goes the way round the first does, seen from one to the other.
/// `names` is the solid, then the faces.
///
/// Refused, with why: a section with a curved side or a hole, two with other numbers of corners,
/// and two in one plane.  The document's own `param … : Scalar over (0, 1)` is the number, where
/// it has one, since a parameter moves nothing by being read twice.
pub fn loft(prog: &Program, map: &crate::program::SourceMap, sk: &Sketch, from: &LoftSection,
            to: &LoftSection, with: Option<(syntax::BodyWord, &str)>) -> Edit {
    Edit::refused_or(prog, loft_edit(prog, map, sk, [from, to], with))
}

fn loft_edit(prog: &Program, map: &crate::program::SourceMap, sk: &Sketch,
             sections: [&LoftSection; 2], with: Option<(syntax::BodyWord, &str)>)
    -> Result<Edit, String> {
    use crate::space::{cross, dot, norm, sub};
    let [a, b] = sections.map(|s| loft_corners(map, sk, s));
    let ([mut a, mut b], n) = match (a?, b?) {
        (a, b) if a.len() == b.len() => { let n = a.len(); ([a, b], n) }
        (a, b) => return Err(format!("the sections have {} and {} corners, and a loft joins corner \
            to corner: put a point on a side of the one with fewer, splitting it in two",
            a.len(), b.len())),
    };
    // each walk's way round, as the area it encloses: twice it, square to its plane
    let round = |c: &[Corner]| (1..n - 1).fold([0.0; 3], |sum, k| {
        let t = cross(sub(c[k].at, c[0].at), sub(c[k + 1].at, c[0].at));
        [0, 1, 2].map(|i| sum[i] + t[i])
    });
    let middle = |c: &[Corner]| [0, 1, 2].map(|i| c.iter().map(|p| p.at[i]).sum::<f64>() / n as f64);
    let (na, nb, run) = (round(&a), round(&b), sub(middle(&b), middle(&a)));
    let size = a.iter().chain(&b).map(|p| norm(sub(p.at, a[0].at))).fold(0.0, f64::max);
    if b.iter().all(|p| dot(sub(p.at, a[0].at), na).abs() <= 1e-9 * size * norm(na)) {
        return Err("the two sections lie in one plane, and a loft runs from one plane to another".into());
    }
    // one way round, seen along the run; where a section stands along it, seen from the other
    let (sa, sb) = (dot(na, run) / norm(na), dot(nb, run) / norm(nb));
    let alike = match sa.abs().min(sb.abs()) > 1e-6 * size {
        true => sa * sb > 0.0,
        false => dot(na, nb) >= 0.0,
    };
    if !alike {
        b[1..].reverse();
    }
    // the plane of the section between is read through the first three rails, so those three
    // corners stand in no line of either: the walks set off from the first pair where they do not
    let bends = |c: &[Corner], k: usize| {
        let [p, q, r] = [0, 1, 2].map(|i| c[(k + i) % n].at);
        let (u, v) = (sub(q, p), sub(r, p));
        norm(cross(u, v)) > 1e-6 * norm(u) * norm(v)
    };
    let k = (0..n).find(|&k| bends(&a, k) && bends(&b, k))
        .ok_or("no three corners in a row bend in both sections: start the second at another corner")?;
    a.rotate_left(k);
    b.rotate_left(k);

    let mut taken = taken_names(prog);
    let faces = [(); 2].map(|()| next_name(&mut taken, EntKind::Face));
    let solid = next_name(&mut taken, EntKind::Solid);
    let walk = |c: &[Corner]| c.iter().map(|p| p.name.as_str()).collect::<Vec<_>>().join(", ");
    let mut lines = vec![format!("{} := face({}, -> close)", faces[0], walk(&a)),
                         format!("{} := face({}, -> close)", faces[1], walk(&b))];
    let number = running(prog, [0.0, 1.0], &taken, &mut lines);
    // the station's formal is `s`: a number of that name runs it, and any other is handed to it
    let runs = if number == "s" { String::new() } else { format!(", s: {number}") };
    lines.push(format!("{solid} := solid({{ p | some {number}: p in std.stations.Ruled({}, {}{runs}).f \
                        at {number} }})", faces[0], faces[1]));
    let [f, g] = faces;
    over_stations(prog, lines, with, vec![solid, f, g])
}

/// The number a solid over stations runs over `ends`: the document's own parameter where its root
/// declares one, else one declared in `lines`, `s` or the next name free.
fn running(prog: &Program, ends: [f64; 2], taken: &std::collections::BTreeSet<String>,
           lines: &mut Vec<String>) -> String {
    declared_over(prog, ends).unwrap_or_else(|| {
        let s = free_name(taken, "s");
        let [a, b] = ends.map(syntax::num);
        lines.push(format!("param {s}: Scalar over ({a}, {b})"));
        s
    })
}

/// `word`, or where something is called that already the first of `word0`, `word1`, … nothing is.
fn free_name(taken: &std::collections::BTreeSet<String>, word: &str) -> String {
    std::iter::once(word.to_string()).chain((0..).map(|i| format!("{word}{i}")))
        .find(|s| !taken.contains(s)).expect("an unbounded sequence")
}

/// `lines` appended, which write the solid `names` gives first over `std.stations`, and where
/// `with` names a body the rule taking the solid into it, with what each imports.
fn over_stations(prog: &Program, mut lines: Vec<String>, with: Option<(syntax::BodyWord, &str)>,
                 names: Vec<String>) -> Result<Edit, String> {
    let mut splices = vec![imported(prog, "std.stations", &[])];
    if let Some((word, body)) = with {
        lines.push(format!("{} {} {body}", names[0], word.as_str()));
        splices.push(imported(prog, "std.solids", &[word.as_str()]));
    }
    let (at, lead) = append_at(prog);
    splices.insert(0, Splice { at, with: lead + &lines.join("\n") });
    let (text, landed) = splice_landing(prog.text(), splices);
    let regions: Vec<Span> = landed.into_iter().map(|l| l.ok_or("the edit is no place in the source"))
        .collect::<Result<_, _>>()?;
    checked_in(prog, text, &regions, names)
}

/// A corner of a loft's section: the name it is written by, and where it stands.
struct Corner {
    name: String,
    at: [f64; 3],
}

/// The corners of a loft's section, or why it cannot be one.
fn loft_corners(map: &crate::program::SourceMap, sk: &Sketch, s: &LoftSection)
    -> Result<Vec<Corner>, String> {
    for e in &s.outer {
        let kind = map.ent_named(e).ok_or_else(|| format!("no such entity: `{e}`"))?.kind;
        if kind != EntKind::Line {
            return Err(format!("`{e}` is {}, and a loft joins the corners of straight-sided sections",
                               kind.a()));
        }
    }
    if !s.holes.is_empty() {
        return Err("a section with a hole is not lofted: loft its outline, then the hole, and cut the \
                    one from the other".into());
    }
    if s.corners.len() < 3 || s.corners.len() != s.outer.len() {
        return Err("a corner of the section has no name a statement can write: name it in the source \
                    first".into());
    }
    s.corners.iter().map(|name| {
        let p = map.ent_named(name).filter(|p| p.kind == EntKind::Point)
            .ok_or_else(|| format!("`{name}` is no point"))?;
        Ok(Corner { name: name.clone(), at: sk.world_point(p.i()) })
    }).collect()
}

/// The document's own parameter running over `ends`, a `Scalar`, if its root declares one.
fn declared_over(prog: &Program, ends: [f64; 2]) -> Option<String> {
    prog.root().body.iter().find_map(|st| {
        let StmtKind::Param(p) = &st.kind else { return None };
        let over = p.over()?;
        let scalar = matches!(&p.input.as_ref()?.ty, Some(syntax::Ty::Scalar));
        let said = [&over.from, &over.to].map(|t| crate::expr::literal(&t.0));
        (scalar && said == ends.map(Some)).then(|| p.name.text.clone())
    })
}

/// **Sweep** (#243 L10): a click inside a region and one on the path to carry it along, as one
/// splice — the face, a frame along the path, `along := std.stations.Along(route, up: std.z)`, and
/// the solid the face sweeps carried by it from where it is drawn, `solid({ p | some s: p in f0
/// at(under: along.f) s })`, `s` running the whole path; with a body, the body rule.  `names` is the
/// solid, the face, each hole's face and the frame.
///
/// **The path** is `path`, and where that is a line or an arc every line and arc drawn on from it
/// along one tangent (`run_through`): the chain of them the document names, or one written, `route := k1 ->
/// bend -> k2`.  **The home** is where on it the section's plane crosses it, an end or a joint: what
/// the frame does from there is all a section off the path needs.  Refused with why where it crosses
/// at none, where it holds the path's tangent there, and for a path that closes.
pub fn sweep(prog: &Program, map: &crate::program::SourceMap, sk: &Sketch, outer: &[String],
             holes: &[Vec<String>], path: EntRef, with: Option<(syntax::BodyWord, &str)>) -> Edit {
    Edit::refused_or(prog, sweep_along(prog, map, sk, outer, holes, path, with))
}

fn sweep_along(prog: &Program, map: &crate::program::SourceMap, sk: &Sketch, outer: &[String],
               holes: &[Vec<String>], path: EntRef, with: Option<(syntax::BodyWord, &str)>)
    -> Result<Edit, String> {
    use crate::path::Path;
    use crate::space::{cross, distance, dot, norm, normalised, sub};
    let section: Vec<EntRef> = outer.iter().chain(holes.iter().flatten())
        .map(|n| map.ent_named(n).ok_or_else(|| format!("no such entity: `{n}`")))
        .collect::<Result<_, _>>()?;
    if path.i() >= sk.count(path.kind) {
        return Err("that is nothing the drawing has to sweep along".into());
    }
    if section.contains(&path) {
        return Err("that is a side of the section itself: click the path to sweep it along".into());
    }
    let (links, named) = named_run(prog, map, run_through(sk, path, &section)?);
    let run = match links.as_slice() {
        [one] => Path::read(sk, *one)?,
        _ => Path::chain(sk, &links, false)?,
    };
    if run.closed() || norm(sub(run.start(), run.end())) <= 1e-9 * run.size().max(1.0) {
        return Err("the path closes, and a section carried round it would meet itself: a section goes \
                    round a circle by Revolve".into());
    }
    // where the section's plane crosses the path: the ends and the joints, the nearest of them
    let first = section.first().ok_or("a section is a face of edges")?;
    let plane = crate::overview::workspace::Views::new(sk).entity_view(sk, *first)
        .map_err(|()| "the section is drawn in no one plane")?;
    let basis = plane.map_or_else(crate::plane::Basis::page, |p| sk.basis(p));
    let normal = cross(basis.u, basis.v);
    let ring: Vec<[f64; 3]> = crate::overview::drawable(sk, *first, run.size() / 64.0).into_iter()
        .flatten().map(|p| sk.world_in(plane, p)).collect();
    let near = |u: f64| {
        ring.iter().map(|&p| distance(p, run.point(u))).fold(f64::INFINITY, f64::min)
    };
    let (lo, hi) = run.domain();
    let joints = if links.len() > 1 { run.joins() } else { Vec::new() };
    let home = std::iter::once(lo).chain(joints).chain([hi])
        .filter(|&u| dot(sub(run.point(u), basis.o), normal).abs() <= 1e-6 * run.size().max(1.0))
        .min_by(|&a, &b| near(a).total_cmp(&near(b)))
        .ok_or("the section's plane crosses the path at neither end: draw the section in a plane \
                through an end of the path")?;
    let way = normalised(run.jet(home, false)?[1]).ok_or("the path has no direction where it starts")?;
    if dot(way, normal).abs() < 1e-6 {
        return Err("the path runs along the section's own plane there, so the section would sweep no \
                    solid: draw it in a plane the path crosses".into());
    }
    // an axis the frame's `v` can lean toward: which one turns nothing the section does
    let up = [("std.z", 2), ("std.y", 1), ("std.x", 0)].into_iter()
        .find(|&(_, k)| way[k].abs() < 0.9).map_or("std.x", |(n, _)| n);

    let mut taken = taken_names(prog);
    let (stmts, faces) = face_stmts(&mut taken, outer, holes, None)?;
    let mut lines = Vec::new();
    for st in &stmts {
        let mut text = String::new();
        syntax::write_stmt_to(&mut text, st).map_err(|e| e.to_string())?;
        lines.push(text);
    }
    let route = match named {
        Some(name) => name,
        None => {
            let names: Vec<&str> = links.iter().map(|&l| map.writable_name(l).map(String::as_str))
                .collect::<Option<_>>()
                .ok_or("the path has no name in the source to sweep along: name it first")?;
            match names.as_slice() {
                [one] => one.to_string(),
                _ => {
                    let route = free_name(&taken, "route");
                    lines.push(format!("{route} := {}", names.join(" -> ")));
                    taken.insert(route.clone());
                    route
                }
            }
        }
    };
    let along = free_name(&taken, "along");
    taken.insert(along.clone());
    let at = if home == 0.0 { String::new() } else { format!(", home: {}", syntax::num(home)) };
    lines.push(format!("{along} := std.stations.Along({route}, up: {up}{at})"));
    let s = running(prog, [lo, hi], &taken, &mut lines);
    let solid = next_name(&mut taken, EntKind::Solid);
    lines.push(format!("{solid} := solid({{ p | some {s}: p in {} at(under: {along}.f) {s} }})",
                       faces[0]));
    let names = std::iter::once(solid).chain(faces).chain([along]).collect();
    over_stations(prog, lines, with, names)
}

/// **The path a click on `edge` picks**: it, and the lines and arcs drawn on from each end of it
/// along one tangent, as long as one alone goes on — none of the section's own, nor construction —
/// in the order they are run, their lines each from its first point.  Refused where two of its lines
/// are drawn opposite ways, which no chain is.
fn run_through(sk: &Sketch, edge: EntRef, section: &[EntRef]) -> Result<Vec<EntRef>, String> {
    use crate::path::Path;
    use crate::space::{cross, distance, dot, norm, normalised};
    match edge.kind {
        EntKind::Spline | EntKind::Curve | EntKind::Traced => return Ok(vec![edge]),
        EntKind::Line | EntKind::Arc => {}
        EntKind::Circle => return Err("a circle closes, and a section carried round it would meet \
            itself: a section goes round a circle by Revolve".into()),
        k => return Err(format!("a section is swept along a line, an arc, a curve or a run of lines \
                                 and arcs, and that is {}", k.a())),
    }
    let links: Vec<(EntRef, Path)> = sk.drawn().into_iter()
        .filter(|e| matches!(e.kind, EntKind::Line | EntKind::Arc) && !section.contains(e))
        .filter(|&e| e == edge || !sk.roles_of(e).construction)
        .filter_map(|e| Some((e, Path::read(sk, e).ok()?))).collect();
    let first = Path::read(sk, edge)?;
    // each link as it is run, and whether that is the way it is drawn
    let mut run: std::collections::VecDeque<(EntRef, bool)> = [(edge, true)].into();
    for on in [true, false] {
        let mut last = if on { first.clone() } else { first.reversed() };
        loop {
            let (at, way) = (last.end(), last.jet(last.domain().1, false)?[1]);
            let goes = |p: &Path| {
                let d = p.jet(p.domain().0, false).ok()?[1];
                let (a, b) = (normalised(way)?, normalised(d)?);
                (distance(p.start(), at) <= 1e-7 * last.size().max(1.0) && dot(a, b) > 0.0
                    && norm(cross(a, b)) <= crate::motion::LEAN).then_some(())
            };
            let next: Vec<(EntRef, bool, Path)> = links.iter()
                .filter(|(e, _)| run.iter().all(|r| r.0 != *e))
                .flat_map(|(e, p)| [(*e, true, p.clone()), (*e, false, p.reversed())])
                .filter(|(_, _, p)| goes(p).is_some()).collect();
            let [(e, drawn, p)] = next.as_slice() else { break };
            if on { run.push_back((*e, *drawn)) } else { run.push_front((*e, !*drawn)) }
            last = p.clone();
        }
    }
    // a line of a chain is run from its first point, an arc from either end
    let lines: Vec<(EntRef, bool)> =
        run.iter().filter(|r| r.0.kind == EntKind::Line).copied().collect();
    let forward = lines.first().is_none_or(|l| l.1);
    if lines.iter().any(|l| l.1 != forward) {
        return Err("two lines of the path are drawn opposite ways, and a chain runs each from its first \
                    point: draw one the other way round".into());
    }
    let run = run.into_iter().map(|r| r.0);
    Ok(if forward { run.collect() } else { run.rev().collect() })
}

/// `links` in the order the open chain the document's root names over them, and no more, runs them,
/// with its name; as they are where it names none.
fn named_run(prog: &Program, map: &crate::program::SourceMap, links: Vec<EntRef>)
    -> (Vec<EntRef>, Option<String>) {
    let named = prog.root().body.iter().find_map(|st| {
        let StmtKind::Chain(c) = &st.kind else { return None };
        let of: Vec<EntRef> = c.links.iter().map(|l| map.ent_named(&syntax::ref_text(l)))
            .collect::<Option<_>>()?;
        let name = &c.name.key().text;
        let same = of == links || of.iter().rev().eq(&links);
        let said = links.len() > 1 && !c.closed && same && !name.starts_with('#');
        said.then(|| (of, name.clone()))
    });
    match named {
        Some((of, name)) => (of, Some(name)),
        None => (links, None),
    }
}

/// Rewrite how a solid is swept — `depth: 12`, `from: 0, to: 12`, `from: -6, to: 6` — over the
/// same face, its bracket list replaced and nothing else in the file touched.  One end alone,
/// `to: 12`, moves that end of a prism and keeps the other as it is written.  The solid's own
/// statement, at the root: one a component or a block made is no statement to rewrite.
pub fn set_sweep(e: &Elaborated, prog: &Program, solid: usize, how: &SolidSweep) -> Edit {
    Edit::refused_or(prog, sweep_edit(e, prog, solid, how))
}

fn sweep_edit(e: &Elaborated, prog: &Program, solid: usize, how: &SolidSweep) -> Result<Edit, String> {
    // a draft written on the solid stays: the gesture sizes the extrusion, never its taper
    resweep(e, prog, solid, |was| {
        let mut s = how.one_end(was).map_or_else(|| how.sweep(), Ok)?;
        if let Some(slot) = s.draft_mut() { *slot = was.draft().cloned(); }
        Ok(s)
    })
}

/// Rewrite how far revolution `solid` turns, about what it turns about: `angle` the text written,
/// in degrees.  A number is signed, positive right-handed about the axis, and read by
/// `model::turn_of` — `-90` is `from: -90, to: 0deg`, a whole turn or more no interval at all;
/// an expression is written whole, the way the solid already turns (`turning`).
pub fn set_turn(e: &Elaborated, prog: &Program, solid: usize, angle: &str) -> Edit {
    Edit::refused_or(prog, turn_edit(e, prog, solid, angle))
}

fn turn_edit(e: &Elaborated, prog: &Program, solid: usize, angle: &str) -> Result<Edit, String> {
    let angle = angle.trim();
    resweep(e, prog, solid, |was| {
        let syntax::Sweep::Revolve { axis, .. } = was else {
            return Err("that solid is not turned about anything".into());
        };
        let (sweep, sense) = match angle.parse::<f64>() {
            Ok(n) => {
                let (how_far, sense) = crate::model::turn_of(n).ok_or("a turn turns some way")?;
                (how_far.map(num), sense)
            }
            Err(_) => (Some(angle.to_string()), turning(e, prog, solid)
                .ok_or("that revolution starts off its face: change it where it is written")?),
        };
        let sense = match sense {
            crate::model::Sense::Cw => syntax::Sense::Cw,
            crate::model::Sense::Ccw => syntax::Sense::Ccw,
        };
        let sweep = sweep.map(|text| syntax::Arg::Dim { text, span: Span::default() });
        Ok(syntax::turned(axis.clone(), sweep.as_ref(), sense))
    })
}

/// Rewrite one end of revolution `solid`, `from:` or `to:`, the other kept as it is written (#162
/// F6): a turn that starts off its face, which no one number says.  `angle` is the text written, a
/// number in degrees from the face, positive right-handed about the axis.
pub fn set_turn_end(e: &Elaborated, prog: &Program, solid: usize, end: crate::model::End,
                    angle: &str) -> Edit {
    use crate::model::End;
    let angle = angle.trim();
    let text = angle.parse::<f64>().map_or_else(|_| angle.to_string(), num);
    let moved_end = resweep(e, prog, solid, |was| {
        let syntax::Sweep::Revolve { axis, from, to } = was else {
            return Err("that solid is not turned about anything".into());
        };
        let moved = Some(syntax::Arg::Dim { text: text.clone(), span: Span::default() });
        let (from, to) = match end {
            End::From => (moved, to.clone()),
            End::To => (from.clone(), moved),
        };
        Ok(syntax::Sweep::Revolve { axis: axis.clone(), from, to })
    });
    // an end moved past the other is refused as the elaborator refuses it written, and one moved
    // onto the other here: off the face it elaborates, and is no solid only once built
    Edit::refused_or(prog, moved_end.and_then(|edit| {
        let (mut next, _) = syntax::parse(&edit.text);
        crate::modules::relink(&mut next, prog);
        let moved = crate::program::elaborate(&next);
        if let Some(d) = moved.errors().find(|d| !e.errors().any(|was| was.message == d.message)) {
            return Err(d.message.clone());
        }
        match crate::solid::defined::turned(&moved.sketch, solid) {
            Some(t) if !(t.ends[0] < t.ends[1]) => Err("a turn runs `from:` the lesser roll `to:` \
                the greater: that end would be on the other".into()),
            _ => Ok(edit),
        }
    }))
}

/// Which way revolution `solid` turns now: what its ends came to where they were evaluated
/// (#747), never their text — the elaborated solid's sense.  Where the ABI has handed the sketch to
/// a handle of its own, the program is elaborated again rather than that handle read: a drag's
/// preview (`Sketch::set_turn`) turns the live solid whichever way the drag went, and the way the
/// source says is wanted.  Only a typed expression asks.  `None` for a turn off its face, which
/// is built as the region it is.
fn turning(e: &Elaborated, prog: &Program, solid: usize) -> Option<crate::model::Sense> {
    let sense = |sk: &crate::model::Sketch| match sk.solids.get(solid).map(|s| &s.def) {
        Some(crate::model::SolidDef::Revolve { sense, .. }) => Some(*sense),
        _ => None,
    };
    match e.taken {
        true => sense(&crate::program::elaborate(prog).sketch),
        false => sense(&e.sketch),
    }
}

/// Solid `solid`'s own statement, its sweep replaced by what `with` makes of the one written —
/// its bracket list rewritten and nothing else in the file touched.  At the root: one a component
/// or a block made is no statement to rewrite.
fn resweep(
    e: &Elaborated,
    prog: &Program,
    solid: usize,
    with: impl Fn(&syntax::Sweep) -> Result<syntax::Sweep, String>,
) -> Result<Edit, String> {
    let site = e.map.of_entity.get(&EntRef::solid(solid)).ok_or("no statement makes that solid")?;
    if !site.path.0.is_empty() || !in_root(prog, site.stmt) {
        return Err("that solid comes from a component or a block: change it there".into());
    }
    let d = decl_of(prog, site).filter(|d| d.kind == EntKind::Solid && d.sweep.is_some())
        .ok_or("that solid is made of others, not swept from a face")?;
    // a word of `std.solids` written in place (#737): its call rewritten
    if let Some(edit) = reworded(prog, site.stmt, &with) {
        return edit;
    }
    // a `sweep(…)` is a face family's or a motion's, written as no face's extent (#391 S2)
    if matches!(d.sweep, Some(syntax::Sweep::Swept { .. } | syntax::Sweep::Rolled { .. }
                              | syntax::Sweep::Family(_))) {
        return Err("that solid is a sweep over a running number, not a face swept along or \
                    about a line".into());
    }
    let mut d2 = d.clone();
    d2.sweep = Some(with(d.sweep.as_ref().expect("a swept solid"))?);
    let args = syntax::decl_args(&d2);
    let stmt = prog.stmt(site.stmt).map(|s| s.span).ok_or("no statement makes that solid")?;
    // the statement rewritten, so that where it lands is the text this edit wrote
    let edit = Splice::within(prog.text(), stmt, d.list_span, &args);
    let (text, landed) = splice_landing(prog.text(), vec![edit]);
    checked(prog, text, landed[0].ok_or("that solid's statement is no place in the source")?,
        Vec::new())
}

/// **A solid of a set family's instance written in place** (#737, #744), `solid(std.solids.Prism(f,
/// from: a, to: b))`: the sweep the family's set says, read off its statements with its formals
/// bound to the call's arguments (`flatten::said`) — never off the word's name — given to `with`,
/// and the call rewritten as the word of `std.solids` that says what `with` makes; `None` where
/// the solid is no such call.  A set written by hand there is read the same way (`by_hand`) and
/// rewritten as that word.  One that says no sweep of a face is refused: nothing in it is an
/// extent a gesture sizes.  The call or the set is the statement written in place in the solid's
/// (`Chained::InPlace`, #745), and a face written in place in the call is one written in the call's.
fn reworded(prog: &Program, solid: syntax::StmtId,
            with: &impl Fn(&syntax::Sweep) -> Result<syntax::Sweep, String>)
    -> Option<Result<Edit, String>> {
    let in_place = |host: syntax::StmtId| prog.root().body.iter()
        .filter(move |st| st.chained == syntax::Chained::InPlace(host));
    use crate::flatten::said::{binding, said, Reader};
    // what the call or the set is rewritten in place of, and the sweep it says
    let (call, span, said) = in_place(solid).find_map(|st| match &st.kind {
        StmtKind::Instance(inst) => {
            let said = prog.resolve_component(&inst.component.text, None).ok()
                .and_then(|k| prog.components.get(k))
                .and_then(|c| {
                    let by = Reader { prog, module: c.module, made: &|_| None };
                    said(c.set.as_ref()?, &binding(c, inst), &|_, _| None, by)
                });
            Some((st.id, inst.span, said))
        }
        StmtKind::Set(set) => Some((st.id, st.span, by_hand(prog, &set.lit, 0)
            .and_then(crate::flatten::said::Gathered::sweep))),
        _ => None,
    })?;
    // (a motion's sweep has no extent of a face either)
    let said = said.filter(|s| !matches!(s.sweep, syntax::Sweep::Swept { .. } | syntax::Sweep::Rolled { .. }));
    let Some(crate::flatten::said::Said { sweep: was, of: face, .. }) = said else {
        return Some(Err("that solid is a set no sweep of a face says: change it where it is \
                         written".into()));
    };
    if matches!(was, syntax::Sweep::Through) {
        return Some(Err("that solid is a prism through everything, which nothing sizes".into()));
    }
    let face = syntax::ref_text(&face);
    // a face written in place in the call (`face(ab, bc, cd, da)`) is the parser's anonymous
    // face, named by a key no document can write: the call is rewritten with it as written
    let face = in_place(call).find_map(|st| match &st.kind {
        StmtKind::Decl(f) if f.kind == EntKind::Face && f.name.key().text == face => {
            prog.text().get(st.span.lo as usize..st.span.hi as usize).map(str::to_string)
        }
        _ => None,
    }).unwrap_or(face);
    Some((|| {
        let new = with(&was)?;
        let text = syntax::solid_word(&new, &face).ok_or("that solid is no sweep of a face")?;
        // written as the solid's whole statement, the call replaced in it: what no solid is made of
        // (`from: 5, to: 0`) is an error of the solid's, raised where its statement starts
        let at = prog.stmt(solid).map(|st| st.span).ok_or("no statement makes that solid")?;
        let had = prog.text();
        let part = |lo: u32, hi: u32| had.get(lo as usize..hi as usize)
            .ok_or("that solid's statement is no place in the source");
        let with = format!("{}{text}{}", part(at.lo, span.lo)?, part(span.hi, at.hi)?);
        checked_using(prog, Splice { at, with }, "std.solids", &[], Vec::new())
    })())
}

/// What a set written by hand at the root says (`flatten::said`), its names what the document's
/// own statements declare: a face, a line, or another set it is written over.
fn by_hand(prog: &Program, lit: &syntax::SetLit, deep: usize)
    -> Option<crate::flatten::said::Gathered> {
    use crate::flatten::said::{as_written, binding, Bound, Reader, DEEP};
    let named = |r: &syntax::Ref| prog.root().body.iter()
        .find(|st| r.path.is_empty() && st.kind.bound_name().is_some_and(|n| n.text == r.root.text));
    let kind = |r: &syntax::Ref| Some(Bound::Own(match &named(r)?.kind {
        StmtKind::Decl(d) => Some(d.kind),
        StmtKind::Chain(c) if c.closed => Some(EntKind::Face),
        _ => None,
    }));
    let made = |r: &syntax::Ref| match &named(r)?.kind {
        StmtKind::Set(set) if deep < DEEP => by_hand(prog, &set.lit, deep + 1),
        StmtKind::Instance(inst) => {
            let c = &prog.components[prog.resolve_component(&inst.component.text, None).ok()?];
            Reader { prog, module: c.module, made: &|_| None }
                .gather(c.set.as_ref()?, &binding(c, inst), &|_, _| None, deep)
        }
        _ => None,
    };
    Reader { prog, module: None, made: &made }.gather(lit, &kind, &as_written, deep)
}

/// `what union body`, `what cut body`, `what common body` — the body rule, a statement for each
/// solid in `what`, written as one splice (§6.9): a Boolean gesture joins several tools at once.
pub fn add_body_word(prog: &Program, word: syntax::BodyWord, what: &[&str], body: &str) -> Edit {
    if what.is_empty() {
        return Edit::none(prog, Some(format!("nothing to {} `{body}`", word.as_str())));
    }
    let stmts: Vec<StmtKind> = what.iter().map(|w| body_word(word, w, body)).collect();
    Edit::refused_or(prog, append_solids(prog, &stmts, Vec::new()))
}

/// The library's two words a gesture writes along a solid's edges (`std.rounds`): `round`, rounded
/// by a ball of radius `r`, and `chamfer`, cut by a flat `d` along each face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeWord {
    Round,
    Chamfer,
}

impl EdgeWord {
    pub fn parse(s: &str) -> Option<EdgeWord> {
        match s {
            "round" => Some(EdgeWord::Round),
            "chamfer" => Some(EdgeWord::Chamfer),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            EdgeWord::Round => "round",
            EdgeWord::Chamfer => "chamfer",
        }
    }

    /// The library module that defines the word, which the document `use`s to write it bare.
    fn module(self) -> &'static str {
        "std.rounds"
    }

    /// The word's one number, by its label: `round(r: 2mm)`, `chamfer(d: 1mm)`.
    fn key(self) -> &'static str {
        match self {
            EdgeWord::Round => "r",
            EdgeWord::Chamfer => "d",
        }
    }
}

/// **Round or chamfer edges** (the Fillet and Chamfer tools): edges of object `solid`, picked as
/// whole faces (every edge of each) and as single edges (the two faces meeting there, as
/// `mesh::face_edges` names them), written as the library's words over face paths, `size` the
/// radius or the leg as typed:
///
/// ```text
/// use std.rounds (round)
/// block.near round(r: 2) block       // a face: every edge of it
/// block.far round(r: 2) block.west   // an edge: where the two faces meet
/// round(r: 2) block                  // every face: every edge, its corners a ball's
/// ```
///
/// `whole` is the body picked whole — every edge of it, the last form, whatever `faces` and
/// `edges` say: a body already rounded has faces with no name to write, and is still a body.
///
/// Each face once and each edge no face already gives once, so a chain of edges is a statement a
/// link; which way each turns (a convex edge cut, a concave one filled) is the word's to read.
/// `use std.rounds` is brought in naming the word, or made to name it.  One splice, held to the
/// elaborator: a face with no name the source can write, faces that do not meet, two objects, or
/// a size the language refuses is refused in its words.
#[allow(clippy::too_many_arguments)]
pub fn add_rounds(
    prog: &Program,
    sk: &Sketch,
    solid: usize,
    word: EdgeWord,
    faces: &[String],
    edges: &[(String, String)],
    whole: bool,
    size: &str,
) -> Edit {
    Edit::refused_or(prog, rounds_edit(prog, sk, solid, word, faces, edges, whole, size))
}

#[allow(clippy::too_many_arguments)]
fn rounds_edit(
    prog: &Program,
    sk: &Sketch,
    solid: usize,
    word: EdgeWord,
    faces: &[String],
    edges: &[(String, String)],
    whole: bool,
    size: &str,
) -> Result<Edit, String> {
    let object = sk.solids.get(solid).ok_or("there is no such solid")?;
    let body = object.name.clone();
    // a body a file gives is the file's, never extended (#993 stage 2): a round is written on a
    // body made of it, as a body word is
    if matches!(object.def, crate::model::SolidDef::Given(..)) {
        return Err(crate::program::never_extended(&body, &format!(
            "to {} — `part := solid({body})` — and pick its edges", word.as_str())));
    }
    let size = size.trim();
    if size.is_empty() {
        return Err(format!("a {} says how big: {}", word.as_str(), match word {
            EdgeWord::Round => "its radius",
            EdgeWord::Chamfer => "how far its flat runs along each face",
        }));
    }
    if faces.is_empty() && edges.is_empty() && !whole {
        return Err(format!("nothing to {}: pick edges or faces of `{body}`", word.as_str()));
    }
    let evaluated = sk.evaluated_solid(solid, crate::solid::ApproximationPolicy::Mesh)?;
    let meets = evaluated.face_edges();
    // the faces the document can name, by their paths from the object (`face_paths`, the walk the
    // words' own `repeat` reads)
    let named: std::collections::BTreeSet<String> = crate::solid::faces::face_paths(sk, solid)
        .iter().map(|f| f.text()).filter(|p| !p.contains('#')).collect();
    // every face of the object, by its mesh's path, and as the source writes it where it can
    let all: Vec<(&str, Option<String>)> = evaluated.mesh().groups.iter().map(|g| {
        (g.path.as_str(), evaluated.face_route(&g.path).filter(|r| named.contains(r)))
    }).collect();
    let written = |f: &str| -> Result<String, String> {
        match all.iter().find(|(p, _)| *p == f) {
            None => Err(format!("`{f}` is no face of `{body}`")),
            Some((_, None)) => {
                Err(format!("this face of `{body}` has no name the document can write"))
            }
            Some((_, Some(route))) => Ok(format!("{body}.{route}")),
        }
    };
    let mut picked: Vec<(&str, String)> = Vec::new();
    for f in faces {
        if !picked.iter().any(|(p, _)| p == f) {
            picked.push((f, written(f)?));
        }
    }
    let said = |ops: &[&str]| StmtKind::Relation(syntax::Relation::of(
        syntax::RelationForm::Written(syntax::Written {
            word: syntax::Name::new(word.as_str()),
            fixity: if ops.len() == 1 {
                crate::constraints::Fixity::Prefix
            } else {
                crate::constraints::Fixity::Infix
            },
            ops: ops.iter().map(|o| syntax::Ref::new(o.to_string())).collect(),
            args: vec![syntax::OpArg::Named(
                syntax::Name::new(word.key()),
                syntax::Arg::Dim { text: size.to_string(), span: Span::default() },
            )],
            span: Span::default(),
            rates: Vec::new(),
            lowered: crate::syntax::Lowered::No,
        }),
    ));
    // an edge picked is written by its two faces' names: one with none is refused, never taken
    // as the whole body (which `all` below would read every face to be, none being nameable)
    for (a, b) in edges {
        written(a)?;
        written(b)?;
    }
    let mut stmts: Vec<StmtKind> = Vec::new();
    if whole || all.iter().all(|(f, w)| w.is_none() || picked.iter().any(|(p, _)| p == f)) {
        stmts.push(said(&[&body]));
    } else {
        stmts.extend(picked.iter().map(|(_, w)| said(&[w, &body])));
        let mut seen: Vec<(&str, &str)> = Vec::new();
        for (a, b) in edges {
            let (wa, wb) = (written(a)?, written(b)?);
            // in the order `face_edges` names a pair, whichever way a caller gave it
            let pair = if a <= b { (a.as_str(), b.as_str()) } else { (b.as_str(), a.as_str()) };
            if !meets.iter().any(|e| (e.faces.0.as_str(), e.faces.1.as_str()) == pair) {
                return Err(format!("`{wa}` and `{wb}` do not meet at an edge"));
            }
            let covered = picked.iter().any(|(p, _)| *p == pair.0 || *p == pair.1);
            if !covered && !seen.contains(&pair) {
                seen.push(pair);
                stmts.push(said(&[&wa, &wb]));
            }
        }
    }
    // what the word's own body refuses is said at the `use` that brought `std.rounds` in: the
    // statements and the `use` — grown, or a line of its own — are both what this edit wrote,
    // where they landed
    checked_using(prog, appending(prog, &stmts)?, word.module(), &[word.as_str()], Vec::new())
}

/// A round or chamfer's size to start from on object `solid`: a tenth of its least extent, to one
/// significant figure — what the tools offer before anybody types.  `None` for no object.
pub fn round_size(sk: &Sketch, solid: usize) -> Option<f64> {
    let s = sk.evaluated_solid(solid, crate::solid::ApproximationPolicy::Mesh).ok()?;
    let b = s.world_bounds();
    let least = (0..3).map(|k| b.hi[k] - b.lo[k]).filter(|d| *d > 0.0)
        .fold(f64::INFINITY, f64::min);
    least.is_finite().then(|| round_sig(least / 10.0, 1))
}
