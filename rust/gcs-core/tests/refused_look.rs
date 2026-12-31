//! **A look at a solid whose round the kernel refuses** (#961): the solid is drawn from its
//! material field (`EvaluatedSolid::unbuilt`, solids.md), and that field reads the round point by
//! point, each value a nearest-point search over the faces it rounds.  A mesher reads such a field
//! from an adaptive distance field at the resolution its pass needs (`SpatialField::cached`), as
//! it reads a sweep, so the searches follow the facets drawn; a field read in closed form is read
//! exactly, as ever.  And the refusal is known before the refinement starts, so it is said first
//! (`Sketch::field_meshed_ahead`).
use gcs_core::space;
use gcs_core::solid::{crease, ApproximationPolicy, DrawnFrom, FieldMesher, MaterialField, Query, Resolution, Source, Want};

use crate::common::{ent, text::solved};

/// A post 14 high on a disc of radius 5 about the origin with a chord each side at `x = ±3` (its
/// rim two arcs), cut by a lid tilted 20° about the y axis through (0, 0, 10), its rim along the
/// arcs `round`ed: to 5, the post's own radius, the ball stands still on the axis and each arc's
/// meeting is a stretch of the top's loop ending where the chords' faces cut across it, and past
/// one stretch the meeting comes back within both chords at the other, which the kernel refuses
/// (`fillet::dome_cut`, "halfway there is no section of a ball standing still"; with one chord, the
/// whole dome the chord cuts is built since #994: `standing_ends`); to 2, it rolls, and its end
/// against a chord is refused instead.
fn tilted_d_post(round: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round)\n\
        in std.top {{\n  o := point\n  fix((0, 0)) o\n  a := point\n  fix((3, -4)) a\n  b := point\n\
        \x20 fix((3, 4)) b\n  c := point\n  fix((-3, 4)) c\n  d := point\n  fix((-3, -4)) d\n  \
        side := arc(center: o, start: b, end: c) hint(r: 5)\n  back := line(c, d)\n  \
        other := arc(center: o, start: d, end: a) hint(r: 5)\n  flat := line(a, b)\n}}\n\
        post := solid(std.solids.Prism(face(side, back, other, flat), from: 0mm, to: 14mm))\n\
        across := axis hint(dir: (0, 1, 0))\nacross parallel std.y\n\
        u := axis hint(dir: (0.94, 0, -0.34))\nu perpendicular across\nu angle(20deg, about: std.y) std.x\n\
        slant := plane(u: u, v: across)\nfix(origin == (0mm, 0mm, 10mm)) slant\n\
        in slant {{\n  p := point\n  q := point\n  r := point\n  s := point\n\
        \x20 fix((-20, -20)) p\n  fix((20, -20)) q\n  fix((20, 20)) r\n  fix((-20, 20)) s\n\
        \x20 (pq := line(p, q)) -> (qr := line(q, r)) -> (rs := line(r, s)) -> (sp := line(s, p)) -> close\n}}\n\
        lid := solid(std.solids.Prism(face(pq, qr, rs, sp), from: 0mm, to: 30mm))\n\
        drum := solid(post)\nlid cut drum\ndrum.lid {round} drum.post.side\n")
}

/// `bracket.sv` (an L bracket, its foot filled into its plate) with a short slot across the
/// crease, along it, in place of its slots: each run ends on one of the slot's round ends, which
/// its section reaches past — into the slot between them, where neither run's end is the other's —
/// refused by the lowering itself, before the kernel is asked ("a run its curved end does not cut
/// off", `round_lowering::a_refused_rounds_piece_is_said_at_its_round`).  `round` false leaves the
/// fill out.  (`tilted_d_post` with one chord, square-topped, its arc's rim rounded to the post's
/// radius, was refused here as "a stretch of a circle its end does not cut off"; its ring is now
/// carried round to the middle of the flat and built, #962 item 3:
/// `curved_ends::a_ds_rim_rounded_to_its_radius_is_a_dome_its_flat_cuts`.)
fn slotted_bracket(round: bool) -> String {
    let src = include_str!("../../examples/rounds/bracket.sv");
    let slots = src.find("  // a slot along the foot").unwrap();
    let fill = src.find("  body.foot round").unwrap();
    let slot = "  slot := Block(x0: 5.5mm, x1: 6.5mm, y0: -1mm, y1: 1mm, z0: -1mm, z1: 7mm)\n  \
        slot.body cut body\n  near := Post(x: 6mm, y: -1mm, d: 1mm, z0: -1mm, z1: 7mm)\n  \
        near.body cut body\n  far := Post(x: 6mm, y: 1mm, d: 1mm, z0: -1mm, z1: 7mm)\n  \
        far.body cut body\n";
    let line = "  body.foot round(r: r) body.plate\n";
    let rest = if round { &src[fill..] } else { &src[fill + line.len()..] };
    format!("{}{slot}{rest}", &src[..slots])
}

/// A field's reading at `p` from a mesher at `resolution` (`Source::Cached`), and exactly.
fn read(field: &MaterialField, p: [f64; 3], resolution: Resolution) -> (f64, f64) {
    let cached = field.query(p, &mut Query { source: Source::Cached(resolution), ..Query::at(p) }).value;
    (cached, field.query(p, &mut Query::at(p)).value)
}

/// Points on a lattice through the box `lo`..`hi`, `n` a side.
fn lattice(lo: [f64; 3], hi: [f64; 3], n: usize) -> Vec<[f64; 3]> {
    let at = |k: usize, i: usize| lo[k] + (hi[k] - lo[k]) * (i as f64 + 0.37) / n as f64;
    (0..n * n * n).map(|i| [at(0, i % n), at(1, i / n % n), at(2, i / (n * n))]).collect()
}

/// Each refusal, the kernel's and the lowering's, is known before the field is meshed, in the
/// words an export of it says; asking meshes nothing.  A round the kernel builds has nothing to
/// say, and nor does a solid with no round.
#[test]
fn a_refused_round_is_said_before_its_field_is_meshed() {
    let kernels = "their meeting comes back within the faces it ends on past it";
    let lowerings = "a run its curved end does not cut off";
    for (src, solid, why) in [(tilted_d_post("round(r: 5mm)"), "drum", kernels),
                              (slotted_bracket(true), "bracket.body", lowerings)] {
        let e = solved(&src);
        let i = ent(&e, solid).i();
        let clock = std::time::Instant::now();
        let ahead = e.sketch.field_meshed_ahead(i).expect("the field is to be meshed");
        assert!(clock.elapsed().as_secs_f64() < 2.0, "asking meshed nothing");
        assert_eq!(ahead.from, DrawnFrom::Field);
        assert!(ahead.why.contains(why), "{}", ahead.why);
    }
    let e = solved(&tilted_d_post("round(r: 5mm)"));
    assert_eq!(e.sketch.field_meshed_ahead(ent(&e, "post").i()), None);
    let dome = solved(include_str!("../../examples/rounds/dome.sv"));
    assert_eq!(dome.sketch.field_meshed_ahead(ent(&dome, "drum").i()), None);
}

/// **Asked whether it builds, a refused round is answered with why, and its field is not meshed**
/// (#961): `--build` gave the mesher a minute on a pocket's floor round wider than its corner, and led
/// with the mesher's own refusal, that its curves could not be protected. Said at once, in the words
/// that name the corner and the ball.
#[test]
fn a_refused_round_is_said_not_built_without_its_field_meshed() {
    let e = solved("unit mm\nuse std\nuse std.solids (cut)\nuse std.rounds (round)\nin std.top {\n  a := point\n  b := point\n  \
        c := point\n  d := point\n  fix((-60, -40)) a\n  fix((60, -40)) b\n  fix((60, 40)) c\n  fix((-60, 40)) d\n  \
        plate_f := face(a, b, c, d, -> close)\n  p := point\n  q := point\n  r := point\n  s := point\n  fix((-30, -20)) p\n  \
        fix((30, -20)) q\n  fix((30, 20)) r\n  fix((-30, 20)) s\n  (e0 := line(p, q)) -> (k1 := round(r: 5mm)) \
        (e1 := line(q, r)) -> (k2 := round(r: 5mm)) (e2 := line(r, s)) -> (k3 := round(r: 5mm)) (e3 := line(s, p)) \
        -> (k0 := round(r: 5mm)) close\n  pocket_f := face(e0, k1, e1, k2, e2, k3, e3, k0)\n}\n\
        plate := solid(std.solids.Prism(plate_f, from: 0mm, to: 20mm))\n\
        pocket := solid(std.solids.Prism(pocket_f, from: 10mm, to: 21mm))\npocket cut plate\n\
        plate.pocket.far round(r: 8mm) plate.pocket\n");
    let i = ent(&e, "plate").i();
    let clock = std::time::Instant::now();
    let found = gcs_core::brep::export::all_built(&e.sketch, &[i]);
    assert!(clock.elapsed().as_secs_f64() < 5.0, "its field was meshed: {:?}", clock.elapsed());
    assert!(found.refused.is_empty() && !found.sound(), "{:?}", found.refused);
    let [(of, why)] = &found.drawn[..] else { panic!("{} said not built", found.drawn.len()) };
    assert!(*of == i && why.why.contains("of radius 8mm") && why.why.contains("tighter than the ball"), "{}", why.why);
}

/// **A file of a part whose round cannot exist ends at once with the reason** (#1731): a rod's end
/// rounded wider than the rod meshed its field for over a minute, and gave no file.  Nothing is
/// evaluated for it, counted and not timed; and a round only not built is still written.
#[test]
fn a_part_whose_round_cannot_exist_is_written_to_no_file() {
    let rod = solved("unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\nin std.top {\n  o := point\n  \
        fix((0, 0)) o\n  c := circle(center: o)\n  radius(5mm) c\n}\n\
        rod := solid(std.solids.Prism(face(c), from: 0mm, to: 20mm))\npart := solid(rod)\n\
        part.rod.near round(r: 7mm) part.rod.c\n");
    let (sk, i, policy) = (&rod.sketch, ent(&rod, "part").i(), ApproximationPolicy::Mesh);
    let why = sk.field_meshed_ahead(i).unwrap();
    assert!(why.impossible, "{why}");
    for refused in [gcs_core::gltf::checked_glb(sk, &[i], policy).map(|_| ()), sk.evaluated_for_file(i, policy).map(|_| ())] {
        let said = refused.unwrap_err();
        assert!(said.starts_with("`part` is not written: no such shape exists, not built: "), "{said}");
        assert!(sk.built_solid(i, policy).is_none(), "nothing was evaluated for it");
    }
    let tilted = solved(TILTED);
    let i = ent(&tilted, "drum").i();
    let why = tilted.sketch.field_meshed_ahead(i).unwrap();
    assert!(!why.impossible, "{why}");
}

/// A mesher reads a field that searches from its adaptive distance field: within the cells' reach
/// of the exact value everywhere, its sign wherever the surface is farther than a cell, and the
/// same field read exactly by anything else.  One read in closed form — the post alone, a prism —
/// is read exactly whatever is asked, bit for bit.
#[test]
fn a_mesher_reads_a_round_that_searches_from_its_distance_field() {
    let e = solved(&tilted_d_post("round(r: 5mm)"));
    let drum = MaterialField::read(&e.sketch, ent(&e, "drum").i(), 1e-10).unwrap();
    let post = MaterialField::read(&e.sketch, ent(&e, "post").i(), 1e-10).unwrap();
    let resolution = Resolution { finest: 0.05, coarsest: 0.8, tolerance: 0.005 };
    // a cell's reach: no interpolated value is farther than a coarsest cell's diagonal off
    let reach = 3f64.sqrt() * resolution.coarsest;
    let (mut off, mut differ) = (0.0f64, 0);
    for p in lattice([-6.0, -6.0, -1.0], [6.0, 6.0, 15.0], 9) {
        let (cached, exact) = read(&drum, p, resolution);
        off = off.max((cached - exact).abs());
        assert!((cached - exact).abs() <= reach, "{p:?}: {cached} against {exact}");
        if exact.abs() > reach { assert_eq!(cached < 0.0, exact < 0.0, "{p:?}"); }
        if cached != exact { differ += 1; }
        let (cached, exact) = read(&post, p, resolution);
        assert_eq!(cached.to_bits(), exact.to_bits(), "{p:?}: the prism is read exactly");
        // a sign alike
        let sign = |s: Source| post.query(p, &mut Query { want: Want::Sign, source: s, ..Query::at(p) }).value;
        assert_eq!(sign(Source::Cached(resolution)).to_bits(), sign(Source::Exact).to_bits());
    }
    // the round is read from the cache, not the search
    assert!(differ > 0 && off > 0.0, "the searched field is read from its cache");
}

/// The seconds this thread has run, where the system says (Linux's `schedstat`).
fn thread_seconds() -> Option<f64> {
    let stat = std::fs::read_to_string("/proc/thread-self/schedstat").ok()?;
    Some(stat.split_whitespace().next()?.parse::<f64>().ok()? * 1e-9)
}

/// **Drawn in time that follows the facets** (#961's sibling refusal): meshing the field of a
/// post whose round the lowering refused took 18–25 s natively before the round was read from a
/// distance field and about 2.5 s after (the kernel's refusal, the issue's: about a minute and
/// 6 s); the slotted bracket's, about 3 s alone under the test profile, is held to thirty seconds
/// of its thread's time.  What was said ahead is what the evaluation carries, and the surface it
/// gives holds the bracket unrounded and no more than the fill all along its edge adds.
#[test]
fn a_solid_whose_round_is_refused_is_drawn_in_bounded_time() {
    let e = solved(&slotted_bracket(true));
    let i = ent(&e, "bracket.body").i();
    let ahead = e.sketch.field_meshed_ahead(i).expect("the field is to be meshed");
    // a fill the kernel could not finish is never said to be impossible
    assert!(!ahead.impossible, "{ahead}");
    let (clock, cpu) = (std::time::Instant::now(), thread_seconds());
    let solid = e.sketch.evaluated_solid(i, ApproximationPolicy::Mesh).expect("drawn from its field");
    // the thread's own time where the system keeps it, so a loaded machine is not read as a slow
    // mesh (the whole suite at once made the wall clock ten times this test's alone)
    let took = match (cpu, thread_seconds()) {
        (Some(a), Some(b)) => b - a,
        _ => clock.elapsed().as_secs_f64(),
    };
    assert!(took < 30.0, "{took} s");
    assert_eq!(solid.unbuilt(), Some(&ahead));
    // its field's one mesh is found built whatever approximation is asked (`Sketch::built_solid`)
    let found = e.sketch.built_solid(i, ApproximationPolicy::Report).expect("built").unwrap();
    assert!(std::rc::Rc::ptr_eq(&found, &solid));
    // drawn, a second look meshes nothing more, and says the same
    assert_eq!(e.sketch.field_meshed_ahead(i).as_ref(), Some(&ahead));
    // the bracket built exactly without its fill, and that fill's section, (1 − π/4) r² with r 3,
    // along all 40 of its edge: the fill adds to the one, and no more than the other (the slot
    // takes some of it)
    let bare = solved(&slotted_bracket(false));
    let say = gcs_core::brep::sweep::Say { stage: &|_: &str| {}, mark: &|_| {} };
    let unrounded = gcs_core::brep::export::exact(&bare.sketch, ent(&bare, "bracket.body").i(), None,
        None, &say).expect("the bracket unrounded is built").solid;
    let unrounded = gcs_core::brep::props::volume(&unrounded);
    let fill = (1.0 - std::f64::consts::FRAC_PI_4) * 9.0 * 40.0;
    let v = solid.volume();
    assert!(v > unrounded && v < unrounded + fill, "{v} against {unrounded} and {fill} more");
}

/// **The nearest face and edge read by their boxes are the ones every face and edge read gives**
/// (#996): a field over a body's faces asks, at every step of every query, which of a group of
/// faces has the nearest patch (`BodyFaces::nearest_patch`) and which edge is nearest
/// (`nearest_edge`), and each reads only what its box lets come within the best so far.  At points
/// all round bodies with rounds — a tee's crotch rolled along its saddle, its edges traced; a slab
/// drilled twice and rounded all over; the bracket whose fill the lowering refuses, its stratum —
/// each answer is the scan's, to the bit and the first among equals: the face, its distance, the
/// edge, its point.  Each is read from no warm start (`util::warm::fresh`): a search's start is
/// the last foot its thread found on that surface, which moves the last bits of what it settles on,
/// so two reads of one patch are alike only from the same start.
#[test]
fn the_nearest_face_and_edge_read_by_their_boxes_are_the_scans() {
    use gcs_core::brep::util::warm::fresh;
    use gcs_core::solid::faces::BodyFaces;
    let bodies: Vec<(gcs_core::program::Elaborated, &str, bool)> = vec![
        (solved(include_str!("../../examples/rounds/tee.sv")), "tee", true),
        (solved(include_str!("../../examples/rounds/bores.sv")), "slab", true),
        (solved(&slotted_bracket(true)), "bracket.body", false),
    ];
    let mut rng = gcs_core::rng::Rng::new(996);
    for (e, name, whole) in &bodies {
        let i = ent(e, name).i();
        let body = if *whole { BodyFaces::whole(&e.sketch, i) } else { gcs_core::solid::faces::cached(&e.sketch, i) }
            .unwrap_or_else(|why| panic!("{name}: {why}"));
        let (b, _, _) = body.brep();
        let (lo, hi) = b.bounds();
        let n = b.faces().len();
        let all: Vec<usize> = (0..n).collect();
        let edges: Vec<u32> = (0..b.edges().len() as u32).collect();
        // the groups a field asks of: every face, every third, and each face with its neighbours
        let mut groups: Vec<Vec<usize>> = vec![all.clone(), all.iter().copied().step_by(3).collect()];
        groups.extend((0..n).map(|fi| {
            let mut g: Vec<usize> = body.face_edges(fi).iter().flat_map(|&e| body.faces_of(e).to_vec()).collect();
            g.sort_unstable();
            g.dedup();
            g
        }));
        let patch = |fi: usize, p: [f64; 3]| fresh(|| body.patch_distance(fi, p));
        let edge = |es: &[u32], p: [f64; 3]| fresh(|| body.nearest_edge(es, p));
        for k in 0..300 {
            // within the body's box grown by a fifth each way (millimetres), read in model units
            let q: [f64; 3] = std::array::from_fn(|a| {
                let (l, h) = (lo[a], hi[a]);
                l - 0.2 * (h - l) + 1.4 * (h - l) * rng.uniform(0.0, 1.0)
            });
            let p = body.back(q);
            // a face's patch distance: its foot's where that is on it, else its edges' each read alone
            for fi in 0..n {
                let scan = match fresh(|| body.off_face(fi, p)) {
                    None => patch(fi, p),
                    Some(_) => body.face_edges(fi).iter().map(|&e| edge(&[e], p).unwrap().2)
                        .fold(f64::INFINITY, f64::min),
                };
                assert_eq!(patch(fi, p).to_bits(), scan.to_bits(), "{name}: face {fi} at {p:?}");
            }
            for g in &groups {
                let scan = g.iter().map(|&fi| (patch(fi, p), fi)).min_by(|a, b| a.0.total_cmp(&b.0));
                let read = fresh(|| body.nearest_patch(g, p));
                assert_eq!(read.map(|(d, f)| (d.to_bits(), f)), scan.map(|(d, f)| (d.to_bits(), f)),
                           "{name}: point {k} {p:?} among {g:?}");
            }
            for es in [&edges[..], body.face_edges(k % n)] {
                let scan = es.iter().map(|&e| edge(&[e], p).unwrap()).min_by(|a, b| a.2.total_cmp(&b.2));
                let read = edge(es, p);
                assert_eq!(read.map(|(e, x, d)| (e, x.map(f64::to_bits), d.to_bits())),
                           scan.map(|(e, x, d)| (e, x.map(f64::to_bits), d.to_bits())), "{name}: point {k} {p:?}");
            }
        }
    }
}

/// A plate 60 by 60 by 20, its top edge at x = 30 rounded to 5, or a wall ten thick and 50 high
/// standing on that end of it with the corner between them filled to 5; and a cylinder at `x`, cut
/// from it or joined to it, rounded to 2 where it meets the plate's top.
fn round_across_a_round(x: f64, r: f64, wall: bool, word: &str) -> String {
    let block = |n: &str, x0: f64, x1: f64| {
        let at = [(x0, -30.), (x1, -30.), (x1, 30.), (x0, 30.)];
        let points: String = at.iter().enumerate()
            .map(|(i, (x, y))| format!("  {n}{i} := point\n  fix(({x}, {y})) {n}{i}\n")).collect();
        let sides: String = (0..4).map(|i| format!("  {n}s{i} := line({n}{i}, {n}{})\n", (i + 1) % 4)).collect();
        format!("{points}{sides}  {n}f := face({n}s0, {n}s1, {n}s2, {n}s3)\n")
    };
    let (walled, top) = if wall { (block("w", 20., 30.), 40.) } else { (String::new(), 35.) };
    let edge = if wall {
        "wa := solid(std.solids.Prism(wf, from: 0mm, to: 50mm))\np0 := solid(base)\nwa union p0\n\
         p0.wa.ws3 round(r: 5mm) p0.base.near\n"
    } else { "p0 := solid(base)\np0.base.near round(r: 5mm) p0.base.bs1\n" };
    format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut, union)\nuse std.rounds (round)\n\
        in std.top {{\n{}{walled}  kc := point\n  fix(({x}, 0)) kc\n\
        \x20 kk := circle(center: kc) hint(r: {r})\n  radius({r}mm) kk\n  kf := face(kk)\n}}\n\
        base := solid(std.solids.Prism(bf, from: 0mm, to: 20mm))\n\
        bo := solid(std.solids.Prism(kf, from: 10mm, to: {top}mm))\n{edge}\
        part := solid(p0)\nbo {word} part\npart.bo round(r: 2mm) part.p0.base.near\n", block("b", -30., 30.))
}

/// **A refused round leaves its body's picture** (#961): the hole at 20 and the boss by the wall at
/// 10 are refused, and each is drawn from its field; the others were refused, are built since, and
/// have fields to mesh all the same.  Each is meshed to a closed surface lying on its field, and
/// none was: two feature curves met where neither ended, or one ran over itself, and what could not
/// be protected apart was not drawn at all.  A hole's floor met by two edges down its wall; a rim
/// met twice by one crease, the second time cut where the first had left it (a chord across the
/// hole); a boss's foot whose crease came round to where it began past a corner; a wall's edges
/// running on down the plate's side flush with it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, five bodies meshed from fields that search: make test-slow")]
fn a_refused_rounds_body_is_drawn_where_its_edges_cross() {
    for (x, r, wall, word) in [(20., 8., false, "cut"), (17.5, 8., false, "cut"), (17.001, 8., false, "union"),
                               (8., 6., true, "union"), (10., 6., true, "union")] {
        let what = format!("{word} at {x}, wall {wall}");
        let e = solved(&round_across_a_round(x, r, wall, word));
        let i = e.map.ent_named("part").unwrap().i();
        let surface = FieldMesher::new(&e.sketch, i).unwrap().finish().unwrap_or_else(|why| panic!("{what}: {why}"));
        let mut edges = std::collections::BTreeMap::new();
        for t in &surface.triangles {
            for j in 0..3 { *edges.entry((t[j], t[(j + 1) % 3])).or_insert(0) += 1; }
        }
        assert!(edges.iter().all(|(&(a, b), &n)| n == 1 && edges.get(&(b, a)) == Some(&1)), "{what}: not closed");
        let field = MaterialField::read(&e.sketch, i, 1e-10).unwrap();
        // the facets' own distance from the surface is a two-thousandth of the body's box, 0.044
        for &v in surface.vertices.iter().step_by(surface.vertices.len() / 200 + 1) {
            let off = field.query(v, &mut Query::at(v)).value.abs();
            assert!(off < 0.05, "{what}: {v:?} is {off} off the surface");
        }
    }
}

/// **A cell is read coarse only where its faces' centres read right too** (#961): round the mouth of
/// a hole, or the foot of a boss, whose round runs on over another, read at the resolution a
/// preview meshes at, nothing is off the exact field by half a finest cell.  Only the cell's own
/// centre was tested, and a cell the round's edge crosses was let through 0.17 off beside others
/// split, the reading jumping between them.
#[test]
fn a_round_read_from_its_distance_field_is_near_it_all_round() {
    let resolution = Resolution { finest: 0.218, coarsest: 2.18, tolerance: 0.00436 };
    for (x, r, wall, word) in [(18., 8., false, "cut"), (20., 8., false, "cut"), (10., 6., true, "union")] {
        let e = solved(&round_across_a_round(x, r, wall, word));
        let field = MaterialField::read(&e.sketch, ent(&e, "part").i(), 1e-10).unwrap();
        let mut worst = (0.0f64, [0.; 3]);
        for i in 0..360 * 12 {
            // on the quarter circle the round of 2 has where the plate is flat, and beside the
            // round where it is not
            let turn = ((i / 12) as f64 + 0.3).to_radians();
            let u = ((i % 12) as f64 + 0.5) / 12. * std::f64::consts::FRAC_PI_2;
            let out = r + 2. - 2. * u.cos();
            let z = if word == "cut" { 18. + 2. * u.sin() } else { 22. - 2. * u.sin() };
            let p = [x + out * turn.cos(), out * turn.sin(), z];
            let (cached, exact) = read(&field, p, resolution);
            if (cached - exact).abs() > worst.0 { worst = ((cached - exact).abs(), p); }
        }
        assert!(worst.0 < 0.5 * resolution.finest, "{word} at {x}: {} off at {:?}", worst.0, worst.1);
    }
}

/// **A crease that comes to nothing is not walked back** (#961): the edge of the round at the foot
/// of the boss by the wall goes up the boss's side and is all but tangent to it at the top.  The
/// steps shrink there, so more of the path than the last few is near: that was taken for a loop
/// come back to, and the curve jumped back over itself, which cannot be protected.  Followed from
/// three places on it, each step goes on from the last.
#[test]
fn a_crease_that_comes_to_nothing_is_not_walked_back() {
    let e = solved(&round_across_a_round(10., 6., true, "union"));
    let field = MaterialField::read(&e.sketch, ent(&e, "part").i(), 1e-10).unwrap();
    let options = crease::CreaseOptions { step: 1.13, tolerance: 1e-7, time_gap: 0.1, centre: [0., 0., 25.],
        radius: 60., max_points: 2000 };
    let mut reached = 0;
    for p in [[17.2736, -4.8250, 20.5469], [15.9228, -3.9289, 20.6060], [15.2889, -3.5088, 21.2982]] {
        // the two operands that meet there, as the points about it read them
        let mut ops = Vec::new();
        for d in lattice([-0.2; 3], [0.2; 3], 6) {
            let q = std::array::from_fn(|k| p[k] + d[k]);
            if let Some(o) = field.query(q, &mut Query::at(q)).operand {
                if !ops.contains(&o) { ops.push(o); }
            }
        }
        for (i, &a) in ops.iter().enumerate() {
            for &b in &ops[i + 1..] {
                for c in crease::creases(&field, &[(p, [a, b])], &options) {
                    // up to where it comes to nothing
                    if c.points.iter().any(|x| x[2] > 22.4 && x[0] < 15.01) { reached += 1; }
                    for w in c.points.windows(3) {
                        let (d, e) = (space::sub(w[1], w[0]), space::sub(w[2], w[1]));
                        assert!(space::dot(d, e) > 0., "{:?} at {:?}, on a crease ending {:?}", w[2], w[1], c.ends);
                    }
                }
            }
        }
    }
    assert!(reached >= 1, "no crease followed to its end");
}

/// **A part is drawn without the round that is refused** (#961): the slotted bracket's fill, which the
/// kernel cannot finish, and a pocket's floor rounded wider than its corners, which cannot exist, each
/// left out and everything else built exactly — the volume that of the same document without the
/// round.  The drawing's own solid is refused as before, so nothing that measures or exports it reads
/// the part drawn; and a part whose rounds are all built has nothing to leave out.
#[test]
fn a_part_is_drawn_without_the_round_that_is_refused() {
    let volume = |sk: &gcs_core::model::Sketch, i: usize| {
        let say = gcs_core::brep::sweep::Say { stage: &|_: &str| {}, mark: &|_| {} };
        gcs_core::brep::props::volume(&gcs_core::brep::export::exact(sk, i, None, None, &say).expect("built").solid)
    };
    let corner = include_str!("../../examples/rounds/corner.sv");
    let over = corner.replace("\nr := 5mm", "\nr := 6mm");
    let square = corner.replace("plate.pocket.far round(r: r) plate.pocket", "");
    assert!(square.len() < corner.len() && over != corner);
    for (src, bare, name) in [(slotted_bracket(true), slotted_bracket(false), "bracket.body"), (over, square, "plate")] {
        let (e, bare) = (solved(&src), solved(&bare));
        let i = ent(&e, name).i();
        let (without, left) = gcs_core::solid::without::refused(&e.sketch, i).unwrap_or_else(|| panic!("{name}"));
        assert!(!left.is_empty());
        let (v, plain) = (volume(&without, i), volume(&bare.sketch, ent(&bare, name).i()));
        assert!((v - plain).abs() < 1e-9 * plain, "{name}: {v} against {plain}");
        let say = gcs_core::brep::sweep::Say { stage: &|_: &str| {}, mark: &|_| {} };
        assert!(gcs_core::brep::export::exact(&e.sketch, i, None, None, &say).is_err(), "{name}");
    }
    let e = solved(corner);
    assert!(gcs_core::solid::without::refused(&e.sketch, ent(&e, "plate").i()).is_none());
}

/// **The part a host drew without a refused round is only drawn** (#961): where a page builds every
/// object elsewhere, `Builder::without_refused` builds a refused plate without its round, and once
/// supplied beside the refusal the solid is drawn and picked as that — while its evaluation, which
/// a measure, a claim and an export read, is refused in the same words still.  It is taken only of
/// a solid that is refused, and an edit of the drawing drops it with the refusal.
#[test]
fn a_part_without_its_refused_round_is_drawn_and_never_measured() {
    use gcs_core::brep::export::Builder;
    let corner = include_str!("../../examples/rounds/corner.sv");
    let mut e = solved(&corner.replace("\nr := 5mm", "\nr := 6mm"));
    let i = ent(&e, "plate").i();
    let mut builder = Builder::without_refused(&e.sketch, i).expect("its round is left out");
    while !builder.step().expect("the rest is built") {}
    let display = builder.display().unwrap().clone();
    e.sketch.supply_objects(true);
    assert_eq!(e.sketch.object_jobs().iter().map(|j| j.solid).collect::<Vec<_>>(), [i]);
    assert!(e.sketch.draw_without(i, display.clone()).is_err(), "not refused yet");
    e.sketch.refuse_object(i, "no such round").unwrap();
    let mesh = ApproximationPolicy::Mesh;
    assert!(e.sketch.drawn_solid(i, mesh).is_err(), "nothing to draw yet");
    e.sketch.draw_without(i, display).unwrap();
    // drawn: the plate less its pocket square-floored, within what the mesh's chords leave
    let v = e.sketch.drawn_solid(i, mesh).expect("drawn").volume();
    let exact = 192000.0 - 10.0 * (2400.0 - 25.0 * (4.0 - std::f64::consts::PI));
    assert!((v - exact).abs() < 20.0, "{v} against {exact}");
    assert_eq!(gcs_core::overview::unbuilt(&e.sketch), [(i, "no such round".to_string())]);
    for policy in [mesh, ApproximationPolicy::Report] {
        assert_eq!(e.sketch.evaluated_solid(i, policy).err().as_deref(), Some("no such round"));
    }
    // the drawing moved on: neither the refusal nor the part drawn is of it
    let p = e.sketch.params.iter().position(|p| (p.value - 60.0).abs() < 1e-9).expect("the plate's width");
    let mut x = e.sketch.get_x();
    x[p] += 1.0;
    e.sketch.set_x(&x);
    assert!(e.sketch.drawn_solid(i, mesh).is_err());
}

/// The post 14 high on an arc of radius 5 closed by three sides, under a lid tilted 20° whose rim is
/// rounded to the post's own radius: `cli::refused_post`'s, the kernel's refusal.
const TILTED: &str = "unit mm
use std
use std.solids (cut, union, common)
use std.rounds (round)
in std.top {
  o := point
  fix((0, 0)) o
  a := point
  fix((3, -4)) a
  b := point
  fix((3, 4)) b
  side := arc(center: o, start: b, end: a) hint(r: 5)
  c := point
  fix((4.5, -2)) c
  d := point
  fix((4.5, 2)) d
  lower := line(a, c)
  flat := line(c, d)
  upper := line(d, b)
}
post := solid(std.solids.Prism(face(side, lower, flat, upper), from: 0mm, to: 14mm))
drum := solid(post)
across := axis hint(dir: (0, 1, 0))
across parallel std.y
u := axis hint(dir: (0.94, 0, -0.34))
u perpendicular across
u angle(20deg, about: std.y) std.x
slant := plane(u: u, v: across)
fix(origin == (0mm, 0mm, 10mm)) slant
in slant {
  p := point
  q := point
  r := point
  s := point
  fix((-20, -20)) p
  fix((20, -20)) q
  fix((20, 20)) r
  fix((-20, 20)) s
  (pq := line(p, q)) -> (qr := line(q, r)) -> (rs := line(r, s)) -> (sp := line(s, p)) -> close
}
lid := solid(std.solids.Prism(face(pq, qr, rs, sp), from: 0mm, to: 30mm))
lid cut drum
drum.lid round(r: 5mm) drum.post.side
";

/// **A meeting that comes back within what cuts it is read there too** (#1731): the lid's plane and
/// the post's cylinder meet round an ellipse, which leaves the two sides the rim ends on and comes
/// back within them where the post is cut flat, nearer the axis than the rim is.  A step from a
/// point by the axis found that stretch or missed it, and the round's `distance(p, crease) <=
/// distance(p, meeting)` jumped by a quarter: blades of what the round takes stood a hundredth
/// thick, and once the field was read finely enough to see them nothing meshed.  A body's field
/// changes no faster than the way gone.
#[test]
fn a_meeting_that_comes_back_within_its_cut_is_read_there() {
    let e = solved(TILTED);
    let i = ent(&e, "drum").i();
    let field = MaterialField::read(&e.sketch, i, 1e-10).unwrap();
    for (x, z) in [(0.65, 9.9), (0.8, 9.9), (0.3, 9.9), (1.5, 10.), (0.65, 10.1), (2.5, 10.)] {
        let read: Vec<f64> = (-400..=400).map(|k| {
            let p = [x, 5e-4 * k as f64, z];
            field.query(p, &mut Query::at(p)).value
        }).collect();
        for (k, w) in read.windows(2).enumerate() {
            assert!((w[1] - w[0]).abs() < 5e-4 * 1.001, "at ({x}, {}, {z}): {} then {}",
                5e-4 * (k as f64 - 400.), w[0], w[1]);
        }
    }
}

/// And meshed, the same body is a closed surface: it was refused as no manifold, the mesher at work
/// on blades of the field's own.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a body meshed from a field that searches: make test-slow")]
fn a_meeting_that_comes_back_within_its_cut_leaves_a_body_that_meshes() {
    let e = solved(TILTED);
    let i = ent(&e, "drum").i();
    assert!(e.sketch.field_meshed_ahead(i).is_some());
    let surface = FieldMesher::new(&e.sketch, i).unwrap().finish().unwrap();
    let mut edges = std::collections::BTreeMap::new();
    for t in &surface.triangles {
        for k in 0..3 { *edges.entry((t[k], t[(k + 1) % 3])).or_insert(0) += 1; }
    }
    assert!(edges.iter().all(|(&(a, b), &n)| n == 1 && edges.get(&(b, a)) == Some(&1)), "not closed");
}
