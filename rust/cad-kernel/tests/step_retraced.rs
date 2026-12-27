//! **A ring of a face's boundary that runs out and back over its own edges is refused**
//! (`step_read::sound`'s `retraced`, #993). A closed rim is parted into three edges on its one
//! curve, as OCCT writes a rim other faces share, and one of them has its sense turned: it covers
//! the other two where it should close them, and the ring bounds nothing. Read, half a ball was the
//! whole of it, and a frustum its whole cone.
use crate::common::step::Ents;
use cad_kernel::boolean::{combined, Op};
use cad_kernel::build::{cone, prism, sphere, square, torus, Profile, ProfileEdge};
use cad_kernel::geom::{Frame, V};
use cad_kernel::props::volume;
use cad_kernel::step::{write, Fit};
use cad_kernel::step_read::context::Context;
use cad_kernel::step_read::sound::sound;
use cad_kernel::step_read::{read, Refusal};
use cad_kernel::topo::{Brep, EdgeCurve};

const Z: V = [0., 0., 1.];

fn measured(text: &str) -> Result<f64, Refusal> { read(text).map(|g| g.iter().map(|s| volume(&s.brep)).sum()) }

/// The entity of `text` defined as `#id = …;`: where its right-hand side stands.
fn entity(text: &str, id: u32) -> std::ops::Range<usize> {
    let mut at = 0;
    loop {
        let i = at + text[at..].find(&format!("#{id}")).unwrap_or_else(|| panic!("no #{id}"));
        let rest = &text[i + format!("#{id}").len()..];
        if let Some(rhs) = rest.trim_start().strip_prefix('=') {
            let start = text.len() - rhs.len();
            return start..start + rhs.find(';').unwrap();
        }
        at = i + 1;
    }
}

/// `text` with its closed edge `edge` parted at the points `at` into edges on its one curve, each
/// in the edge's sense, and every loop that uses it using them; and their entities.
fn parted(text: &str, edge: u32, at: &[V]) -> (String, Vec<u32>) {
    let mut text = text.to_string();
    let ids = |t: &str| -> Vec<u32> { t.split('#').skip(1).filter_map(|s| s.split(|c: char| !c.is_ascii_digit()).next()?.parse().ok()).collect() };
    let mut last = ids(&text).into_iter().max().unwrap();
    let mut laid = String::new();
    let mut lay = |rhs: String| -> u32 { last += 1; laid += &format!("#{last}={rhs};\n"); last };
    let old = text[entity(&text, edge)].to_string();
    let [v, w, curve] = ids(&old)[..] else { panic!("{old}") };
    assert_eq!(v, w, "{old}: not closed");
    let sense = if old.contains(".T.") { ".T." } else { ".F." };
    let mut ends = vec![v];
    for p in at {
        let p = lay(format!("CARTESIAN_POINT('',({:?},{:?},{:?}))", p[0], p[1], p[2]));
        ends.push(lay(format!("VERTEX_POINT('',#{p})")));
    }
    ends.push(v);
    let edges: Vec<u32> = ends.windows(2).map(|w| lay(format!("EDGE_CURVE('',#{},#{},#{curve},{sense})", w[0], w[1]))).collect();
    // each use of it, and the loop that lists the use
    let uses: Vec<(u32, String)> = text.split(';').filter(|s| s.contains("ORIENTED_EDGE") && ids(s).last() == Some(&edge))
        .map(|s| (ids(s)[0], s.to_string())).collect();
    for (id, s) in uses {
        let along = s.contains(".T.");
        let mut new: Vec<u32> = edges.iter().map(|e| lay(format!("ORIENTED_EDGE('',*,*,#{e},{})", if along { ".T." } else { ".F." }))).collect();
        if !along { new.reverse(); }
        let list = new.iter().map(|x| format!("#{x}")).collect::<Vec<_>>().join(",");
        let looped = text.split(';').find(|s| s.contains("EDGE_LOOP") && ids(s)[1..].contains(&id)).unwrap();
        let (head, members) = looped.split_once("EDGE_LOOP").unwrap();
        let members = members.split_inclusive([',', '(', ')']).map(|m| if m.trim_end_matches([',', ')']).trim() == format!("#{id}") {
            m.replacen(&format!("#{id}"), &list, 1) } else { m.to_string() }).collect::<String>();
        text = text.replacen(looped, &format!("{head}EDGE_LOOP{members}"), 1);
    }
    let data = text.find("DATA;").unwrap();
    let end = data + text[data..].find("ENDSEC").unwrap();
    text.insert_str(end, &laid);
    (text, edges)
}

/// `text` with the sense of its edge `edge` turned.
fn turned(text: &str, edge: u32) -> String {
    let r = entity(text, edge);
    let new = if text[r.clone()].contains(".T.") { text[r.clone()].replace(".T.", ".F.") } else { text[r.clone()].replace(".F.", ".T.") };
    let mut out = text.to_string();
    out.replace_range(r, &new);
    out
}

/// Every closed edge of each solid parted in three: the solid it was; and with any one of the
/// three turned, refused. Those read before were the ball for its half (its volume doubled), the
/// whole cone for a frustum, and nothing at all for a torus.
#[test]
fn a_ring_run_out_and_back_is_refused() {
    let tilted = [0.2, -0.3, 1.];
    let ball = sphere([0.; 3], [0.3, 0.2, 1.], 5.).unwrap();
    let above = prism(&square([0.; 3], Z, 10.), 0., 10.).unwrap();
    let (mut turns, mut named, mut crossed) = (0, 0, 0);
    for (name, b) in [("cylinder", cone([0.; 3], tilted, 1.2, 1.2, 3.).unwrap()), ("frustum", cone([0.; 3], tilted, 1.5, 0.6, 2.).unwrap()),
        ("half a ball", combined(&ball, &above, Op::Common, 0.).unwrap()), ("torus", torus([0.; 3], tilted, 3., 1.).unwrap())] {
        let text = write(&b, name, 1e-7, Fit::Exact).unwrap();
        let given = &read(&text).unwrap()[0];
        for (e, &id) in given.brep.edges().iter().zip(&given.edges) {
            if id == 0 || e.v[0] != e.v[1] || !matches!(e.curve, EdgeCurve::Curve(_)) { continue }
            let at = |s: f64| e.point(e.t[0] + (e.t[1] - e.t[0]) * s, given.brep.vertices());
            let (text, edges) = parted(&text, id, &[at(0.3), at(0.55)]);
            let v = measured(&text).unwrap_or_else(|r| panic!("{name}, #{id} parted: {r}"));
            assert!((v - volume(&b)).abs() <= 1e-9 * v, "{name}, #{id} parted: {v}");
            for (k, &x) in edges.iter().enumerate() {
                turns += 1;
                match measured(&turned(&text, x)) {
                    Ok(v) => panic!("{name}, #{id}'s part {k} turned: read, volume {v}, of the solid's {}", volume(&b)),
                    Err(r) => {
                        named += r.to_string().contains("runs out and back over its own edges") as usize;
                        crossed += r.to_string().contains("cross near") as usize;
                    }
                }
            }
        }
    }
    // (one of the frustum's, turned, runs round the rest of its circle and across the wall's seam, and
    // is refused as two edges that cross; the rest as a face that winds round its surface with
    // nothing to close it)
    assert_eq!((turns, named, crossed), (21, 11, 1), "turned, and refused as a ring run out and back, or as edges that cross");
}

/// **A slit is no such ring**: a plate through which a slot is cut a millionth of a millimetre
/// wide, between two arcs from corner to corner, is read: its two sides stand apart.
#[test]
fn a_slit_a_millionth_wide_is_read() {
    // two arcs on the chord from (-2, 0) to (2, 0), their middles `w` apart
    let w = 1e-6;
    let arc = |sagitta: f64| {
        let r = (4. + sagitta * sagitta) / (2. * sagitta);
        let half = (2. / r).asin();
        ProfileEdge::Arc { frame: Frame::new([0., sagitta - r, 0.], Z, [0., 1., 0.]), r, span: Some([-half, half]) }
    };
    let c = [[-10., -10., 0.], [10., -10., 0.], [10., 10., 0.], [-10., 10., 0.]];
    let outer = (0..4).map(|k| ProfileEdge::Line { a: c[k], b: c[(k + 1) % 4] }).collect();
    let plate: Brep = prism(&Profile { names: vec![], origin: [0.; 3], normal: Z, loops: vec![outer, vec![arc(1.), arc(1. + w)]] }, 0., 4.).unwrap();
    assert_eq!(plate.faces().len(), 8);
    sound(&plate, &Context { entity: 1, length: 1., angle: 1., uncertainty: Some(1e-7) }).unwrap_or_else(|u| panic!("{u:?}"));
}

/// **A slit of no width between two lines is read**: a box one of whose faces has a hole out along a
/// line and back along another on it, a face of no area between them. Neither line can run any other
/// way between its corners, so no edge is turned, and the box is the box (OCCT's shelled till its
/// walls meet is so, brep-bench's `box-walls-meeting`).
#[test]
fn a_slit_of_no_width_between_open_curves_is_read() {
    let mut e = Ents::new();
    let at = |k: usize| -> V { [if k & 1 > 0 { 10. } else { 0. }, if k & 2 > 0 { 8. } else { 0. }, if k & 4 > 0 { 6. } else { 0. }] };
    let v: Vec<u32> = (0..8).map(|k| e.vertex(at(k))).collect();
    let mut edges = std::collections::BTreeMap::new();
    for a in 0..8usize {
        for d in [1, 2, 4] {
            if a & d > 0 { continue }
            let l = e.line(at(a), [(d == 1) as u8 as f64, (d == 2) as u8 as f64, (d == 4) as u8 as f64], 1.);
            edges.insert((a, a | d), e.edge(v[a], v[a | d], l, true));
        }
    }
    let round = |c: [usize; 4]| -> Vec<(u32, bool)> { (0..4).map(|k| { let (a, b) = (c[k], c[(k + 1) % 4]); (edges[&(a.min(b), a.max(b))], a < b) }).collect() };
    let mut faces = Vec::new();
    for (c, z, x) in [([0, 2, 3, 1], [0., 0., -1.], [1., 0., 0.]), ([0, 1, 5, 4], [0., -1., 0.], [1., 0., 0.]), ([1, 3, 7, 5], [1., 0., 0.], [0., 1., 0.]),
        ([3, 2, 6, 7], [0., 1., 0.], [1., 0., 0.]), ([2, 0, 4, 6], [-1., 0., 0.], [0., 1., 0.])] {
        let s = e.plane(at(c[0]), z, x);
        faces.push(e.outer_face(&round(c), s, true));
    }
    let (p, q) = (e.vertex([4., 4., 6.]), e.vertex([6., 4., 6.]));
    let mut line = || { let l = e.line([4., 4., 6.], [1., 0., 0.], 1.); e.edge(p, q, l, true) };
    let (out, back) = (line(), line());
    let mut bound = |uses: &[(u32, bool)], kind: &str| {
        let uses: Vec<String> = uses.iter().map(|&(x, along)| format!("#{}", e.add(format!("ORIENTED_EDGE('',*,*,#{x},{})", if along { ".T." } else { ".F." })))).collect();
        let l = e.add(format!("EDGE_LOOP('',({}))", uses.join(",")));
        e.add(format!("{kind}('',#{l},.T.)"))
    };
    let (rim, slit) = (bound(&round([4, 5, 7, 6]), "FACE_OUTER_BOUND"), bound(&[(out, true), (back, false)], "FACE_BOUND"));
    let top = e.plane([0., 0., 6.], [0., 0., 1.], [1., 0., 0.]);
    faces.push(e.add(format!("ADVANCED_FACE('',(#{rim},#{slit}),#{top},.T.)")));
    let between = e.plane([4., 4., 6.], [0., 1., 0.], [1., 0., 0.]);
    faces.push(e.outer_face(&[(back, true), (out, false)], between, true));
    let v = measured(&e.file(&faces)).unwrap_or_else(|r| panic!("{r}"));
    assert!((v - 480.).abs() <= 1e-9, "read {v}");
}
