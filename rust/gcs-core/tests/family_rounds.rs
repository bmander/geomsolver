//! **Rounds on a face family's walls** (`std.rounds`): a wall of `solid({ p | some v: p in f at
//! v })` is named as its station's edge is, under the face's scope (`part.hull.a` for the wall
//! the edge `a` of `f` sweeps), so `round` reaches it as it reaches any face; and the round is the
//! kernel's, the ball rolled on the wall's own exact net (`fit::on_nets`).
//!
//! The fixture is a small boat lofted as Benchy's hull is: four waterlines, each its port and
//! starboard sides as cubics from the transom's corners to the stem, the sides the sheets over
//! them (`spline(w0.c, …)`, Solvent 0.235), the section at `v` the two isocurves and the transom
//! between them.  The gate is the kernel itself: the part rounded at the stem is the unrounded
//! hull's exact B-rep given to `brep::rounded` at that edge.

use crate::common::{at_path, parse, solid_named, solved};
use gcs_core::program::elaborate;
use gcs_core::solid::ApproximationPolicy::Report;

pub const BOAT: &str = "unit mm
use std
use std.rounds (round)

param v: Scalar over (0, 1)

component Water(z: Length, a: Length, b: Length) \
    gives (k0: point, k1: point, k2: point, k3: point, m0: point, m1: point, m2: point, c: spline, s: spline) {
  n := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
  n.u parallel(sense: same) std.x
  n.v parallel(sense: same) std.y
  fix(origin == (0mm, 0mm, z)) n
  in n {
    k0 := point
    k1 := point
    k2 := point
    k3 := point
    m0 := point
    m1 := point
    m2 := point
    fix((0mm, a)) k0
    fix((b / 3, a)) k1
    fix((2 * b / 3, a)) k2
    fix((b, 0mm)) k3
    fix((0mm, -a)) m0
    fix((b / 3, -a)) m1
    fix((2 * b / 3, -a)) m2
    c := spline(k0, k1, k2, k3)
    s := spline(m0, m1, m2, k3)
  }
}
w0 := Water(z: 0mm, a: 5mm, b: 20mm)
w1 := Water(z: 7mm, a: 8mm, b: 24mm)
w2 := Water(z: 14mm, a: 7mm, b: 28mm)
w3 := Water(z: 20mm, a: 6mm, b: 30mm)

port := spline(w0.c, w1.c, w2.c, w3.c)
starboard := spline(w0.s, w1.s, w2.s, w3.s)
lv := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
lv.u parallel(sense: same) std.x
lv.v parallel(sense: same) std.y
lv.origin in(t == v) port.r0
in lv {
  a := port at v
  b := starboard at v
  transom := line(b.k0, a.k0)
  f := face(a, b, transom)
}
hull := solid({ p | some v: p in f at v })
part := solid(hull)
part.hull.a round(r: 2mm) part.hull.b
";

/// **A family's walls are rounded as the kernel rounds them**: the walls answer to their station
/// edges' names (no W116, no W120), and the part — the stem, where the sides meet, rounded to 2 —
/// is the hull's exact B-rep rounded by `brep::rounded` at the edge between those walls, to a part
/// in 10⁹.
#[test]
fn a_familys_walls_are_rounded_by_their_edges_names() {
    let (prog, errs) = parse(BOAT);
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    let said: Vec<String> = e.diags.iter().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect();
    assert!(e.ok(), "{said:?}");
    assert!(!said.iter().any(|d| d.starts_with("W116") || d.starts_with("W120")), "{said:?}");
    let sk = solved(&e);
    let at = |name: &str| e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i();
    let faces: Vec<String> = sk.evaluated_solid(at("hull"), Report).unwrap()
        .surviving_faces().iter().map(|f| f.to_string()).collect();
    for w in ["hull.a", "hull.b", "hull.transom"] {
        assert!(faces.iter().any(|f| f == w), "no wall `{w}` in {faces:?}");
    }
    let hull = sk.exact_solid(at("hull")).unwrap();
    let part = sk.exact_solid(at("part")).unwrap();
    part.brep.check(1e-9 * part.brep.size()).unwrap();
    let b = &hull.brep;
    let named = |f: usize| b.faces()[f].name.face.clone();
    let between = |x: &str, y: &str| -> usize {
        let both: Vec<usize> = (0..b.edges().len()).filter(|&ed| {
            let mut by: Vec<String> = b.uses()[ed].iter().map(|u| named(u.face.index())).collect();
            by.sort();
            let mut want = vec![x.to_string(), y.to_string()];
            want.sort();
            by == want
        }).collect();
        assert_eq!(both.len(), 1, "the edges between `{x}` and `{y}`: {both:?}");
        both[0]
    };
    let edges = [between("a", "b")];
    let tol = gcs_core::brep::geom::tolerance(b.size());
    let want = gcs_core::brep::props::volume(&gcs_core::brep::rounded(b, &edges, 2. * hull.mm, tol).unwrap());
    let got = gcs_core::brep::props::volume(&part.brep);
    assert!(got < gcs_core::brep::props::volume(b) - hull.mm.powi(3), "the rounds take something: {got}");
    assert!((got - want).abs() <= 1e-9 * want, "the part {got} against the hull rounded by the kernel {want}");
}

/// **A drawing's over part is read a block at a time** (`graph::over_blocks`): the boat's
/// waterlines say each plane's frame more than once, so the drawing's order has an over part, and
/// every station of a march along `v` reads its rank (`follow::Jacobian`).  Its columns in the
/// blocks of its matched rows' own order, each redundant row in the block of the last columns it
/// reads, it is block lower-triangular, covered once, each block as many rows as columns or more
/// and of full column rank where the boat stands (the matched rows alone may not be: a Benchy's
/// had a block of 63 short of rank, which the rows restating it filled), and none of half the
/// part — so read
/// without the dense factor of the whole part, which every station of a Benchy's march once paid
/// (2050 rows by 1884: 0.7 s a station, a minute a march; its widest block 75 columns).
#[test]
fn a_drawings_over_part_is_read_a_block_at_a_time() {
    let sk = solved(&elaborate(&parse(BOAT).0));
    let mut sys = gcs_core::system::System::new(&sk);
    let order = sys.block_order();
    let (rows, cols) = (&order.over_rows, &order.over_cols);
    assert!(cols.len() > 100 && rows.len() > cols.len(), "an over part of {} rows by {}", rows.len(), cols.len());
    let z = sys.z0(&sk);
    let j = sys.conditioned_sparse(&z);
    let tol = gcs_core::linalg::Tol::Abs(gcs_core::system::RANK_TOL);
    // each over row and column in exactly one block
    let mut block_of = std::collections::BTreeMap::new();
    let mut seen = std::collections::BTreeSet::new();
    for (k, (rs, cs)) in order.over_order.iter().enumerate() {
        for &c in cs {
            assert!(block_of.insert(c, k).is_none(), "column {c} in two blocks");
        }
        for &r in rs {
            assert!(seen.insert(r), "row {r} in two blocks");
        }
        assert!(rs.len() >= cs.len(), "block {k}: {} rows by {}", rs.len(), cs.len());
        assert!(2 * cs.len() < cols.len(), "block {k} of {} columns of {}: the part is not cut", cs.len(), cols.len());
        assert_eq!(gcs_core::linalg::rrqr_with(&j.dense(rs, cs), tol).0, cs.len(), "block {k} short of rank");
    }
    assert_eq!(seen, rows.iter().copied().collect());
    assert_eq!(block_of.keys().copied().collect::<Vec<_>>(), *cols);
    // a block's rows read earlier blocks' columns and its own, never a later block's
    for (k, (rs, _)) in order.over_order.iter().enumerate() {
        for &r in rs {
            for (c, _) in j.row(r) {
                if let Some(&b) = block_of.get(&c) {
                    assert!(b <= k, "block {k} reads block {b}'s column {c}");
                }
            }
        }
    }
}

/// **A family is stepped against what its stepping reads** (`Caches::stepping`): its stations'
/// parts of the drawing, not every number of it — so a drawing moved where the stations do not
/// reach steps it again nowhere, and one moved where they do steps it again.  Keyed on every
/// number of the drawing, an elaboration's next pass, which draws the document again with more
/// of its blocks run over faces, stepped Benchy's hull again at each.  And one stepped before the
/// drawing was solved is the one solved: every station goes on from the one at home, solved.
#[test]
fn a_family_is_stepped_again_only_where_its_stations_move() {
    let doc = format!("{BOAT}spare := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1)))
in spare {{
  q := point
}}
");
    let (prog, errs) = parse(&doc);
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.diags.iter().map(|d| &d.message).collect::<Vec<_>>());
    let sk = solved(&e);
    let hull = solid_named(&e, "hull");
    sk.exact_solid(hull).expect("the hull is built");
    let first = sk.caches.stepping.of(hull);
    assert_eq!(first.len(), 1, "stepped once");
    // a point no station reaches, moved: every number of the drawing is not what it was, and the
    // family is the one stepped
    let q = at_path(&e, "q");
    let mut moved = sk.clone();
    for p in moved.own_params(q) {
        moved.params[p as usize].value += 3.0;
    }
    assert!(gcs_core::solid::reads(&moved, hull, 0.0) != gcs_core::solid::reads(&sk, hull, 0.0));
    moved.exact_solid(hull).expect("the hull is built");
    let again = moved.caches.stepping.of(hull);
    assert!(again.len() == 1 && std::rc::Rc::ptr_eq(&again[0], &first[0]), "stepped again");
    // the same family at another index, where a pass that draws more solids before it puts it: the
    // one stepped, whatever its number
    let mut other = sk.clone();
    let there = other.solids.len();
    other.solids.push(other.solids[hull].clone());
    other.exact_solid(there).expect("the hull is built");
    let again = other.caches.stepping.of(there);
    assert!(again.len() == 1 && std::rc::Rc::ptr_eq(&again[0], &first[0]), "stepped again at another index");
    // the station drawn a hair and more off where it solves, as it is before the drawing is solved:
    // it stands, solved at home, where this one does
    let mut seeds = sk.clone();
    let gcs_core::model::SolidDef::Family { station, .. } = seeds.solids[hull].def.clone() else { panic!("a family") };
    for e in station {
        for p in seeds.own_params(e) {
            if !seeds.params[p as usize].fixed {
                seeds.params[p as usize].value += 0.01;
            }
        }
    }
    assert!(gcs_core::solid::reads(&seeds, hull, 0.0) != gcs_core::solid::reads(&sk, hull, 0.0));
    seeds.exact_solid(hull).expect("the hull is built");
    let again = seeds.caches.stepping.of(hull);
    assert!(again.iter().all(|s| std::rc::Rc::ptr_eq(s, &first[0])), "stepped again from its seeds");
    // a waterline's corner moved: the stations move, and the family is stepped again
    let k1 = at_path(&e, "w1.k1");
    let mut moved = sk.clone();
    for p in moved.own_params(k1) {
        moved.params[p as usize].value += 0.5;
    }
    moved.exact_solid(hull).expect("the hull is built");
    let again = moved.caches.stepping.of(hull);
    assert!(again.len() == 1 && !std::rc::Rc::ptr_eq(&again[0], &first[0]), "not stepped again");
}
