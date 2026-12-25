//! **What differs between two models** (`gcs_core::differ`, #1056): bodies paired by name first
//! and place second, one the same as another where they are one set of points.  Held by the
//! property: a file made from another by known motions, removals and renamings is said to differ by
//! those and nothing else, whichever way its product structure or its faces are written.

use gcs_core::brep::build::{disc, prism, square, torus};
use gcs_core::brep::boolean::{combined, Op};
use gcs_core::brep::geom::{Frame, Rigid};
use gcs_core::brep::step::{write_assembly, Assembly, Fit, Product, Usage};
use gcs_core::brep::step_read::Assembly as Read;
use gcs_core::brep::topo::Brep;
use gcs_core::differ::{compared, read, text, Difference};

type V = [f64; 3];
const UP: V = [0., 0., 1.];

/// A block with an off-centre hole: no turn but none is its own.
fn block(hole: f64) -> Brep {
    let b = prism(&square([0.; 3], UP, 10.), 0., 6.).unwrap();
    combined(&b, &prism(&disc([4., 2., 0.], UP, hole), -1., 7.).unwrap(), Op::Cut, 1e-7).unwrap()
}

fn placed(m: &Rigid) -> Frame { Frame { o: m.point([0.; 3]), x: m.vector([1., 0., 0.]), y: m.vector([0., 1., 0.]), z: m.vector(UP) } }
fn slid(t: V) -> Rigid { Rigid { t, ..Rigid::identity() } }

/// The bodies under one root, each its name, its part and the motion standing it; a part none of
/// them is, left out.
fn stood(parts: Vec<(&str, Brep)>, bodies: &[(&str, usize, Rigid)]) -> Read {
    let mut products = vec![Product { name: "all".into(), solid: None, colour: None, marks: Vec::new() }];
    let mut at = vec![0; parts.len()];
    for (k, (n, b)) in parts.into_iter().enumerate().filter(|(k, _)| bodies.iter().any(|b| b.1 == *k)) {
        at[k] = products.len();
        products.push(Product { name: n.into(), solid: Some(b), colour: None, marks: Vec::new() });
    }
    let uses = bodies.iter().map(|(n, k, m)| Usage { parent: 0, child: at[*k], name: (*n).into(), placement: placed(m) }).collect();
    read(&write_assembly(&Assembly { products, uses }, "all", 1e-7, Fit::Exact).unwrap()).unwrap()
}

/// The same bodies with nothing shared: each a part of its own, drawn where it stands.
fn flat(parts: &[Brep], bodies: &[(&str, usize, Rigid)]) -> Read {
    let own = bodies.iter().map(|(n, k, m)| (*n, parts[*k].moved(m))).collect();
    let here: Vec<_> = bodies.iter().enumerate().map(|(k, b)| (b.0, k, Rigid::identity())).collect();
    stood(own, &here)
}

fn names(d: &Difference) -> [Vec<String>; 5] {
    [d.moved.iter().map(|m| m.0.was.name.clone()).collect(), d.reshaped.iter().map(|p| p.was.name.clone()).collect(),
     d.renamed.iter().map(|p| format!("{} {}", p.was.name, p.is.name)).collect(),
     d.missing.iter().map(|b| b.name.clone()).collect(), d.extra.iter().map(|b| b.name.clone()).collect()]
}

#[test]
fn each_way_a_body_can_differ_is_said_and_nothing_else() {
    let turn = Rigid::turn([0.; 3], [0.6, 0., 0.8], 0.5);
    let old = [("still", 0, slid([0., 0., 50.])), ("shifted", 0, turn), ("spun", 0, slid([60., 0., 0.])),
               ("bored", 0, slid([90., 0., 0.])), ("called", 1, slid([0., 90., 0.])), ("gone", 1, slid([0., 60., 0.]))];
    let new = [("still", 0, slid([0., 0., 50.])), ("shifted", 0, turn.then(&slid([1., 2., -3.]))),
               ("spun", 0, Rigid::turn([0.; 3], UP, 0.25).then(&slid([60., 0., 0.]))), ("bored", 2, slid([90., 0., 0.])),
               ("named", 1, slid([0., 90., 0.])), ("come", 1, slid([0., -60., 0.]))];
    let pin = || prism(&disc([0.; 3], UP, 3.), 0., 20.).unwrap();
    let parts = || vec![("block", block(1.5)), ("pin", pin()), ("wider", block(2.))];
    let solids = || [block(1.5), pin(), block(2.)];
    // an assembly against an assembly, and against one with nothing shared, either way about
    let (a, b) = (stood(parts(), &old), stood(parts(), &new));
    let (fa, fb) = (flat(&solids(), &old), flat(&solids(), &new));
    for (a, b) in [(&a, &b), (&a, &fb), (&fa, &b), (&fa, &fb)] {
        let d = compared(a, b);
        assert_eq!(d.same, 1);
        let [mut moved, reshaped, renamed, missing, extra] = names(&d);
        moved.sort();
        assert_eq!((moved, reshaped, renamed, missing, extra),
            (vec!["shifted".to_string(), "spun".into()], vec!["bored".to_string()], vec!["called named".to_string()],
             vec!["gone".to_string()], vec!["come".to_string()]));
        for (p, angle) in &d.moved {
            if p.was.name == "shifted" {
                let by: V = std::array::from_fn(|k| p.is.at[k] - p.was.at[k]);
                assert!((0..3).all(|k| (by[k] - [1., 2., -3.][k]).abs() < 1e-6), "{by:?}");
                assert!(*angle < 1e-6, "{angle}");
            } else {
                assert!((angle - 0.25f64.to_degrees()).abs() < 1e-4, "{angle}");
            }
        }
        let lines = text(&d, a, b);
        assert_eq!(lines[0], "bodies: 1 the same, 2 moved, 1 reshaped, 1 renamed, 1 missing, 1 extra (mm)");
        assert_eq!(lines.len(), 7, "{lines:?}");
        assert!(lines.contains(&"  moved shifted: by (1, 2, -3)".to_string()), "{lines:?}");
    }
    let d = compared(&a, &fa);
    assert!(d.none() && d.same == 6, "{:?}", text(&d, &a, &fa));
    assert_eq!(text(&d, &a, &fa), ["no difference: 6 bodies the same"]);
}

#[test]
fn a_body_that_is_its_own_image_is_not_said_to_be_turned() {
    let ring = torus([0.; 3], UP, 10., 2.).unwrap();
    let parts = || vec![("pin", prism(&disc([0.; 3], UP, 3.), 0., 20.).unwrap()), ("ring", ring.clone())];
    let about = Rigid::turn([0.; 3], UP, 1.);
    let old = stood(parts(), &[("pin", 0, Rigid::identity()), ("ring", 1, slid([40., 0., 0.]))]);
    // each turned about its own axis: the same bodies
    let d = compared(&old, &stood(parts(), &[("pin", 0, about), ("ring", 1, about.then(&slid([40., 0., 0.])))]));
    assert!(d.none(), "{:?}", names(&d));
    // turned so and slid: moved, and not turned; tipped: turned by the tip alone
    let tip = Rigid::turn([0.; 3], [1., 0., 0.], 0.3);
    let d = compared(&old, &stood(parts(), &[("pin", 0, about.then(&slid([0., 0., 5.]))),
                                             ("ring", 1, about.then(&tip).then(&slid([40., 0., 0.])))]));
    assert_eq!(names(&d)[0], ["pin", "ring"]);
    assert!(d.moved[0].1 < 1e-6, "{}", d.moved[0].1);
    assert!((d.moved[1].1 - 0.3f64.to_degrees()).abs() < 1e-4, "{}", d.moved[1].1);
    let d = compared(&old, &stood(parts(), &[("pin", 0, about.then(&tip)), ("ring", 1, slid([40., 0., 0.]))]));
    assert_eq!((d.same, d.moved.len()), (1, 1));
    assert!((d.moved[0].1 - 0.3f64.to_degrees()).abs() < 1e-4, "{}", d.moved[0].1);
}

#[test]
fn a_reflection_is_another_shape() {
    // a block bored off both its middle planes, and slanted off its third by a corner cut away
    let hand = |s: f64| {
        let b = combined(&prism(&square([0.; 3], UP, 10.), 0., 6.).unwrap(),
                         &prism(&disc([4. * s, 2., 0.], UP, 1.5), -1., 7.).unwrap(), Op::Cut, 1e-7).unwrap();
        combined(&b, &prism(&disc([-3. * s, -5., 0.], UP, 1.), 3., 7.).unwrap(), Op::Cut, 1e-7).unwrap()
    };
    let one = |b: Brep| stood(vec![("half", b)], &[("half", 0, Rigid::identity())]);
    let d = compared(&one(hand(1.)), &one(hand(-1.)));
    assert_eq!((d.moved.len(), d.reshaped.len()), (0, 1));
}

#[test]
fn a_row_moved_one_pitch_is_moved_under_its_names() {
    let row = |from: f64, names: &str| -> Read {
        let names: Vec<String> = (0..8).map(|k| format!("{names}[{k}]")).collect();
        let bodies: Vec<_> = names.iter().enumerate().map(|(k, n)| (n.as_str(), 0, slid([from + 30. * k as f64, 0., 0.]))).collect();
        stood(vec![("block", block(1.5))], &bodies)
    };
    let d = compared(&row(0., "brick"), &row(30., "brick"));
    assert_eq!((d.same, d.moved.len(), d.renamed.len(), d.missing.len(), d.extra.len()), (0, 8, 0, 0, 0));
    let d = compared(&row(0., "brick"), &row(0., "course"));
    assert_eq!((d.same, d.renamed.len()), (0, 8));
}
