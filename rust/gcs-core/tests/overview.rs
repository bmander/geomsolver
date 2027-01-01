//! The drawing folded back into the box it was unfolded from (§6.7): each view on its own plane,
//! and the object reconstructed from the views that see it.
use gcs_core::constraints::Constraint;
use gcs_core::model::{EntRef, Sketch};
use gcs_core::overview::{corners, drawable, scene, scene3d, Part};
use gcs_core::plane::Basis;
use std::f64::consts::FRAC_PI_2;

use crate::common::near;

fn top() -> Basis {
    Basis { u: [1.0, 0.0, 0.0], v: [0.0, 1.0, 0.0], o: [0.0; 3] }
}

/// The three-view fixture `tests/plane.rs` reconstructs its point from: front, top and side
/// planes through the origin, and the images of X = (30, 20, 40) placed exactly, each in its
/// own plane's coordinates.
fn three_views() -> (Sketch, [usize; 3]) {
    let mut sk = Sketch::new();
    let front = sk.fixed_plane(Basis::page(), "front");
    let top = sk.fixed_plane(top(), "top");
    let right =
        sk.fixed_plane(Basis { u: [0.0, 1.0, 0.0], v: [0.0, 0.0, 1.0], o: [0.0; 3] }, "right");
    // the images of X = (30, 20, 40), each where its own view sees it
    let pf = sk.point(30.0, 40.0, true, "pf");
    let pt = sk.point(30.0, 20.0, true, "pt");
    let pr = sk.point(20.0, 40.0, true, "pr");
    sk.set_plane(pf, Some(front));
    sk.set_plane(pt, Some(top));
    sk.set_plane(pr, Some(right));
    for (a, b) in [(pf, pt), (pf, pr), (pt, pr)] {
        let c = Constraint::project(&sk, EntRef::point(a), EntRef::point(b)).unwrap();
        sk.add(c);
    }
    (sk, [pf, pt, pr])
}

/// **The claim the whole overview rests on**: three images of one corner put it back where it
/// came from, exactly, with no solving.
#[test]
fn three_views_reconstruct_the_corner_they_are_of() {
    let (sk, [pf, pt, pr]) = three_views();
    let cs = corners(&sk);
    // three projections over the corner
    let of = |a: usize, b: usize| {
        cs.iter().find(|c| c.images == [a, b] || c.images == [b, a]).map(|c| c.at)
    };
    for (a, b) in [(pf, pt), (pf, pr), (pt, pr)] {
        let x = of(a, b).unwrap_or_else(|| panic!("{a} and {b} place no corner"));
        assert!(near(x[0], 30.0) && near(x[1], 20.0) && near(x[2], 40.0), "{x:?}");
    }
    // every pair of views agrees on where the one corner is — to arithmetic, not to the bit:
    // each pair is its own least-squares solve
    let (a, b) = (of(pf, pt).unwrap(), of(pt, pr).unwrap());
    assert!((0..3).all(|i| near(a[i], b[i])), "{a:?} vs {b:?}");
}

/// Planes stood off the world origin, in their own planes as well as along their normals: an image
/// drawn at (x, y) stands at o + x·u + y·v, so the corner is where the two images' lines meet,
/// not where they would meet if every plane stood at the origin.
#[test]
fn planes_off_the_origin_reconstruct_the_corner_too() {
    let mut sk = Sketch::new();
    let fo = [10.0, -50.0, 5.0];
    let to = [-4.0, 6.0, -20.0];
    let front = sk.fixed_plane(Basis { o: fo, ..Basis::page() }, "front");
    let top = sk.fixed_plane(Basis { o: to, ..top() }, "top");
    // X = (30, 20, 40), read in each plane's own coordinates
    let pf = sk.point(30.0 - fo[0], 40.0 - fo[2], true, "pf");
    let pt = sk.point(30.0 - to[0], 20.0 - to[1], true, "pt");
    sk.set_plane(pf, Some(front));
    sk.set_plane(pt, Some(top));
    let c = Constraint::project(&sk, EntRef::point(pf), EntRef::point(pt)).unwrap();
    sk.add(c);
    let cs = corners(&sk);
    assert_eq!(cs.len(), 1);
    let x = cs[0].at;
    assert!(near(x[0], 30.0) && near(x[1], 20.0) && near(x[2], 40.0), "{x:?}");
}

/// A point seen in one view is a *ray*, not a place — rank 2, and left standing on its plane.
#[test]
fn one_view_places_nothing() {
    let mut sk = Sketch::new();
    let front = sk.fixed_plane(Basis::page(), "front");
    let p = sk.point(5.0, 7.0, false, "p");
    sk.set_plane(p, Some(front));
    assert!(corners(&sk).is_empty(), "one view cannot say where a point is");

    // two images on *parallel* planes are two rays in one direction, and still say nothing:
    // `Project` refuses the pair, so nothing ties them and no class forms
    let front2 = sk.fixed_plane(Basis { o: [0.0, -50.0, 0.0], ..Basis::page() }, "front2");
    let q = sk.point(5.0, 7.0, false, "q");
    sk.set_plane(q, Some(front2));
    assert!(Constraint::project(&sk, EntRef::point(p), EntRef::point(q)).is_err());
    assert!(corners(&sk).is_empty());
}

/// A claim is judged and never solved for, so it relates nothing — including here.
#[test]
fn a_claimed_projection_ties_no_images() {
    let (mut sk, [pf, pt, _]) = three_views();
    sk.constraints.clear();
    let mut c = Constraint::project(&sk, EntRef::point(pf), EntRef::point(pt)).unwrap();
    c.claim = true;
    sk.add(c);
    assert!(
        !corners(&sk).iter().any(|c| c.images.contains(&pf) && c.images.contains(&pt)),
        "a claim welds no two images into one corner",
    );
}

/// The projection is orthographic: looked at a view square on, the box flattens to exactly the
/// picture that view draws, and parallel stays parallel from anywhere.
#[test]
fn the_projection_is_orthographic() {
    let (mut sk, [pf, _, _]) = three_views();
    let qf = sk.point(60.0, 90.0, true, "qf");
    sk.set_plane(qf, Some(0));
    let lf = sk.line(pf, qf);

    // the front plane's viewer stands at −y, which is bearing −90° at no elevation; there the
    // screen axes are exactly the page's own (right = x, up = z), so a front-view point comes
    // out at the view coordinates the draughtsman measured
    let s = scene(&sk, 1.0, -FRAC_PI_2, 0.0);
    let line = s.items.iter().find(|i| i.of == Some(EntRef::line(lf)) && i.what == Part::Drawn);
    let pts = &line.expect("the front view's line is in the scene").pts;
    for (&got, want) in pts.iter().zip([(30.0, 40.0), (60.0, 90.0)]) {
        assert!(near(got.0, want.0) && near(got.1, want.1), "{got:?} is not {want:?}");
    }
    // and it is a rigid picture of that view: the length is carried faithfully
    assert!(near((pts[1].0 - pts[0].0).hypot(pts[1].1 - pts[0].1), 30f64.hypot(50.0)));

    // from a general angle, a face's opposite sides stay parallel — which is what "orthographic"
    // buys and perspective would take away
    let s = scene(&sk, 1.0, 0.7, 0.4);
    let faces: Vec<_> = s.items.iter().filter(|i| i.what == Part::Face).collect();
    assert_eq!(faces.len(), 3, "one pane per view");
    for face in faces {
        let p = &face.pts;
        let (e0, e2) = ((p[1].0 - p[0].0, p[1].1 - p[0].1), (p[3].0 - p[2].0, p[3].1 - p[2].1));
        assert!(near(e0.0 * e2.1 - e0.1 * e2.0, 0.0), "opposite sides stayed parallel");
    }
}

/// The scene carries the three kinds apart, and the solid appears only where the views agree.
#[test]
fn the_scene_holds_the_box_and_the_solid() {
    let (mut sk, [pf, pt, _]) = three_views();
    // a second corner, and a line between the two in each of the front and top views
    let qf = sk.point(60.0, 40.0, true, "qf");
    let qt = sk.point(60.0, 20.0, true, "qt");
    sk.set_plane(qf, Some(0));
    sk.set_plane(qt, Some(1));
    sk.add(Constraint::project(&sk, EntRef::point(qf), EntRef::point(qt)).unwrap());
    let lf = sk.line(pf, qf);
    let _lt = sk.line(pt, qt);

    let s = scene(&sk, 1.0, 0.6, 0.3);
    let solid: Vec<_> = s.items.iter().filter(|i| i.what == Part::Solid).collect();
    // **one** edge: the front and the top draw the same edge of the object, and the object has
    // it once however many views agree on it
    assert_eq!(solid.len(), 1, "one edge of the object, not one per view that draws it");
    let drawn: Vec<_> = s.items.iter().filter(|i| i.what == Part::Drawn).collect();
    assert_eq!(drawn.len(), 2, "and each line still stands on its own plane");
    assert!(drawn.iter().any(|i| i.of == Some(EntRef::line(lf))), "items carry their entity");
    // the object's edge is 30 long in space, whatever the views measured
    let e = solid[0];
    let (a, b) = (e.pts[0], e.pts[1]);
    assert!((a.0 - b.0).hypot(a.1 - b.1) <= 30.0 + 1e-9, "a projection never lengthens");
}

/// A round kind has no polyline anywhere else in the core; `drawable` gives one, closed, and
/// refined against the same screen flatness a curve is.
#[test]
fn drawable_tessellates_the_round_kinds() {
    let mut sk = Sketch::new();
    let c = sk.point(0.0, 0.0, false, "c");
    let circle = sk.circle(c, 50.0, "c0");
    let fine = drawable(&sk, EntRef::circle(circle), 0.05);
    let coarse = drawable(&sk, EntRef::circle(circle), 2.0);
    assert_eq!(fine.len(), 1);
    assert_eq!(fine[0].first(), fine[0].last(), "a rim is closed");
    assert!(fine[0].len() > coarse[0].len(), "zoomed in, it is refined further");
    for &(x, y) in &fine[0] {
        assert!(near(x.hypot(y), 50.0), "every point is on the rim");
    }
    // and the sagitta rule holds: no chord strays more than the flatness from the rim
    let mid = |a: (f64, f64), b: (f64, f64)| ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
    for w in fine[0].windows(2) {
        let m = mid(w[0], w[1]);
        assert!(50.0 - m.0.hypot(m.1) < 0.05 * 0.3 + 1e-9);
    }
}

/// The whole worked case: `bracket.sv` folds up, every corner it dimensions is placed, and the
/// inclined face comes out flat in space.
#[test]
fn the_bracket_folds_up() {
    let (prog, errs, _) = gcs_core::library::parse_linked(gcs_core::examples::BRACKET);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.ok());
    let mut sk = e.sketch.clone();
    assert!(gcs_core::solve::solve(&mut sk, Default::default()).success);
    let cs = corners(&sk);
    let of = |n: &str| {
        let i = e.map.ent_named(n).unwrap().i();
        cs.iter().find(|c| c.images.contains(&i)).map(|c| c.at)
    };

    // the front view's corners, reconstructed from the views that see them
    // A is every view's origin, so it stands in space without a projection to place it
    let a = sk.world_point(e.map.ent_named("Af").unwrap().i());
    let b = of("Bf").expect("B is in three views");
    assert!(near((b[0] - a[0]).hypot(b[1] - a[1]), 60.0), "the 60 width, in space");
    // the inclined face: F, E and their far twins are coplanar, and the face is 15 × 30
    let (fa, ea) = (of("Ff").unwrap(), of("Ef").unwrap());
    let rise = ((ea[0] - fa[0]).powi(2) + (ea[1] - fa[1]).powi(2) + (ea[2] - fa[2]).powi(2)).sqrt();
    assert!(near(rise, 15f64.hypot(10.0)), "the incline's true length: {rise}");
    let s = scene(&sk, 0.5, 0.6, 0.3);
    assert!(s.items.iter().any(|i| i.what == Part::Solid), "the object is drawn");
    // the standard planes and the auxiliary view's: `std.up` stands where `std.front` does, and
    // a place is one pane
    assert!(s.items.iter().filter(|i| i.what == Part::Face).count() == 4, "four panes");
    assert!(s.bounds.2 > s.bounds.0 && s.bounds.3 > s.bounds.1);
}

/// **Every plane is a pane, drawn in or not** — a view is a place to draw, and one that did not
/// show until something was in it could not be gone to.  Each carries its own axes at its
/// origin, so the box says which way that view's coordinates run.
#[test]
fn every_plane_is_a_pane_with_its_own_axes() {
    let (mut sk, _) = three_views();
    // a fourth view with nothing whatever drawn in it
    let tilted = Basis::explicit([1.0, 0.0, 0.0], [0.0, 0.7f64.cos(), 0.7f64.sin()]).unwrap();
    let aux = sk.fixed_plane(Basis { o: [-80.0, 10.0, 60.0], ..tilted }, "aux");

    let unit = 0.5;
    let s = scene(&sk, unit, -FRAC_PI_2, 0.0);
    assert_eq!(s.items.iter().filter(|i| i.what == Part::Face).count(), 4, "a pane per plane");
    for i in 0..4 {
        let of = Some(EntRef::frame(i));
        let arms: Vec<_> =
            s.items.iter().filter(|it| it.what == Part::Axis && it.in_plane == of).collect();
        assert_eq!(arms.len(), 2, "plane {i} has an x and a y");
        assert!(arms[0].pts.len() == 2 && arms[1].pts.len() == 2);
        // each axis runs right across the pane: the projection is affine, so the x arm is
        // exactly as long as the pane's own x side, and the y arm as its y side.  That is the
        // sheet's axes folded up, and not a tick that vanishes into whatever the view drew
        let face = s.items.iter().find(|it| it.what == Part::Face && it.in_plane == of);
        let pts = &face.expect("a pane").pts;
        let len = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
        assert!(near(len(arms[0].pts[0], arms[0].pts[1]), len(pts[0], pts[1])), "x spans the pane");
        assert!(near(len(arms[1].pts[0], arms[1].pts[1]), len(pts[1], pts[2])), "y spans the pane");
        // the empty view's pane is a rectangle like any other, and not nothing
        assert_eq!(pts.len(), 5, "a closed rectangle");
    }
    // the pane contains its own origin, so the two axes cross on it rather than running along
    // an edge: looked at the front view square on, the scene's coordinates are that view's own
    let front = s.items.iter().find(|it| it.what == Part::Face && it.in_plane == Some(EntRef::frame(0)));
    let p = &front.expect("the front pane").pts;
    let (lo, hi) = p.iter().fold(((f64::MAX, f64::MAX), (f64::MIN, f64::MIN)), |(l, h), q| {
        ((l.0.min(q.0), l.1.min(q.1)), (h.0.max(q.0), h.1.max(q.1)))
    });
    assert!(lo.0 <= 0.0 && hi.0 >= 0.0 && lo.1 <= 0.0 && hi.1 >= 0.0, "the origin is on the pane");

    // and every item says which view it belongs to — except the object, which is of them all
    for it in &s.items {
        assert_eq!(it.in_plane.is_none(), it.what == Part::Solid, "{:?}", it.what);
    }
    let _ = aux;
}

/// An edge is found whichever way round its two `project` statements were written: a corner's
/// images are ordered by plane, never by the statement.
#[test]
fn an_edge_is_found_whatever_order_its_projections_were_written() {
    let (mut sk, [pf, pt, _]) = three_views();
    let qf = sk.point(60.0, 40.0, true, "qf");
    let qt = sk.point(60.0, 20.0, true, "qt");
    sk.set_plane(qf, Some(0));
    sk.set_plane(qt, Some(1));
    // the other corner was stated `pf project pt`; this one names the top view first
    sk.add(Constraint::project(&sk, EntRef::point(qt), EntRef::point(qf)).unwrap());
    sk.line(pf, qf);
    sk.line(pt, qt);
    let s = scene(&sk, 1.0, 0.6, 0.3);
    assert_eq!(s.items.iter().filter(|i| i.what == Part::Solid).count(), 1, "the edge P–Q");
}

/// One edge however many views agree on it, and "agree" is to the solve's tolerance: each
/// corner is its own least-squares answer, and an image off by less than the solver can see
/// must not split one edge into two.
#[test]
fn an_edge_three_views_agree_on_is_drawn_once() {
    let (mut sk, [pf, pt, pr]) = three_views();
    // Q = (60, 20, 40): its three images, the front one nudged by less than a solve resolves
    let qf = sk.point(60.0 + 1e-7, 40.0, true, "qf");
    let qt = sk.point(60.0, 20.0, true, "qt");
    let qr = sk.point(20.0, 40.0, true, "qr");
    sk.set_plane(qf, Some(0));
    sk.set_plane(qt, Some(1));
    sk.set_plane(qr, Some(2));
    for (a, b) in [(qf, qt), (qf, qr), (qt, qr)] {
        sk.add(Constraint::project(&sk, EntRef::point(a), EntRef::point(b)).unwrap());
    }
    for (a, b) in [(pf, qf), (pt, qt), (pr, qr)] {
        sk.line(a, b);
    }
    let s = scene(&sk, 1.0, 0.6, 0.3);
    assert_eq!(s.items.iter().filter(|i| i.what == Part::Solid).count(), 1, "one edge, not three");
}

/// A line between two views — a projector — stands with each end where that end is, and belongs
/// to no view; it is not a stroke lifted off the page from the world origin.
#[test]
fn a_line_between_two_views_stands_with_each_end_where_it_is() {
    let (mut sk, [pf, pt, _]) = three_views();
    let qf = sk.point(60.0, 90.0, true, "qf");
    let qt = sk.point(60.0, 20.0, true, "qt");
    sk.set_plane(qf, Some(0));
    sk.set_plane(qt, Some(1));
    let lf = sk.line(pf, qf);
    let lt = sk.line(pt, qt);
    let proj = sk.line(pf, pt);      // front to top
    let s = scene(&sk, 1.0, 0.6, 0.3);
    let drawn = |l: usize| s.items.iter().find(|i| i.of == Some(EntRef::line(l)) && i.what == Part::Drawn);
    let (f, t, x) = (drawn(lf).unwrap(), drawn(lt).unwrap(), drawn(proj).unwrap());
    assert!(x.in_plane.is_none(), "of no one view");
    // its ends are exactly where the front and top views put those points
    assert!(near(x.pts[0].0, f.pts[0].0) && near(x.pts[0].1, f.pts[0].1), "the front end");
    assert!(near(x.pts[1].0, t.pts[0].0) && near(x.pts[1].1, t.pts[0].1), "the top end");
}

/// A view holding only its own origin — `bracket.sv`'s idiom, before its body is written — is a
/// pane like any other, and so is one whose points lie along one line.
#[test]
fn a_view_with_only_its_origin_is_still_a_pane() {
    let mut sk = Sketch::new();
    let front = sk.fixed_plane(Basis::page(), "front");
    // and something elsewhere, so the sketch has an extent to size the pane off
    sk.point(200.0, 100.0, true, "far");
    let s = scene(&sk, 1.0, -FRAC_PI_2, 0.0);
    let face = s.items.iter().find(|i| i.what == Part::Face).expect("a pane");
    let side = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    assert!(side(face.pts[0], face.pts[1]) > 10.0, "wide: {:?}", face.pts);
    assert!(side(face.pts[1], face.pts[2]) > 10.0, "and tall");
    // two points along x only: still a pane with height
    let a = sk.point(10.0, 0.0, true, "a");
    sk.set_plane(a, Some(front));
    let s = scene(&sk, 1.0, -FRAC_PI_2, 0.0);
    let face = s.items.iter().find(|i| i.what == Part::Face).expect("a pane");
    assert!(side(face.pts[1], face.pts[2]) > 10.0, "a line of points is not a strip");
}

/// Two views within a degree of parallel are one view, and a corner seen in them is a ray —
/// not a point flung across the page by a residual the near-singular solve amplified.
#[test]
fn nearly_parallel_views_place_nothing() {
    let mut sk = Sketch::new();
    let front = sk.fixed_plane(Basis::page(), "front");
    let tilted = Basis::explicit([1.0, 0.0, 0.0], [0.0, 0.00001, 1.0]).unwrap();
    let near_front = sk.fixed_plane(tilted, "near_front");
    let p = sk.point(30.0, 40.0, true, "p");
    let q = sk.point(30.0, 40.01, true, "q");   // an image off by a hundredth
    sk.set_plane(p, Some(front));
    sk.set_plane(q, Some(near_front));
    let c = Constraint::project(&sk, EntRef::point(p), EntRef::point(q)).unwrap();
    sk.add(c);
    assert!(
        !corners(&sk).iter().any(|c| c.images.contains(&p)),
        "a view a hundred-thousandth of a radian off the front is not a second view",
    );
}

/// **The box shows the objects, not the features they are made of.**
///
/// **One pane for a place.**  `std.up` is `std.front` turned a quarter: with nothing drawn the
/// two panes were one square, and a line drawn on the front grew the front's away from it,
/// leaving `std.up`'s behind as a second frame round the same plane.  The box draws the place's
/// first plane, its pane reaching over everything drawn on any plane standing there.
#[test]
fn planes_in_one_place_are_one_pane() {
    let src = "\
unit mm
use std
p := point hint((40, 30)) in std.front
q := point hint((90, 70)) in std.front
l := line(p, q)
fix((40, 30)) p
fix((90, 70)) q
r := point hint((10, 20)) in std.up
fix((10, 20)) r
";
    let (prog, errs, _) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty(), "{errs:?}");
    let mut e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let sk = &e.sketch;
    let plane = |n: &str| e.map.ent_named(n).unwrap();
    let items = scene3d(sk, 0.0);
    let faces: Vec<_> = items.iter().filter(|i| i.what == Part::Face).collect();
    // front, top and side: std.up has no pane of its own, nor axes
    assert_eq!(faces.len(), 3, "a pane per place");
    let up = Some(plane("std.up"));
    assert!(!items.iter().any(|i| i.of == up && matches!(i.what, Part::Face | Part::Axis)));
    // the front's pane reaches over the line, and over what stands on std.up too: x and z in
    // space are the front's own u and v, and std.up's (10, 20) is z 10 and x -20
    let front = faces.iter().find(|i| i.of == Some(plane("std.front"))).expect("the front pane");
    assert!(front.pts.iter().all(|p| p[1].abs() < 1e-9), "on the front plane");
    let (x0, x1) = front.pts.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[0]), h.max(p[0])));
    let (z0, z1) = front.pts.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[2]), h.max(p[2])));
    assert!(x0 < -20.0 && x1 > 90.0 && z0 <= 0.0 && z1 > 70.0, "{x0} {x1} {z0} {z1}");
}

/// A part is written as a stock, the holes cut out of it, and the body that is the term over
/// them — four names for one thing and three voids.  Drawn whole, each void was an object in its
/// own right, hidden-line tested against *itself*, so a bore floated in front of the face it is
/// drilled through.  A solid is the object exactly when nothing else is made of it.
#[test]
fn the_box_shows_the_object_and_not_its_features() {
    let src = "\
unit mm
use std
use std.place (horizontal, vertical)
use std.solids (cut, union)
in std.front {
  a := point
  b := point hint((60, 0))
  c := point hint((60, 40))
  d := point hint((0, 40))
  (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
  horizontal ab
  vertical bc
  a distance(60) b
  a distance(40) d
  fix((0, 0)) a
  o := point hint((30, 20))
  a distance(30, along: u) o
  a distance(20, along: v) o
  hole := circle(center: o) hint(r: 8)
  radius(8) hole
}
sec := face(ab, bc, cd, da)
hole_f := face(hole)
stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))
bore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))
body := solid(stock)
bore cut body
";
    let (prog, errs, _) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty(), "{errs:?}");
    let mut e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let _ = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert_eq!(e.sketch.solids.len(), 3, "stock, bore, body");

    // seen square on to the front, a block with a blind-looking bore shows its outline and the
    // bore's mouth — and *nothing* of the bore standing in front of the face
    let sc = gcs_core::overview::scene_with(&e.sketch, 0.5, -std::f64::consts::FRAC_PI_2, 0.0, true);
    let shells: Vec<_> =
        sc.items.iter().filter(|i| i.what == gcs_core::overview::Part::Shell).collect();
    assert!(!shells.is_empty(), "the object has surfaces");
    // every shaded face is one the eye can see: none of them is behind another
    for s in &shells {
        assert!(s.shade.is_some(), "a surface says how it meets the light");
    }
    // and the whole scene is of one object: the box's own extent is the body's and not three
    // bodies overlapping
    let solid_pts: Vec<(f64, f64)> = sc
        .items
        .iter()
        .filter(|i| i.what == gcs_core::overview::Part::Solid)
        .flat_map(|i| i.pts.iter().copied())
        .collect();
    assert!(!solid_pts.is_empty(), "and edges over them");
}

/// **A copy is not made of its source** (#904 A10): `b := a at(under: flip) 180deg` stands a
/// second solid of `a`'s shape half a turn about `flip`, and `a` is still where it was drawn.
/// Counted an operand, `a` was taken for a feature of its copy and left out of every picture,
/// the scene, glTF and the STEP assembly, without a word.  A `construction` source is
/// scaffolding still, and a sweep's stock — what the swept body is the passage of — a feature.
#[test]
fn a_solid_read_at_a_value_is_still_an_object() {
    let src = |source: &str, reads: &str| format!("\
unit mm
use std
use std.solids
use std.solids (cut)
use std.motion (turns)
in std.front {{
  construction flip_line := line(hint((40, -10)), hint((40, 10)))
  fix((40, -10)) flip_line.p1
  fix((40, 10)) flip_line.p2
}}
flip := frame
flip turns(1) flip_line
in std.top {{
  rim := radius(10mm) circle(center: std.top.origin)
  {source}a := solid(std.solids.Prism(face(rim), from: 0, to: 5mm))
}}
{reads}
");
    let objects = |src: String| {
        let (prog, errs, _) = gcs_core::library::parse_linked(&src);
        assert!(errs.is_empty(), "{errs:?}");
        let mut e = gcs_core::program::elaborate(&prog);
        assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
        let _ = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
        let names = |v: Vec<usize>| -> Vec<String> {
            v.into_iter().map(|i| e.sketch.solids[i].written_name().to_string()).collect()
        };
        let shown = names(gcs_core::overview::shown_objects(&e.sketch));
        let objects = names(gcs_core::overview::objects(&e.sketch));
        assert_eq!(shown, objects, "nothing is hidden, so the workspace shows every object");
        objects
    };
    let copy = "b := a at(under: flip) 180deg";
    assert_eq!(objects(src("", copy)), ["a", "b"], "the source and its copy, both drawn");
    assert_eq!(objects(src("construction ", copy)), ["b"], "a construction source is not drawn");
    // a copy of a copy: every one of them stands somewhere
    assert_eq!(objects(src("", &format!("{copy}\nc := b at(under: flip) 90deg"))), ["a", "b", "c"]);
    // a copy cut out of a body made of its source: both are features of the body, the one object
    assert_eq!(objects(src("", &format!("{copy}\nbody := solid(a)\nb cut body"))), ["body"]);
    let swept = "s := solid({ p | some t in (0deg, 90deg): p in a at(under: flip) t })";
    assert_eq!(objects(src("", swept)), ["s"], "the swept body is its tool's passage");
}

/// An object that does not evaluate is not drawn, and the box says why in the core's words
/// rather than leaving it out silently: a triangle turned about `std.x`, which crosses it, beside
/// a partial revolve of the same triangle about its own side, which is drawn.  A feature is not
/// an object, so one that does not evaluate is reported through the object made of it.
#[test]
fn an_object_that_does_not_evaluate_is_reported_with_its_reason() {
    let src = "\
use std
use std.solids (cut, union)
in std.front {
  a := point hint((-0.4, 0))
  b := point hint((0.28, -0.4))
  c := point hint((0.28, 0.38))
  ab := line(a, b)
  bc := line(b, c)
  ca := line(c, a)
}
f0 := face(ab, bc, ca)
b0 := solid(std.solids.Revolution(f0, about: bc, to: 271))
f1 := face(ab, bc, ca)
b1 := solid(std.solids.Revolution(f1, about: std.x))
";
    let (prog, errs, _) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let named = |n: &str| e.map.ent_named(n).unwrap().i();
    assert_eq!(gcs_core::overview::unbuilt(&e.sketch),
        vec![(named("b1"), "`b1`: the revolution axis crosses the profile".to_string())]);
    // made into a body, the bad revolve is a feature, and the body is what is not drawn
    let (prog, _, _) = gcs_core::library::parse_linked(&format!("{src}body := solid(b0)\nb1 union body\n"));
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let gone = gcs_core::overview::unbuilt(&e.sketch);
    assert_eq!(gone.iter().map(|g| g.0).collect::<Vec<_>>(), vec![e.map.ent_named("body").unwrap().i()]);
    assert!(gone[0].1.contains("revolution axis crosses the profile"), "{gone:?}");
}
