//! **A region's sign is settled by the first term that puts a point outside** (`RegionField::sign`,
//! `RegionField::side_bounds`): the closed forms read before the searches, and none after it — what
//! a round's gate asks at every probe, most of it a search over a whole chain's faces for a point a
//! face's side has already put out — and a search stopped where it has found the point outside: a
//! ball's centre nearer than its radius, whichever centre is nearest.
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use gcs_core::rng::Rng;
use gcs_core::model::SolidDef;
use gcs_core::solid::region_field::{Measure, RegionField, Signed, Term};
use gcs_core::solid::{MaterialField, Query, Resolution, Source, SpatialField};
use gcs_core::vocab::Cmp;

use crate::common::parsed::determined;

/// The half of the ball of radius 3 about the origin over `z = 0`, the ball read by a search
/// counted, and given first.
fn half_ball() -> (RegionField, Arc<AtomicUsize>) {
    let searched = Arc::new(AtomicUsize::new(0));
    let n = searched.clone();
    let ball = Signed::new(Arc::new(move |p: [f64; 3]| {
        n.fetch_add(1, Ordering::Relaxed);
        p.iter().map(|x| x * x).sum::<f64>().sqrt() - 3.0
    }));
    let term = |measure, cmp| Term { measure, cmp, lo: 0.0, hi: None, grow: 0.0 };
    let terms = vec![term(Measure::Signed(ball), Cmp::Le),
                     term(Measure::Ordinate { o: [0.0; 3], n: [0.0, 0.0, 1.0] }, Cmp::Ge)];
    (RegionField::new(terms, Some([[-3.0, 3.0], [-3.0, 3.0], [0.0, 3.0]])), searched)
}

#[test]
fn a_sign_reads_no_search_past_a_term_that_settles_it() {
    let (field, searched) = half_ball();
    let mut rng = Rng::new(5);
    let mut under = 0;
    for _ in 0..400 {
        let p: [f64; 3] = std::array::from_fn(|_| rng.uniform(-4.0, 4.0));
        let value = field.value(p);
        searched.store(0, Ordering::Relaxed);
        let (sign, [lo, hi]) = (field.sign(p), field.side_bounds(p));
        assert_eq!(sign > 0.0, value > 0.0, "{p:?}: {sign} for {value}");
        assert!(lo <= value && value <= hi, "{p:?}: {value} in [{lo}, {hi}]");
        assert_eq!((lo > 0.0, hi < 0.0), (value > 0.0, value < 0.0), "{p:?}: [{lo}, {hi}] for {value}");
        // within, the value itself; under the plane, no search
        if value < 0.0 { assert_eq!(sign, value) }
        if p[2] < -1e-9 {
            under += 1;
            assert_eq!(searched.load(Ordering::Relaxed), 0, "{p:?}");
        }
    }
    assert!(under > 100);
}

/// Outside a ball of 3 read by a search that may say any distance under 3 from the true one up: the
/// sign is the value's, and what the field is enclosed by holds it.
#[test]
fn a_search_stopped_under_its_number_says_the_same_side() {
    let far = |p: [f64; 3]| p.iter().map(|x| x * x).sum::<f64>().sqrt();
    let stopped = Signed::stopped(Arc::new(far), Arc::new(move |p, under| {
        let d = far(p);
        if d < under { 0.5 * (d + under) } else { d }
    }));
    let term = Term { measure: Measure::Signed(stopped), cmp: Cmp::Ge, lo: 3.0, hi: None, grow: 0.0 };
    let field = RegionField::new(vec![term], None);
    let mut rng = Rng::new(6);
    for _ in 0..400 {
        let p: [f64; 3] = std::array::from_fn(|_| rng.uniform(-4.0, 4.0));
        let (value, sign, [lo, hi]) = (field.value(p), field.sign(p), field.side_bounds(p));
        assert_eq!(sign > 0.0, value > 0.0, "{p:?}: {sign} for {value}");
        assert!(lo <= value && value <= hi && (lo > 0.0) == (value > 1e-11), "{p:?}: {value} in [{lo}, {hi}]");
    }
}

/// Every round of a document read at points about it: the side its field is enclosed on is the side
/// its value is, each a search over the centres of the ball that rolls it.
#[test]
fn a_rounds_side_is_its_values() {
    for doc in [include_str!("../../examples/rounds/pocket.sv"), include_str!("../../examples/rounds/foot.sv")] {
        let e = determined(doc);
        let sk = &e.sketch;
        let mut rng = Rng::new(7);
        let (mut rounds, mut outside, mut inside) = (0, 0, 0);
        for (i, s) in sk.solids.iter().enumerate() {
            if !matches!(s.def, SolidDef::Region { .. }) { continue }
            let Ok(field) = MaterialField::read(sk, i, 1e-10) else { continue };
            let Ok(x) = sk.exact_solid(i) else { continue };
            let (least, most) = x.brep.bounds();
            rounds += 1;
            for _ in 0..200 {
                // (in and a little about its box, millimetres about its origin)
                let p = std::array::from_fn(|k| {
                    let out = 0.2 * (most[k] - least[k]);
                    x.origin[k] + rng.uniform(least[k] - out, most[k] + out) / x.mm
                });
                let (value, [lo, hi]) = (field.reading(p).value, field.side_bounds(p).expect("a region's field"));
                assert!(lo <= value + 1e-9 && value <= hi + 1e-9, "{}: {p:?}: {value} in [{lo}, {hi}]", s.name);
                assert_eq!((lo > 1e-9, hi < -1e-9), (value > 1e-9, value < -1e-9), "{}: {p:?}: {value}", s.name);
                if value > 0.0 { outside += 1 } else { inside += 1 }
            }
        }
        assert!(rounds > 0 && outside > 100 && inside > 5, "{rounds} rounds: {outside} out, {inside} in");
    }
}

/// The ball of radius 10 about the origin in closed form, and a ball of 3 about `(10, 0, 0)` read by
/// a search counted, past the plane `x = 6`.
fn ball_and_round() -> (SpatialField, SpatialField, Arc<AtomicUsize>) {
    let searched = Arc::new(AtomicUsize::new(0));
    let n = searched.clone();
    let near = Signed::new(Arc::new(move |[x, y, z]: [f64; 3]| {
        n.fetch_add(1, Ordering::Relaxed);
        ((x - 10.0).powi(2) + y * y + z * z).sqrt() - 3.0
    }));
    let term = |measure, cmp, lo| Term { measure, cmp, lo, hi: None, grow: 0.0 };
    let ball = RegionField::new(vec![term(Measure::Point([0.0; 3]), Cmp::Le, 10.0)], Some([[-10.0, 10.0]; 3]));
    let round = RegionField::new(vec![term(Measure::Signed(near), Cmp::Le, 0.0),
                                      term(Measure::Ordinate { o: [0.0; 3], n: [1.0, 0.0, 0.0] }, Cmp::Ge, 6.0)],
                                 Some([[6.0, 13.0], [-3.0, 3.0], [-3.0, 3.0]]));
    (ball.into(), round.into(), searched)
}

/// **A mesher searches for a cut only where it may be nearer than the body's own boundary** (#961):
/// the octree's corners read a Boolean's second operand no further than the first leaves open, so a
/// body is read all over the side its round is not on with no search made, and near its surface to the
/// octree's finest cell of its value.
#[test]
fn a_mesher_searches_for_a_cut_only_near_it() {
    let (ball, round, searched) = ball_and_round();
    let body = MaterialField::from(ball.difference(round).unwrap());
    let resolution = Resolution { finest: 0.1, coarsest: 0.4, tolerance: 0.01 };
    let mut rng = Rng::new(7);
    let (mut away, mut near) = (0, 0);
    for k in 0..600 {
        // a point within half a unit of the ball, one in three of them where the round is
        let lean = if k % 3 == 0 { 4.0 } else { 0.0 };
        let v: [f64; 3] = std::array::from_fn(|i| rng.uniform(-1.0, 1.0) + if i == 0 { lean } else { 0.0 });
        let l = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        if l < 0.1 || lean == 0.0 && l > 1.0 { continue; }
        let r = rng.uniform(9.5, 10.5);
        let p = v.map(|x| x * r / l);
        searched.store(0, Ordering::Relaxed);
        let read = body.query(p, &mut Query { source: Source::Cached(resolution), ..Query::at(p) }).value;
        let made = searched.load(Ordering::Relaxed);
        // (the octree's first cells are 6.4 across: a corner of one may lie that far off)
        if p[0] < -1.0 {
            away += 1;
            assert_eq!(made, 0, "{p:?}: {made} searches");
        } else if made > 0 {
            near += 1;
        }
        let exact = body.value(p);
        // (near the surface; a cell the octree has settled as clear of it says the side alone)
        if exact.abs() <= 0.2 {
            assert!((read - exact).abs() <= 0.1, "{p:?}: {read} against {exact}");
        } else {
            assert_eq!(read < 0.0, exact < 0.0, "{p:?}: {read} against {exact}");
        }
    }
    // (few of those near it: a corner once read is kept)
    assert!(away > 100 && near > 0, "{away} away, {near} near");
}

/// What is read between two numbers is the value there, and on its side of them past either, no
/// farther than it is: a difference, a common and a union, either operand the searched one.
#[test]
fn a_field_read_between_two_numbers_is_its_value_there() {
    let (ball, round, _) = ball_and_round();
    let (a, b) = (|| ball.clone(), || round.clone());
    let fields = [a().difference(b()), b().difference(a()), a().union(b()), b().union(a()),
                  a().intersection(b()), a().difference(b()).unwrap().union(b().difference(a()).unwrap())];
    let mut rng = Rng::new(11);
    let mut met = [0; 3];
    for f in fields.map(|f| f.unwrap()) {
        for _ in 0..600 {
            let p: [f64; 3] = std::array::from_fn(|k| rng.uniform(-6.0, 6.0) + if k == 0 { 6.0 } else { 0.0 });
            let (value, lo) = (f.value(p), rng.uniform(-4.0, 2.0));
            let hi = lo + rng.uniform(0.0, 3.0);
            let read = f.within(p, lo, hi);
            let side = if value <= lo { 0 } else if value < hi { 1 } else { 2 };
            met[side] += 1;
            match side {
                0 => assert!(value <= read && read <= lo, "{p:?}: {read} for {value}, under {lo}"),
                1 => assert_eq!(read, value, "{p:?}: between {lo} and {hi}"),
                _ => assert!(hi <= read && read <= value, "{p:?}: {read} for {value}, over {hi}"),
            }
        }
    }
    assert!(met.iter().all(|&n| n > 200), "{met:?}");
}
