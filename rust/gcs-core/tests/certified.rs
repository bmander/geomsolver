//! **How far a claim that holds can be out, proved** (spec §9.7 [0.347], #61 §1).
//!
//! Two halves.  A kernel's rows over intervals enclose what they are over floats, value and
//! derivative, wherever its columns stand in the box — or say they cannot tell (`enclosure`).  And
//! the margin a claim is certified to is never less than how far out it is, is given only where a
//! pose is proved, and changes nothing else the diagnosis says (`diagnose::certified`).

use gcs_core::diagnose::{diagnose, Diagnosis, DiagnoseOptions};
use gcs_core::enclosure::Ranged;
use gcs_core::interval::Iv;
use gcs_core::kernels::KERNELS;
use gcs_core::model::Sketch;
use gcs_core::rng::Rng;
use gcs_core::taylor::Form;

fn drawn(src: &str) -> Sketch {
    let mut sk = crate::common::read(src).sketch;
    let r = gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "does not solve: {}", r.message);
    sk
}

fn certified(sk: &mut Sketch) -> Diagnosis {
    diagnose(sk, DiagnoseOptions { certify: true, ..DiagnoseOptions::default() })
}

/// Every kernel written over `Row`, read over boxes of every width: what its rows and their
/// Jacobian are at any place in the box is in the enclosure, or there is none.
#[test]
fn an_enclosure_holds_what_the_kernel_reads() {
    let mut kernels = 0;
    for (kid, kn) in KERNELS.iter().enumerate() {
        let Some(Form::Rows(_, Some(rows))) = kn.form else { continue };
        let (mut told, mut rng) = (0, Rng::new(7 + kid as u32));
        for draw in 0..240 {
            // a third of the places on whole numbers, where lines run level and meet, and a
            // bearing stands on its cut
            let whole = draw % 3 == 0;
            let wide = [0.0, 1e-9, 1e-3, 0.3, 2.0][draw % 5];
            let mid: Vec<f64> = (0..kn.n_par)
                .map(|_| if whole { rng.uniform(-3.0, 4.0).floor() } else { rng.uniform(-9.0, 9.0) })
                .collect();
            let k: Vec<f64> = (0..kn.n_const).map(|_| rng.uniform(0.5, 2.0)).collect();
            let at: Vec<Iv> = mid.iter().map(|&m| Iv::new(m - wide, m + wide)).collect();
            let over: Vec<Vec<Ranged>> = (0..kn.n_par)
                .map(|c| {
                    let mut v: Vec<Ranged> = at.iter().map(|&a| Ranged::held(a)).collect();
                    v[c] = Ranged::along(at[c]);
                    let mut r = v[..1].repeat(kn.n_res);
                    rows(&v, &k, &mut r);
                    r
                })
                .collect();
            for place in 0..6 {
                let v: Vec<f64> = mid
                    .iter()
                    .map(|&m| match place {
                        0 => m,
                        1 => m - wide,
                        2 => m + wide,
                        _ => m + wide * rng.uniform(-1.0, 1.0),
                    })
                    .collect();
                let (mut r, mut j) = (vec![0.0; kn.n_res], vec![0.0; kn.n_res * kn.n_par]);
                (kn.res)(1, &v, &k, &mut r);
                (kn.jac)(1, &v, &k, &mut j);
                for (c, over) in over.iter().enumerate() {
                    for t in 0..kn.n_res {
                        for (what, got, iv) in
                            [("row", r[t], over[t].v), ("slope", j[t * kn.n_par + c], over[t].d)]
                        {
                            let Some([lo, hi]) = iv.bounds() else { continue };
                            told += 1;
                            // the float reading rounds; the enclosure is of what it rounds
                            let slack = 1e-9 * (1.0 + got.abs());
                            assert!(
                                lo - slack <= got && got <= hi + slack,
                                "{} {what} {t} by {c}, box ±{wide}: {got} is not in [{lo}, {hi}] \
                                 at {v:?} {k:?}",
                                kn.name
                            );
                        }
                    }
                }
            }
        }
        assert!(told > 1000, "{} is told {told} times", kn.name);
        kernels += 1;
    }
    assert_eq!(kernels, 106);
}

/// The kernels a claim cannot be certified through, by name: a new one is written over `Row` or
/// joins them.
#[test]
fn what_has_no_enclosure_is_named() {
    let none: Vec<&str> = KERNELS
        .iter()
        .filter(|k| matches!(k.form, None | Some(Form::Rows(_, None))))
        .map(|k| k.name)
        .collect();
    assert_eq!(
        none,
        ["drag", "point_on_spline", "spline_tangent_line", "spline_curvature", "drag_seen"]
    );
}

/// §2.2's rectangle, with room after it for one claim.
const RECT: &str = "\
use std
use std.place (horizontal, vertical)

in std.front {
p0 := point
p1 := point hint((60, 0))
p2 := point hint((60, 40))
p3 := point hint((0, 40))
horizontal (bottom := line(p0, p1)) ->
vertical   (right := line(p1, p2)) ->
horizontal (top := line(p2, p3)) ->
vertical   (left := line(p3, p0)) -> close
p0 distance(60) p1
p1 distance(40) p2
fix((0, 0)) p0
}
";

#[test]
fn a_theorem_is_certified_to_a_margin() {
    let mut sk = drawn(&format!("{RECT}claim bottom parallel top\nclaim p0 distance(hypot(60, 40)) p2\n"));
    let d = certified(&mut sk);
    assert_eq!(d.claims_theorem.len(), 2);
    let ids: Vec<u32> = d.claims_certified.iter().map(|c| c.0).collect();
    assert_eq!(ids, d.claims_theorem);
    for (_, margin) in &d.claims_certified {
        assert!((0.0..1e-13).contains(margin), "{margin}");
    }
}

/// **The margin tells what the tolerance passes over**: a claim out by a hundred-millionth of a
/// millimetre holds to the solve's tolerance and is judged a theorem, and is certified to no
/// better than it is out.
#[test]
fn a_margin_is_no_less_than_the_claim_is_out() {
    for off in [1e-8, 1e-10] {
        let mut sk = drawn(&format!("{RECT}claim p3 distance({:.12}) p2\n", 60.0 + off));
        let d = certified(&mut sk);
        assert_eq!(d.claims_theorem.len(), 1, "within the tolerance");
        // `d² − k²` over the square of the claim's own size, 60
        let out = ((60.0 + off) * (60.0 + off) - 3600.0) / 3600.0;
        let margin = d.claims_certified[0].1;
        assert!(margin >= out && margin < 1.01 * out + 1e-14, "{margin:e} for {out:e}");
    }
}

/// The library's own: the diagonal of Pythagoras's square and the straight line of Peaucellier's
/// cell, neither of them a closed form of the equations drawn.
#[test]
fn the_librarys_theorems_are_certified() {
    for (src, claims) in [
        (include_str!("../../examples/pythagoras.sv"), 1),
        (include_str!("../../examples/peaucellier_rail.sv"), 1),
        (include_str!("../../examples/reflection.sv"), 1),
        (include_str!("../../examples/vtwin/components/cylinder.sv"), 12),
    ] {
        let d = certified(&mut drawn(src));
        assert_eq!(d.claims_certified.len(), claims);
        assert!(d.claims_certified.iter().all(|c| c.1 < 1e-12), "{:?}", d.claims_certified);
    }
}

/// Nothing is said where no pose is proved: a claim on a curve has no enclosure, and equations
/// that depend on one another cannot be shown to hold together.  The claim keeps its word.
#[test]
fn a_claim_not_enclosed_is_a_theorem_still() {
    let surplus = format!("{RECT}bottom parallel top\nclaim right parallel left\n");
    for src in [include_str!("../../examples/nurbs.sv"), include_str!("../../examples/peaucellier.sv"),
                &surplus] {
        let d = certified(&mut drawn(src));
        assert_eq!(d.claims_theorem.len(), 1);
        assert!(d.claims_certified.is_empty(), "{:?}", d.claims_certified);
    }
}

/// A claim that does not hold, or holds by the pose alone, has no margin; and where the drawing
/// has freedoms left, a theorem's is that of the pose drawn.
#[test]
fn only_a_theorem_is_certified() {
    let loose = RECT.replace("p1 distance(40) p2\n", "");
    let mut sk = drawn(&format!(
        "{loose}claim bottom parallel top\nclaim p1 distance(41) p2\nclaim p1 distance(40) p2\n"
    ));
    let d = certified(&mut sk);
    assert_eq!((d.claims_theorem.len(), d.claims_violated.len(), d.claims_consuming.len()), (1, 1, 1));
    assert_eq!(d.claims_certified.len(), 1);
    assert_eq!(d.claims_certified[0].0, d.claims_theorem[0]);
}

/// Asked for or not, the rest of the diagnosis is the same, and unasked no margin is read.
#[test]
fn a_margin_changes_nothing_else() {
    let mut sk = drawn(include_str!("../../examples/pythagoras.sv"));
    let plain = diagnose(&mut sk, DiagnoseOptions::default());
    assert!(plain.claims_certified.is_empty());
    let mut with = certified(&mut sk);
    assert_eq!(with.claims_certified.len(), 1);
    with.claims_certified.clear();
    let json = |d: &Diagnosis| gcs_core::report::diagnosis_json(&sk, d).dump(None);
    assert_eq!(json(&plain), json(&with));
}

/// What is printed is proved too: two figures, never under the margin.
#[test]
fn a_margin_is_printed_rounded_up() {
    use gcs_core::report::certified_text;
    for (m, said) in [(0.0, "certified to 1.0e-16"), (1.21e-14, "certified to 1.3e-14"),
                      (1.2e-14, "certified to 1.2e-14"), (9.91e-9, "certified to 1.0e-8"),
                      (4.0001e-16, "certified to 4.1e-16")] {
        assert_eq!(certified_text(m), said);
    }
    let mut rng = Rng::new(3);
    for _ in 0..2000 {
        let m = rng.uniform(1.0, 10.0) * 10f64.powi(rng.uniform(-15.0, -6.0) as i32);
        let shown: f64 = certified_text(m)["certified to ".len()..].parse().expect("a number");
        assert!(shown >= m && shown <= 1.12 * m, "{m:e} is said {shown:e}");
    }
}
