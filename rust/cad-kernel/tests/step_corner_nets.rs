//! **A curve written in a face's parameters stays on its sheet beside a corner the sheet is
//! collapsed at** (contract/step-written.md, #993): one row of the net's poles is one point, two of
//! the face's edges run to it, and they stand a little off the sheet, as a file's do. There a foot's
//! rate along the row is a quotient by next to nothing. Fitted through it, the curve left the
//! sheet's domain by thousands of its widths, which this kernel, holding a net's point at its
//! domain's edge, read as standing on the corner, and OCCT as another solid.
use crate::common::step::{horn, reals};
use cad_kernel::props::volume;
use cad_kernel::step::{write, Fit};
use cad_kernel::step_check::{verify, Solid};
use cad_kernel::step_file::Value;
use cad_kernel::step_read::{context::parse, read};

/// How far, in its domain's width, any pole of a B-spline `text` writes in a net's parameters lies
/// off the net's domain; and how many such curves there are. Read from the entities alone.
fn poles_outside(text: &str) -> (f64, usize) {
    let file = parse(text).unwrap();
    let simple = |v: Option<&Value>| file.get(v.unwrap().reference().unwrap()).simple();
    let (mut most, mut read) = (0f64, 0);
    for e in &file.entities {
        let Some(("PCURVE", p)) = e.simple() else { continue };
        let Some(("B_SPLINE_SURFACE_WITH_KNOTS", s)) = simple(p.get(1)) else { continue };
        let ends = |k: usize| { let l = s[k].list().unwrap(); [l[0].number().unwrap(), l[l.len() - 1].number().unwrap()] };
        let Some((_, d)) = simple(p.get(2)) else { panic!("a curve's representation") };
        let Some(("B_SPLINE_CURVE_WITH_KNOTS", c)) = simple(d[1].list().unwrap().first()) else { continue };
        read += 1;
        for q in c[2].list().unwrap() {
            let Some((_, q)) = simple(Some(q)) else { panic!("a pole") };
            let q = q[1].list().unwrap();
            for (k, [lo, hi]) in [ends(10), ends(11)].into_iter().enumerate() {
                let x = q[k].number().unwrap();
                most = most.max((lo - x).max(x - hi) / (hi - lo));
            }
        }
    }
    (most, read)
}

/// The horn read and written again, its edges bowed 1 to 5 µm off its net and ending from on the
/// corner to 10 nm short of it: every pole of every curve in the net's parameters within a
/// hundredth of its domain's width, and the file its check's and the reader's.
#[test]
fn curves_beside_a_collapsed_corner_stay_on_the_sheet() {
    let mut fitted = 0;
    for bow in [1e-3, 5e-3] {
        for short in [0., 1e-12, 1e-10, 1e-8] {
            let who = format!("bowed {bow:e}, {short:e} short");
            let given = read(&horn(bow, short)).unwrap_or_else(|r| panic!("{who}: {r}"));
            let b = &given[0].brep;
            for fit in [Fit::Exact, Fit::stated(1e-2)] {
                let text = write(b, "horn", 1e-2, fit).unwrap();
                let (out, read_) = poles_outside(&text);
                eprintln!("{who}: {read_} curves, a pole {out:.3e} of the width outside");
                assert!(out <= 1e-2, "{who}: a pole {out:.3e} widths off the sheet");
                fitted += read_;
                verify(&text, &Solid::of(b)).unwrap_or_else(|e| panic!("{who}: {e}"));
                let again = volume(&read(&text).unwrap()[0].brep);
                assert!((again - volume(b)).abs() <= 1e-6 * again, "{who}: {again} read again, {}", volume(b));
            }
        }
    }
    assert!(fitted > 0, "no curve in a net's parameters written");
}

/// **The file's check reads a curve in a net's parameters as a reader does**, past the domain and
/// not held at its edge: with one inner pole of such a curve moved, eighty widths off the sheet as
/// the fit once left it or a tenth of a width within it, the file is refused, naming the curve.
#[test]
fn a_curve_off_its_sheet_is_not_verified() {
    let given = read(&horn(1e-3, 1e-8)).unwrap();
    let b = &given[0].brep;
    let text = write(b, "horn", 1e-2, Fit::Exact).unwrap();
    let pole = {
        let file = parse(&text).unwrap();
        let of = |v: Option<&Value>| v.unwrap().reference().unwrap();
        file.entities.iter().find_map(|e| {
            let Some(("PCURVE", p)) = e.simple() else { return None };
            file.get(of(p.get(1))).simple().filter(|s| s.0 == "B_SPLINE_SURFACE_WITH_KNOTS")?;
            let (_, d) = file.get(of(p.get(2))).simple()?;
            let (kind, c) = file.get(of(d[1].list()?.first())).simple()?;
            (kind == "B_SPLINE_CURVE_WITH_KNOTS").then(|| of(c[2].list().unwrap().iter().rev().nth(1)))
        }).expect("a curve in the net's parameters")
    };
    let line = text.lines().find(|l| l.starts_with(&format!("#{pole} = "))).unwrap();
    let (head, rest) = line.split_once(",(").unwrap();
    let at: Vec<f64> = rest.trim_end_matches("));").split(',').map(|x| x.trim().parse().unwrap()).collect();
    verify(&text, &Solid::of(b)).unwrap();
    for (by, said) in [(80., "leaves its surface's domain"), (-80., "leaves its surface's domain"), (0.1, "off it at")] {
        // (towards the middle of the sheet for the last, so it stays on it)
        let v = if at[1] > 0.5 { at[1] - by } else { at[1] + by };
        let moved = text.replace(line, &format!("{head},({}));", reals(&[at[0], v])));
        assert_ne!(moved, text);
        let e = verify(&moved, &Solid::of(b)).expect_err("verified, its curve off its edge").to_string();
        assert!(e.contains(said), "moved by {by}: {e}");
    }
}

/// **Only an edge's own stretch of its curve is held to its faces**: a side of the horn on a spline
/// that runs on past the edge and off the plane beside it (the Benchy's rim, whose deck's edge is a
/// quarter of a spline round the whole hull). Its curve in the plane follows the edge exactly and
/// no farther, and the file is verified; so it is with the curve turned and the edge's sense with it.
#[test]
fn a_curve_running_on_past_its_edge_is_verified() {
    let text = horn(1e-3, 1e-8);
    let head = "= B_SPLINE_CURVE_WITH_KNOTS('',3,(";
    let line = text.lines().find(|l| l.contains(head)).unwrap();
    let (left, rest) = line.split_once(head).unwrap();
    let poles = rest.split(')').next().unwrap();
    let on: String = (0..3).map(|k| format!("#{} = CARTESIAN_POINT('',({}));\n", 9001 + k, reals(&[0.5, 1. + k as f64, 4.]))).collect();
    let run_on = |poles: &str| format!("{on}{left}{head}{poles}),.UNSPECIFIED.,.F.,.F.,(4,3,4),(0.,1.,2.),.UNSPECIFIED.);");
    let along = text.replace(line, &run_on(&format!("{poles},#9001,#9002,#9003")));
    let back: Vec<&str> = poles.split(',').rev().collect();
    let edge = text.lines().find(|l| l.contains("EDGE_CURVE") && l.contains(&format!("{},", left.trim()))).unwrap();
    let against = text.replace(line, &run_on(&format!("#9003,#9002,#9001,{}", back.join(",")))).replace(edge, &edge.replace(".T.", ".F."));
    for (who, text) in [("along", along), ("against", against)] {
        let b = &read(&text).unwrap_or_else(|r| panic!("{who}: {r}"))[0].brep;
        let again = write(b, "horn", 1e-2, Fit::Exact).unwrap();
        // (the curve in space, and the one in the plane, each run on)
        assert_eq!(again.matches(",(4,3,4),(0.0,1.0,2.0)").count(), 2, "{who}: not written past its edge");
        verify(&again, &Solid::of(b)).unwrap_or_else(|e| panic!("{who}: {e}"));
    }
}
