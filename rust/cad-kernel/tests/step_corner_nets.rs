//! **A curve written in a face's parameters stays on its sheet beside a corner the sheet is
//! collapsed at** (contract/step-written.md, #993): one row of the net's poles is one point, two of
//! the face's edges run to it, and they stand a little off the sheet, as a file's do. There a foot's
//! rate along the row is a quotient by next to nothing. Fitted through it, the curve left the
//! sheet's domain by thousands of its widths, which this kernel, holding a net's point at its
//! domain's edge, read as standing on the corner, and OCCT as another solid.
use crate::common::step::{horn, horn_off, reals, Ents};
use cad_kernel::props::volume;
use cad_kernel::step::{write, Fit};
use cad_kernel::step_check::{verify, Solid};
use cad_kernel::step_file::Value;
use cad_kernel::step_read::{context::parse, read};

type V = [f64; 3];

/// How far, in its domain's width, any pole of a B-spline `text` writes in a net's parameters lies
/// off the net's domain; how far one lies from the side of it its curve starts nearest, the second
/// parameter's; and how many such curves there are. Read from the entities alone.
fn poles_outside(text: &str) -> (f64, f64, usize) {
    let file = parse(text).unwrap();
    let simple = |v: Option<&Value>| file.get(v.unwrap().reference().unwrap()).simple();
    let (mut most, mut aside, mut read) = (0f64, 0f64, 0);
    for e in &file.entities {
        let Some(("PCURVE", p)) = e.simple() else { continue };
        let Some(("B_SPLINE_SURFACE_WITH_KNOTS", s)) = simple(p.get(1)) else { continue };
        let ends = |k: usize| { let l = s[k].list().unwrap(); [l[0].number().unwrap(), l[l.len() - 1].number().unwrap()] };
        let Some((_, d)) = simple(p.get(2)) else { panic!("a curve's representation") };
        let Some(("B_SPLINE_CURVE_WITH_KNOTS", c)) = simple(d[1].list().unwrap().first()) else { continue };
        read += 1;
        let [lo, hi] = ends(11);
        let mut side = None;
        for q in c[2].list().unwrap() {
            let Some((_, q)) = simple(Some(q)) else { panic!("a pole") };
            let q = q[1].list().unwrap();
            let x = (q[1].number().unwrap() - lo) / (hi - lo);
            aside = aside.max((x - *side.get_or_insert(x.round())).abs());
            for (k, [lo, hi]) in [ends(10), ends(11)].into_iter().enumerate() {
                let x = q[k].number().unwrap();
                most = most.max((lo - x).max(x - hi) / (hi - lo));
            }
        }
    }
    (most, aside, read)
}

/// The horn read and written again, its edges bowed 1 to 10 µm off its net and ending from on the
/// corner to 10 nm short of it: every pole of every curve in the net's parameters on its domain
/// within a hundredth of the width and as near its side as the edge is (0.165 of the bow; from the
/// foot at the corner itself, which is any place along it, one lay at 2.9), and the file its
/// check's and the reader's.
#[test]
fn curves_beside_a_collapsed_corner_stay_on_the_sheet() {
    let mut fitted = 0;
    for bow in [1e-3, 5e-3, 1e-2] {
        for short in [0., 1e-12, 1e-10, 1e-8] {
            let who = format!("bowed {bow:e}, {short:e} short");
            let given = read(&horn(bow, short)).unwrap_or_else(|r| panic!("{who}: {r}"));
            let b = &given[0].brep;
            for fit in [Fit::Exact, Fit::stated(1e-2)] {
                let text = write(b, "horn", 1e-2, fit).unwrap();
                let (out, aside, read_) = poles_outside(&text);
                eprintln!("{who}: {read_} curves, a pole {out:.3e} of the width outside, {aside:.3e} from its side");
                assert!(out <= 1e-2, "{who}: a pole {out:.3e} widths off the sheet");
                assert!(aside <= 0.2 * bow, "{who}: a pole {aside:.3e} widths from its edge's side");
                fitted += read_;
                verify(&text, &Solid::of(b)).unwrap_or_else(|e| panic!("{who}: {e}"));
                let again = volume(&read(&text).unwrap()[0].brep);
                assert!((again - volume(b)).abs() <= 1e-6 * again, "{who}: {again} read again, {}", volume(b));
            }
        }
    }
    assert!(fitted > 0, "no curve in a net's parameters written");
}

/// The line of `text` that writes the last inner pole of a curve in its net's parameters, that line
/// up to the pole's numbers, and the numbers.
fn inner_pole(text: &str) -> (String, String, Vec<f64>) {
    let pole = {
        let file = parse(text).unwrap();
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
    (line.into(), head.into(), at)
}

/// `inner_pole`'s line with the pole at `q`.
fn pole_at(head: &str, q: [f64; 2]) -> String { format!("{head},({}));", reals(&q)) }

/// **The file's check reads a curve in a net's parameters as a reader does**, past the domain and
/// not held at its edge: with one inner pole of such a curve moved, eighty widths off the sheet as
/// the fit once left it or a tenth of a width within it, the file is refused, naming the curve.
#[test]
fn a_curve_off_its_sheet_is_not_verified() {
    let given = read(&horn(1e-3, 1e-8)).unwrap();
    let b = &given[0].brep;
    let text = write(b, "horn", 1e-2, Fit::Exact).unwrap();
    let (line, head, at) = &inner_pole(&text);
    verify(&text, &Solid::of(b)).unwrap();
    for (by, said) in [(80., "leaves its surface's domain"), (-80., "leaves its surface's domain"), (0.1, "off it at")] {
        // (towards the middle of the sheet for the last, so it stays on it)
        let v = if at[1] > 0.5 { at[1] - by } else { at[1] + by };
        let moved = text.replace(line, &pole_at(head, [at[0], v]));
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

/// **A curve a file gives is written again as it is, and the file states what it holds**: one side
/// of the horn, exactly on its net, with a curve of its own in the net's parameters, bowed off it
/// by 2e-6 of the width near the point (so that it says more than the edge does) and waving off it twice between two 64ths of its length, on it at the
/// wave's ends and its middle, where the solid's own tolerance is read (`Brep::standing`). Written again
/// to state 1e-7, the file states what the wave stands off the edge by, and is verified.
#[test]
fn a_curve_given_off_its_edge_is_stated() {
    let id = |l: &str| l.split_once(" = ").unwrap().0.to_string();
    let text = horn(0., 0.).replace("1.E-07", "1.E-03");
    let net = id(text.lines().find(|l| l.contains("B_SPLINE_SURFACE_WITH_KNOTS")).unwrap());
    let side = id(text.lines().find(|l| l.contains("B_SPLINE_CURVE_WITH_KNOTS('',3,")).unwrap());
    let edge = text.lines().find(|l| l.contains("EDGE_CURVE") && l.contains(&format!(",{side},"))).unwrap();
    for by in [3e-5, 1e-4] {
        let at = [0., 0.47, 0.482, 1.];
        let mut poles: Vec<[f64; 2]> = vec![[0.; 2]];
        for (w, inner) in at.windows(2).zip([[0.; 3], [by, -4. / 3. * by, by], [2e-6; 3]]) {
            poles.extend(inner.iter().chain([&0.]).enumerate().map(|(j, &v)| [w[0] + (w[1] - w[0]) * (j + 1) as f64 / 4., v]));
        }
        let ids: Vec<String> = (0..poles.len()).map(|k| format!("#{}", 9001 + k)).collect();
        let points: String = ids.iter().zip(&poles).map(|(id, q)| format!("{id} = CARTESIAN_POINT('',({}));\n", reals(q))).collect();
        let own = format!("{points}#9020 = B_SPLINE_CURVE_WITH_KNOTS('',4,({}),.UNSPECIFIED.,.F.,.F.,(5,4,4,5),({}),.UNSPECIFIED.);\n\
            #9021 = ( GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('','') );\n\
            #9022 = DEFINITIONAL_REPRESENTATION('',(#9020),#9021);\n#9023 = PCURVE('',{net},#9022);\n\
            #9024 = SURFACE_CURVE('',{side},(#9023),.CURVE_3D.);\n", ids.join(","), reals(&at));
        let given = text.replace(edge, &format!("{own}{}", edge.replace(&format!(",{side},"), ",#9024,")));
        let b = &read(&given).unwrap_or_else(|r| panic!("{by:e}: {r}"))[0].brep;
        let again = write(b, "horn", 1e-7, Fit::Exact).unwrap();
        let file = parse(&again).unwrap();
        let own = |e: &cad_kernel::step_file::Entity| e.simple().filter(|p| p.0 == "CARTESIAN_POINT")
            .and_then(|p| p.1[1].list()).is_some_and(|q| q.len() == 2 && q[1].number() == Some(by));
        assert!(file.entities.iter().any(own), "{by:e}: not written as it was given");
        let stated = file.entities.iter().find_map(|e| e.part("UNCERTAINTY_MEASURE_WITH_UNIT")?.first()?.measure()).unwrap();
        eprintln!("{by:e} of the width: {stated:e} mm stated");
        // (the wave stands a quarter of `by` off, and the net is some 3 mm across there)
        assert!(stated >= 0.5 * by && stated <= 20. * by, "{by:e}: {stated:e} stated");
        verify(&again, &Solid::of(b)).unwrap_or_else(|e| panic!("{by:e}: {e}"));
    }
}

/// **Where no cubic closes in, the chords written follow their edge between their middles too**: a
/// prism on a kite so sharp at one corner that its curves are written in its sheet's parameters
/// (`step`'s `folded`), the sheet a flat net whose parameter runs at two paces, and one side of the
/// kite a quadratic of two spans joined off its crease. Its curve bends at the crease, which no
/// knot of the edge's says; joined by chords held at their middles alone, it stood 1.5e-4 mm off the edge, joined at 0.305, in a file stating 2e-6.
#[test]
fn chords_follow_an_edge_past_its_joint() {
    let mut chords = 0;
    for joint in [0.305, 0.47] {
        let mut e = Ents::new();
        let kite: [V; 4] = [[0.; 3], [10., -0.03, 0.], [10.02, 0., 0.], [10., 0.03, 0.]];
        let to = |a: V, b: V, s: f64| -> V { std::array::from_fn(|i| a[i] + s * (b[i] - a[i])) };
        let up = |p: V| [p[0], p[1], 1.];
        let rows: Vec<String> = [0., 0.43, 1.].iter().map(|&s| {
            let ids = [to(kite[0], kite[1], s), to(kite[3], kite[2], s)].map(|p| format!("#{}", e.point(p)));
            format!("({})", ids.join(","))
        }).collect();
        let net = e.add(format!("B_SPLINE_SURFACE_WITH_KNOTS('',1,1,({}),.UNSPECIFIED.,.F.,.F.,.F.,(2,1,2),(2,2),(0.,0.7,1.),(0.,1.),.UNSPECIFIED.)", rows.join(",")));
        let (low, high) = (kite.map(|p| e.vertex(p)), kite.map(|p| e.vertex(up(p))));
        let line = |e: &mut Ents, (a, p): (u32, V), (b, q): (u32, V)| {
            let l = (0..3).map(|i| (q[i] - p[i]).powi(2)).sum::<f64>().sqrt();
            let c = e.line(p, std::array::from_fn(|i| (q[i] - p[i]) / l), 1.);
            e.edge(a, b, c, true)
        };
        let mut bottom: Vec<u32> = (1..4).map(|k| line(&mut e, (low[k], kite[k]), (low[(k + 1) % 4], kite[(k + 1) % 4]))).collect();
        let ids: Vec<String> = [0., 0.1, joint, joint + 0.7 * (1. - joint), 1.].iter().map(|&s| format!("#{}", e.point(to(kite[0], kite[1], s)))).collect();
        let c = e.add(format!("B_SPLINE_CURVE_WITH_KNOTS('',2,({}),.UNSPECIFIED.,.F.,.F.,(3,2,3),(0.,{joint:?},1.),.UNSPECIFIED.)", ids.join(",")));
        bottom.insert(0, e.edge(low[0], low[1], c, true));
        let top: Vec<u32> = (0..4).map(|k| line(&mut e, (high[k], up(kite[k])), (high[(k + 1) % 4], up(kite[(k + 1) % 4])))).collect();
        let post: Vec<u32> = (0..4).map(|k| line(&mut e, (low[k], kite[k]), (high[k], up(kite[k])))).collect();
        // (the net's own normal, along its first parameter and then its second, is up: the bottom's is down)
        let mut faces = vec![e.outer_face(&[(bottom[3], false), (bottom[2], false), (bottom[1], false), (bottom[0], false)], net, false)];
        let lid = e.plane(up(kite[0]), [0., 0., 1.], [1., 0., 0.]);
        faces.push(e.outer_face(&[(top[0], true), (top[1], true), (top[2], true), (top[3], true)], lid, true));
        for k in 0..4 {
            let (p, q) = (kite[k], kite[(k + 1) % 4]);
            let l = (q[0] - p[0]).hypot(q[1] - p[1]);
            let s = e.plane(p, [(q[1] - p[1]) / l, -(q[0] - p[0]) / l, 0.], [0., 0., 1.]);
            faces.push(e.outer_face(&[(bottom[k], true), (post[(k + 1) % 4], true), (top[k], false), (post[k], false)], s, true));
        }
        let b = &read(&e.file(&faces)).unwrap_or_else(|r| panic!("{joint}: {r}"))[0].brep;
        let area = 10.02 * 0.03;
        assert!((volume(b) - area).abs() <= 1e-9, "{joint}: {} of {area}", volume(b));
        let again = write(b, "kite", 1e-6, Fit::Exact).unwrap();
        let got = verify(&again, &Solid::of(b));
        let n = again.matches("B_SPLINE_CURVE_WITH_KNOTS('',1,").count();
        eprintln!("{joint}: {n} chords, {:?}", got.as_ref().map(|_| "verified").map_err(|e| e.to_string()));
        chords += n;
        got.unwrap_or_else(|e| panic!("{joint}: {e}"));
    }
    assert!(chords > 0, "no chords written");
}

/// The horn's edges ending 1 and 2 µm to one side of its point and past it, where the net is
/// narrower than they stand off it: a foot there is whichever border is the nearer, and is no
/// place to fit. A curve fitted to one ran a tenth and a quarter of the net's width aside at the
/// point, and OCCT calls the wires of CADGenBench 242's fillets, which end so, self-intersecting.
#[test]
fn a_curve_runs_straight_in_where_its_sheet_is_narrower_than_its_gap() {
    for l in [1e-3, 2e-3] {
        let given = read(&horn_off(3e-3, [0.5 * l, -0.5 * l, 0.7 * l])).unwrap();
        let text = write(&given[0].brep, "horn", 1e-2, Fit::Exact).unwrap();
        let (_, aside, n) = poles_outside(&text);
        assert!(n >= 2 && aside < 0.06, "{l:e}: {n} curves, {aside:.3} of the width aside");
        verify(&text, &Solid::of(&given[0].brep)).unwrap();
    }
}
