//! **A drawing written back solves whatever the last digits of its seeds** (`edit::commit_seeds`):
//! the hypoid pair of `spiral_bevel/hypoid.sv`, whose kinks each stand at one root of four — the
//! flank's one side or the other, a hair apart, and one side of the cutter's axis or the other —
//! which two bounds choose between them (`Attempts::found`, `solve/blocks.rs`).
use gcs_core::program::elaborate;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::{edit, modules, par, syntax};

/// The shaft drive's pair alone, its kinks' points and every point's place in space scattered by
/// draw `seed`.
fn scattered(seed: u32) -> gcs_core::model::Sketch {
    let e = fixtures::unsolved_in_examples("\
unit mm
use std
use spiral_bevel.hypoid (HypoidPair)
use shaft_drive.dims (pinion_teeth, gear_teeth, bevel_module, bevel_angle, bevel_backlash,
  bevel_tip_relief, bevel_end_relief, bevel_cutter_radius)
pair := HypoidPair(pinion_teeth: pinion_teeth, gear_teeth: gear_teeth,
  mean_module: bevel_module, shaft_angle: bevel_angle, offset: 0mm, spiral_angle: 25deg,
  backlash: bevel_backlash, tip_relief: bevel_tip_relief, end_relief: bevel_end_relief,
  pressure_shift: hint(-2.0544846078421846deg), cutter_radius: bevel_cutter_radius,
  least: hint(0.3834633268334477))
pair.margins.pinion_inner regular(pair.least, by: pair.margins.pinion_cut) pair.margins.pinion
pair.margins.pinion_outer regular(pair.least, by: pair.margins.pinion_cut) pair.margins.pinion
");
    let mut sk = e.sketch;
    let mut rng = gcs_core::rng::Rng::new(seed);
    for i in gcs_core::system::System::new(&sk).free.clone() {
        let p = &mut sk.params[i as usize];
        if p.name.contains("kink") || p.name.contains("lift") {
            p.value += rng.normal(0.0, 60.0);
        }
    }
    sk
}

/// **A block crosses on from a root a bound refuses**: the shaft drive's pair alone, its kinks'
/// points scattered.  From this start a kink's block comes to the root two bounds refuse, crossing
/// either comes to a root the other refuses, and none of the scattered starts reaches the fourth:
/// it did not solve, where crossing the bound left broken from there comes to it at once.
#[test]
fn a_kink_is_found_by_crossing_one_bound_and_then_the_other() {
    let r = solve(&mut scattered(78), SolveOpts::default());
    assert!(r.settled(), "{r:?}");
}

/// **A block rests on no line of no length**: from each of these starts the block of the pinion's
/// cone came to a root with its apex and its axis's foot both on `M`, where every row reading the
/// pitch line's direction or the axis's holds and each bound at zero is at its edge.  It was taken
/// for the block's, and the mill's, handed a blank turned about nothing, came to none from any
/// start.
#[test]
fn a_block_does_not_rest_on_a_line_of_no_length() {
    let failed: Vec<_> = [97, 129, 151, 172, 406, 693, 780].into_iter()
        .map(|seed| (seed, solve(&mut scattered(seed), SolveOpts::default())))
        .filter(|(_, r)| !r.settled())
        .collect();
    assert!(failed.is_empty(), "{failed:?}");
}

/// **The shaft drive written back solves at every last digit of its pair's hints**: the pressure
/// shift and the least factor each `1 + k·1e-13` of what was written, `k` from −8 to 8.  Which of
/// them failed moved with the machine and the build, one to five of the seventeen.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, seventeen solves of the shaft drive")]
fn the_shaft_drive_written_back_solves_at_every_last_digit() {
    let name = "shaft_drive/drive.sv";
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../examples").join(name);
    let link = |t: &str| {
        let (mut p, _) = syntax::parse(t);
        modules::link(&mut p,
            &mut |m: &str| fixtures::module_beside(path.parent().unwrap(), name, m));
        p
    };
    let prog = link(&std::fs::read_to_string(&path).unwrap());
    let e = elaborate(&prog);
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let text = edit::commit_seeds(&e, &sk, &prog).text;
    assert_eq!(text.lines().filter(|l| l.contains("pressure_shift: hint(")).count(), 1);
    let nudged = |k: i32| {
        let by = 1.0 + f64::from(k) * 1e-13;
        text.lines().map(|l| {
            if !l.contains("pressure_shift: hint(") {
                return l.to_string();
            }
            let mut parts = l.split("hint(");
            let mut out = parts.next().unwrap().to_string();
            for b in parts {
                let n = b.find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).unwrap();
                out += &format!("hint({}{}", b[..n].parse::<f64>().unwrap() * by, &b[n..]);
            }
            out
        }).collect::<Vec<_>>().join("\n")
    };
    let ks: Vec<i32> = (-8..=8).collect();
    let failed: Vec<(i32, &str)> = par::map(&ks, |&k| {
        let r = solve(&mut elaborate(&link(&nudged(k))).sketch, SolveOpts::default());
        (k, r.success, r.outcome())
    }).into_iter().filter(|r| !r.1).map(|(k, _, why)| (k, why)).collect();
    assert!(failed.is_empty(), "{failed:?}");
}
