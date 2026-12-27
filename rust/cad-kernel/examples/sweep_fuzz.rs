//! **Sweeps fuzzed**: a tool drawn at random carried by a motion drawn at random, the solid
//! `swept::shell::sweep` makes of it held to what a sweep is.
//!
//! The oracle uses nothing of the sweep. Every tool has its signed distance written here in closed
//! form, and every motion its pose, so for a point `p`
//!
//! ```text
//! phi(p) = the least over t in [0, 1] of the tool's distance from the pose at t carried back to p
//! ```
//!
//! is known to `SLACK`, and `p` is in the sweep where `phi(p) <= 0`. A solid that is built is asked:
//!
//! * `check`: the kernel's own reading of its topology;
//! * `face`: `phi` is nought at points of every face (outside, a face stands off the sweep; inside,
//!   it is a wall the sweep covers);
//! * `inside`: a point is in the solid's mesh where `phi` says so, at points of the tool at random
//!   poses, about the box, and beside the faces.
//!
//! Every case is its seed's alone, and is run in a process of its own, so that one that panics, or
//! goes on for ever, is a finding and not the end of the run.
//!
//! `cargo run --release -p cad-kernel --example sweep_fuzz -- run [FROM] [TO] [KEEP]`
//! runs the seeds (from 10000 on other tools, from 20000 on other motions, from 30000 on both, from 40000
//! the last tools and from 60000 those with the other motions,
//! from 80000 motions square with the tool's axes, from 160000 tools made by Booleans of parts in
//! general position, with every motion as before), `KEEP` (a tool's or a motion's name, or part of `tool/motion`) keeping some;
//! `-- one SEED` runs one and says more; `-- tools` holds the tools' distances to their B-reps,
//! `-- paths` the rates of the motions to their poses, and `-- mesh FILE` meshes a STEP file. `JOBS` (2) cases at once, `LIMIT` (60) seconds each,
//! `SIZE` (10) the tool's, which is asked for to 1e-3 up to a size of 100 and to 1e-5 of its size
//! above it (at 1000 a sweep that is `ok` was asked for to 0.01, and not to a micrometre), `ROAD=door` asks the public sweep, `Solid::swept`, in its place, and
//! `EVEN=1` takes every motion at an even pace, which sweeps the same but for `back`,
//! `STRETCH=a,b` takes only that much of every motion, from `a` to `b` of [0, 1], and
//! `DUMP=file` writes the solid as STEP.
#[path = "../tests/swept_shell/drawn.rs"]
mod drawn;
use drawn::*;
use cad_kernel::trajectory::Trajectory;
use cad_kernel::util::{rng::Rng, space::*};
use cad_kernel::{mesh, swept};
use std::sync::Arc;
use std::time::{Duration, Instant};


// ---------------------------------------------------------------- many

fn run(from: u32, to: u32, keep: &str) {
    let jobs: usize = std::env::var("JOBS").ok().and_then(|x| x.parse().ok()).unwrap_or(2);
    let limit: f64 = std::env::var("LIMIT").ok().and_then(|x| x.parse().ok()).unwrap_or(60.);
    let me = std::env::current_exe().unwrap();
    let mut left: Vec<Case> = (from..to).rev().map(case).filter(|c| format!("{}/{}", c.tool, c.motion).contains(keep)).collect();
    let mut going: Vec<(Case, std::process::Child, Instant)> = vec![];
    while !left.is_empty() || !going.is_empty() {
        while going.len() < jobs && !left.is_empty() {
            let c = left.pop().unwrap();
            let child = std::process::Command::new(&me)
                .args(["one", &c.seed.to_string(), "quiet"])
                .stdout(std::process::Stdio::piped())
                .stderr(std::process::Stdio::piped())
                .spawn()
                .unwrap();
            going.push((c, child, Instant::now()));
        }
        let mut i = 0;
        while i < going.len() {
            let done = going[i].1.try_wait().unwrap().is_some();
            let late = going[i].2.elapsed().as_secs_f64() > limit;
            if !done && !late {
                i += 1;
                continue;
            }
            let (c, mut child, _) = going.swap_remove(i);
            if !done {
                let _ = child.kill();
            }
            let out = child.wait_with_output().unwrap();
            let text = String::from_utf8_lossy(&out.stdout);
            let line = text.lines().last().unwrap_or("").to_string();
            let line = if !done {
                format!("timeout {limit} s")
            } else if out.status.success() {
                line
            } else {
                let err = String::from_utf8_lossy(&out.stderr);
                let at = err.lines().position(|l| l.contains("panicked")).unwrap_or(0);
                format!("panic {}", err.lines().skip(at).take(2).collect::<Vec<_>>().join(" "))
            };
            println!("{:5} {:14} {line}", c.seed, format!("{}/{}", c.tool, c.motion));
        }
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// The oracle's own control: each tool's distance against its B-rep, which are written apart.
fn tools(each: u32) {
    for kind in TOOLS.into_iter().chain(MORE_TOOLS).chain(LAST_TOOLS).chain(MADE_TOOLS) {
        let (mut off, mut wrong) = (0f64, 0);
        for seed in 0..each {
            let mut rng = Rng::new(seed.wrapping_mul(2654435761).wrapping_add(77));
            let t = scaled(tool(kind, &mut rng, 1.), 10.);
            let m = mesh::mesh(&t.brep().unwrap(), 0.02, 0.2).unwrap();
            off = m.pts.iter().map(|&p| t.distance(p).abs()).fold(off, f64::max);
            for _ in 0..500 {
                let p: V = std::array::from_fn(|_| rng.uniform(-12., 12.));
                let d = t.distance(p);
                let round = if d < 0. { 1. } else { 0. };
                wrong += (d.abs() > 0.06 && (winding(&m, p) - round).abs() > 0.2) as usize;
            }
        }
        println!("{kind:8} points of its faces off by {off:.1e}, {wrong} of {} points misplaced", 500 * each);
    }
}

/// What `degree::steady` makes of each motion: its rate against its poses' differences.
fn paths(each: u32) {
    for (k, kind) in MOTIONS.iter().chain(&MORE_MOTIONS).chain(&SQUARE_MOTIONS).enumerate() {
        let (mut off, mut speeds) = (0f64, [f64::INFINITY, 0f64]);
        for seed in 0..each {
            let mut rng = Rng::new(seed.wrapping_mul(2654435761).wrapping_add(k as u32));
            let way = Trajectory::General(Arc::new(motion(kind, &mut rng, 10.)));
            let path = match swept::degree::steady(&way, [0.; 3], 10.) {
                Ok(p) => p,
                Err(e) => { println!("{kind} {seed}: {e}"); continue }
            };
            for i in 0..200 {
                let (t, h) = ((i as f64 + 0.5) / 200., 1e-6);
                for q in [[0.; 3], [10., 0., 0.], [0., 10., 0.], [0., 0., 10.]] {
                    let (a, b) = (path.pose(t - h).unwrap().point(q), path.pose(t + h).unwrap().point(q));
                    let v = path.at(t).unwrap().velocity(q);
                    off = off.max(length(sub(v, scale(sub(b, a), 0.5 / h))) / length(v).max(1.));
                    speeds = [speeds[0].min(length(v)), speeds[1].max(length(v))];
                }
            }
        }
        println!("{kind:9} rates off by {off:.1e}, speeds {speeds:.2?}");
    }
}

fn main() {
    let _ = cad_kernel::Context::from_vars(|k| std::env::var_os(k)).set_default();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |i: usize, d: u32| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    match args.first().map(String::as_str) {
        Some("run") => run(number(1, 0), number(2, 90), args.get(3).map_or("", String::as_str)),
        Some("mesh") => {
            let text = std::fs::read_to_string(&args[1]).unwrap();
            for given in cad_kernel::step_read::read(&text).unwrap() {
                match mesh::mesh(&given.brep, 2e-2, 0.2) {
                    Ok(m) => println!("ok {} triangles", m.tris.len()),
                    Err(e) => println!("mesh {e}"),
                }
            }
        }
        Some("at") => {
            // The oracle's word on points given as lines of three numbers.
            let (tool, path, _) = drawn(&case(number(1, 0)));
            let oracle = Oracle::new(tool, path);
            for line in std::io::stdin().lines().map_while(Result::ok) {
                let x: Vec<f64> = line
                    .split(|c: char| !(c.is_ascii_digit() || "+-.e".contains(c)))
                    .filter_map(|w| w.parse().ok())
                    .collect();
                if let [x, y, z, ..] = x[..] {
                    let (phi, t) = oracle.phi([x, y, z], 1e-7);
                    // Every other instant the tool comes as near to it.
                    let n = 200_000;
                    let d = |i: usize| oracle.at([x, y, z], i as f64 / n as f64);
                    let mut lows = String::new();
                    let mut last = [d(0), d(1)];
                    for i in 2..=n {
                        let next = d(i);
                        if last[1] <= last[0] && last[1] < next && last[1] < 0.02 {
                            lows += &format!(" {:+.1e}@{:.5}", last[1], (i - 1) as f64 / n as f64);
                        }
                        last = [last[1], next];
                    }
                    println!("{phi:+.3e} t {t:.5} at {x:.5} {y:.5} {z:.5} lows{lows}");
                }
            }
        }
        Some("paths") => paths(number(1, 10)),
        Some("tools") => tools(number(1, 20)),
        Some("one") => {
            let c = case(number(1, 0));
            let loud = args.get(2).is_none();
            let (word, said) = judged(&c, loud);
            println!("{word} {said}");
        }
        _ => eprintln!("sweep_fuzz run [FROM] [TO] [KEEP] | one SEED | tools [EACH] | paths [EACH] | mesh STEP | at SEED <points"),
    }
}
