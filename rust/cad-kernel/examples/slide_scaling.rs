//! Time B-rep construction alone for increasingly large convex prisms.
//! Run with `cargo run -p cad-kernel --release --example slide_scaling`.
//! The zero arrangement and membership budgets require direct construction.
//! The 1385-face prism matches the face count of the Benchy challenge.
//! Its shape and motion are much simpler.
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::swept::closed::closed_within;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::meter::{Budget,Stage};
use cad_kernel::util::space::{norm,unit};
use std::f64::consts::TAU;
use std::time::Instant;

fn main() {
    let d = [5.,1.5,4.];
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:unit(d),ratio:0.,advance:norm(d)*TAU});
    let budget = Budget::UNLIMITED.with(Stage::Arrangement,0).with(Stage::Membership,0);
    println!("input_faces,output_faces,median_ms");
    for n in [4,16,64,256,512,1024,1383,2048] {
        let vertex = |i: usize| {
            let (s,c) = (TAU*((i%n) as f64/n as f64)).sin_cos();
            [10.*c,10.*s,0.]
        };
        let edges = (0..n).map(|i| ProfileEdge::Line {a:vertex(i),b:vertex(i+1)}).collect();
        let profile = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()};
        let body = prism(&profile,0.,10.).unwrap();
        let sweep = || closed_within(&body,&path,[0.,1.],0.002,1e-7,budget).unwrap();
        let faces = sweep().faces().len();
        let mut times = Vec::new();
        for _ in 0..9 {
            let start = Instant::now();
            let out = sweep();
            times.push(start.elapsed());
            assert_eq!(out.faces().len(),faces);
        }
        times.sort();
        println!("{},{},{:.3}",body.faces().len(),faces,times[4].as_secs_f64()*1000.);
    }
}
