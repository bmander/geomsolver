//! A thousand membership queries against a screw with fixed total rise.
//! Run with `cargo run --release -p cad-kernel --example orbit_scaling`.
//! Append `-- --reference` to exercise the full inverse-motion search.
//! At mid-height the occupied radii are exactly [2, sqrt(9.25)].
use cad_kernel::build::block;
use cad_kernel::swept::member::{Solid,Swept};
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::meter::{self,Budget,Meter,Stage};
use std::f64::consts::TAU;
use std::time::Instant;

fn main() {
    let reference = std::env::args().any(|arg| arg == "--reference");
    let tool = block([2.,-0.5,-1.],[3.,0.5,1.]).unwrap();
    let solid = Solid::new(&tool,0.002,1.).unwrap();
    println!("turns,ms,membership_steps,unresolved");
    for turns in [1,21,1000,100_000] {
        let twist = Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:TAU,advance:1./turns as f64};
        let path = if reference {
            Trajectory::Placed {twist,at:twist.pose(0.)}
        } else { Trajectory::Twist(twist) };
        let swept = Swept::new(&solid,&path,[0.,turns as f64]);
        let m = Meter::new(Budget::UNLIMITED);
        let start = Instant::now();
        let mut unresolved = 0;
        meter::within(&m,|| for i in 0..1000 {
            let r = 1.7002+(i as f64+0.5)*0.0016;
            match swept.member([0.,r,0.5]) {
                Ok(inside) => assert_eq!(inside,2. < r && r*r < 9.25),
                Err(_) => unresolved += 1,
            }
        });
        let ms = start.elapsed().as_secs_f64()*1000.;
        println!("{turns},{ms:.3},{},{unresolved}",m.count(Stage::Membership));
    }
}
