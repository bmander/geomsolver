#[path="../tests/common/bench.rs"] #[allow(dead_code)] mod bench;
fn main() {
    for a in std::env::args().skip(1) { let seed: u64 = a.parse().unwrap();
        let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15)^0xABCDEF;
        let mut u = |lo: f64,hi: f64| { s ^= s<<13; s ^= s>>7; s ^= s<<17; lo+(hi-lo)*((s>>11) as f64/(1u64<<53) as f64) };
        let t = bench::Tumble {centre:[u(2.,4.),u(-0.5,0.5),u(1.,3.)],hub:u(1.,3.),tube:u(0.15,0.6),ratio:u(0.2,1.),lean:u(20.,70.),
            heading:u(0.,50.),height:u(0.3,1.2),observer:if u(0.,1.)<0.5 {1.} else {-1.},roll:[-90.,90.]};
        let (tool,path,roll,tol) = t.sweep();
        match t.ring() { Ok(b) => cad_kernel::swept::flap::whole(&format!("ring {seed}"),&b,&tool,&path,roll,tol),Err(e) => println!("{seed} refused {e:?}") }
    }
}
