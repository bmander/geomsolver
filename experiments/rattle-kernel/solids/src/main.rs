//! The kernel end to end, as one program for both compilers: solids built, combined, measured,
//! meshed, written as STEP and read again, each step's numbers folded into a digest.  `cargo`
//! builds it over `rust/cad-kernel` and Rattle over the port; the two outputs are compared line
//! by line (`expected/solids.txt` is cargo's).  `solids TIMES` repeats the work, for timing.

use cad_kernel::exchange::{self,Fit};
use cad_kernel::{area,block,combined,cone,disc,ellipsoid,grown,hull,mesh,prism,revolve,shelled,sphere,
    square,torus,volume,Brep,Join,KernelError,Op,Side};

/// FNV-1a over 64-bit words.
struct Digest(u64,u64);

impl Digest {
    fn new() -> Digest { Digest(0xcbf2_9ce4_8422_2325,0) }
    fn word(&mut self,w: u64) {
        for k in 0..8 { self.0 = (self.0^((w>>(8*k))&0xff)).wrapping_mul(0x0000_0100_0000_01b3); }
        self.1 += 1;
    }
    fn f(&mut self,x: f64) { self.word(x.to_bits()) }
    fn text(&mut self,s: &str) { for b in s.bytes() { self.word(b as u64) } }
}

fn hex(w: u64) -> String {
    let mut s = String::new();
    for k in (0..16).rev() { s.push(char::from_digit(((w>>(4*k))&0xf) as u32,16).unwrap()); }
    s
}

/// One solid, read every way the kernel reads it, as a line.
fn report(label: &str,made: Result<Brep,KernelError>,quiet: bool) {
    let b = match made {
        Ok(b) => b,
        Err(e) => { if !quiet { println!("{label} refused: {e}"); } return }
    };
    let mut d = Digest::new();
    let size = b.size();
    let checked = b.check(cad_kernel::tolerance(size)).is_ok();
    let v = volume(&b);
    d.f(v);
    let mut a = 0.;
    for f in b.faces() { let x = area(&b,f); d.f(x); a += x; }
    let bx = b.bounds();
    for k in 0..3 { d.f(bx.0[k]); d.f(bx.1[k]); }
    let (mut points,mut triangles) = (0,0);
    match mesh(&b,size*1e-3,0.3) {
        Ok(m) => {
            points = m.pts.len(); triangles = m.tris.len();
            for p in &m.pts { for k in 0..3 { d.f(p[k]); } }
            for t in &m.tris { for k in 0..3 { d.word(t[k] as u64); } }
            d.f(m.sag);
        }
        Err(e) => d.text(&format!("{e}")),
    }
    let mut step = 0;
    let mut again = f64::NAN;
    match exchange::write(&b,label,cad_kernel::tolerance(size),Fit::stated(1e-6)) {
        Ok(text) => {
            step = text.len();
            d.text(&text);
            match exchange::read(&text) {
                Ok(given) => { again = given.iter().map(|g| volume(&g.brep)).sum(); d.f(again); }
                Err(e) => d.text(&e.msg),
            }
        }
        Err(e) => d.text(&format!("{e}")),
    }
    if !quiet {
        println!("{label} faces={} edges={} valid={checked} volume={} area={} mesh={points}/{triangles} step={step} \
            reread={} n={} {}",b.faces().len(),b.edges().len(),hex(v.to_bits()),hex(a.to_bits()),hex(again.to_bits()),
            d.1,hex(d.0));
    }
}

fn all(quiet: bool) {
    let z = [0.,0.,1.];
    let cube = || block([-5.,-5.,0.],[5.,5.,10.]);
    let pin = || prism(&disc([0.,0.,-1.],z,3.),0.,12.);
    let ball = || sphere([5.,5.,10.],z,4.);
    report("block",cube(),quiet);
    report("prism",prism(&square([0.,0.,0.],z,5.),0.,10.),quiet);
    report("cylinder",pin(),quiet);
    report("sphere",ball(),quiet);
    report("cone",cone([0.,0.,0.],z,4.,1.5,7.),quiet);
    report("torus",torus([0.,0.,0.],z,6.,2.),quiet);
    report("ellipsoid",ellipsoid([1.,2.,3.],z,[1.,0.,0.],[4.,3.,2.]),quiet);
    report("revolved",revolve(&disc([8.,0.,0.],[0.,1.,0.],2.),[0.,0.,0.],z,std::f64::consts::PI),quiet);
    report("hull",hull(&[[0.,0.,0.],[4.,0.,0.],[0.,4.,0.],[0.,0.,4.],[4.,4.,1.],[1.,4.,4.],[4.,1.,4.]]),quiet);
    let two = |a: Result<Brep,KernelError>,b: Result<Brep,KernelError>,op: Op| combined(&a?,&b?,op,0.);
    report("drilled",two(cube(),pin(),Op::Cut),quiet);
    report("block+sphere",two(cube(),ball(),Op::Union),quiet);
    report("block-sphere",two(cube(),ball(),Op::Cut),quiet);
    report("block&sphere",two(cube(),ball(),Op::Common),quiet);
    report("sphere&cone",two(sphere([0.,0.,3.],z,3.5),cone([0.,0.,0.],z,4.,1.5,7.),Op::Common),quiet);
    report("torus-block",two(torus([0.,0.,5.],z,6.,2.),cube(),Op::Cut),quiet);
    report("cross",two(pin(),prism(&disc([-6.,0.,5.],[1.,0.,0.],2.),0.,12.),Op::Union),quiet);
    report("drilled twice",two(two(cube(),pin(),Op::Cut),prism(&disc([-6.,0.,5.],[1.,0.,0.],2.),0.,12.),Op::Cut),quiet);
    report("grown",cube().and_then(|b| grown(&b,1.,Join::Round)),quiet);
    report("shelled",cube().and_then(|b| shelled(&b,&[0],1.,Side::In,Join::Sharp)),quiet);
}

fn main() {
    let times: usize = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(1);
    for k in 0..times { all(k > 0); }
}
