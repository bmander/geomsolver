//! **brep-bench's drafted cross, its inside corners rolled on into its rounds** (#1065's item 2):
//! two bars drafted 2° and rounded to 8 on every edge, crossed, and a ball of 8 rolled along each
//! inside crease (`fillet::roll`), on across the walls' seams with the rounds; its volume printed.
//!
//! `cargo run --release -p cad-kernel --example drafted_cross [corners]`
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{drafted,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::tolerance;
use cad_kernel::rounds::rounded;
use cad_kernel::topo::Brep;

const HEIGHT: f64 = 40.;
const DRAFT: f64 = 2.;
const ROUND: f64 = 8.;

fn rectangle(a: f64,b: f64) -> Profile {
    let p = [[-a,-b,0.],[a,-b,0.],[a,b,0.],[-a,b,0.]];
    let edges = (0..4).map(|k| ProfileEdge::Line {a:p[k],b:p[(k+1)%4]}).collect();
    Profile {origin:p[0],normal:[0.,0.,1.],loops:vec![edges],names:Vec::new()}
}

fn bar(a: f64,b: f64) -> Result<Brep,String> {
    let sharp = drafted(&rectangle(a,b),0.,HEIGHT,DRAFT.to_radians())?;
    let edges: Vec<usize> = (0..sharp.edges().len()).collect();
    rounded(&sharp,&edges,ROUND,tolerance(sharp.size())).map_err(String::from)
}

fn main() -> Result<(),String> {
    // (what the kernel says and where it writes, as this process's environment asks: #1082)
    let _ = cad_kernel::Context::from_vars(|k| std::env::var_os(k)).set_default();
    let corners: usize = std::env::args().nth(1).map_or(4,|s| s.parse().unwrap());
    let mut cross = combined(&bar(60.,20.)?,&bar(20.,60.)?,Op::Union,0.).map_err(|e| format!("{e:?}"))?;
    cross.rename_faces(|i,n| *n = format!("face {i}").into());
    let tol = tolerance(cross.size());
    println!("cross: volume {:.9}, {} faces",cad_kernel::props::volume(&cross),cross.faces().len());
    let c = 20.-HEIGHT/2.*DRAFT.to_radians().tan();
    let mut filled = cross.clone();
    for (sx,sy) in [(1.,1.),(-1.,1.),(-1.,-1.),(1.,-1.)].into_iter().take(corners) {
        let at = [sx*c,sy*c,HEIGHT/2.];
        let clock = std::time::Instant::now();
        let fill = roll(&cross,at,ROUND,tol).map_err(|e| format!("the corner at {at:?}: {e}"))?;
        println!("corner {at:?}: piece volume {:.9}, {} faces, {:?}",cad_kernel::props::volume(&fill.piece),
            fill.piece.faces().len(),clock.elapsed());
        filled = combined(&filled,&fill.piece,Op::Union,0.).map_err(|e| format!("{e:?}"))?;
    }
    let area: f64 = filled.faces().iter().map(|f| cad_kernel::props::area(&filled,f)).sum();
    println!("filled: volume {:.9}, area {:.9}, check {:?}",cad_kernel::props::volume(&filled),area,
        filled.check(tol).err());
    Ok(())
}
