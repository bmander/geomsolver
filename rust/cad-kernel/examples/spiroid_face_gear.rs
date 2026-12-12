//! A resolution-controlled cut of the 30-tooth BRepBench spiroid gear.
//! cargo run --release -p cad-kernel --example spiroid_face_gear -- gear.step 1.1
//! Spacing is in mm. A fit at this scale can round tooth tips and roots.
#[path = "support/worm.rs"]
mod worm;
use cad_kernel::{build::{Profile,ProfileEdge,revolve},geom,props,step,sweeps,topo::Brep};
use std::f64::consts::TAU;

pub fn inputs() -> Result<(Brep,Brep,cad_kernel::Trajectory,[f64;2]),String> {
    let p = [[40.,0.,-9.],[52.,0.,-9.],[52.,0.,-1.7],[40.,0.,-0.3]];
    let edges = (0..4).map(|i| ProfileEdge::Line {a:p[i],b:p[(i+1)%4]}).collect();
    let section = Profile {origin:p[0],normal:[0.,-1.,0.],loops:vec![edges],names:Vec::new()};
    let ring = revolve(&section,[0.;3],[0.,0.,1.],TAU)?;
    let case = worm::Worm {axial:[0.,52.],..Default::default()};
    let tool = case.tool()?;
    Ok((ring,tool,case.motion(),[0.,TAU/case.ratio]))
}

pub fn build(spacing: f64) -> Result<Brep,String> {
    let (ring,tool,path,roll) = inputs()?;
    sweeps::fitted_cut(&ring,&tool,&path,roll,spacing,geom::tolerance(ring.size()))
        .map_err(|e| format!("{e:?}"))
}

fn main() -> Result<(),String> {
    let mut args = std::env::args().skip(1);
    let file = args.next();
    let spacing = args.next().map(|s| s.parse::<f64>()).transpose().map_err(|e| e.to_string())?.unwrap_or(1.1);
    let body = build(spacing)?;
    let tol = geom::tolerance(body.size());
    body.check(tol)?;
    println!("{} faces, volume {:.6} mm³",body.faces().len(),props::volume(&body));
    if let Some(file) = file {
        let step = step::write(&body,"Spiroid face gear",tol,step::Fit::Exact)?;
        std::fs::write(file,step).map_err(|e| e.to_string())?;
    }
    Ok(())
}
