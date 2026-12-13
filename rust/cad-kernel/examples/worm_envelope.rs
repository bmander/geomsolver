//! Construct the analytical contact of the tapered worm on one turn.
//! Run with an optional CSV path to inspect contact points. Only the
//! diagnostic uses a grid. The constructed sheets are independent of it.
#[path = "support/worm.rs"]
mod worm;
use cad_kernel::{Located,tolerance,sweeps::{sweep_surface,GlobalTrim,Visibility}};
use cad_kernel::swept::member::{Solid,Swept};
use cad_kernel::util::space::{add,dot,scale};
use std::f64::consts::TAU;
use std::io::{BufWriter,Write};

fn main() -> Result<(),Box<dyn std::error::Error>> {
    let worm = worm::Worm::default();
    let tool = worm.tool()?;
    let path = worm.motion();
    let roll = [0.,TAU];
    let located = Located::new(&tool,tolerance(tool.size()));
    let mut out = std::env::args().nth(1).map(std::fs::File::create).transpose()?.map(BufWriter::new);
    if let Some(w) = &mut out { writeln!(w,"face,u,v,t,x,y,z,signed_area_ratio,outward_gap_acceleration,outward_probe,global_trim,covering_time")? }
    let trim = GlobalTrim::new(&tool,roll)?;
    let mut global = [0usize;3];
    let solid = Solid::new(&tool,0.02,1.)?;
    let swept = Swept::new(&solid,&path,roll);
    let mut charts = [0usize;3];
    let mut counts = [0usize;3];
    let mut buried = 0;
    let mut worst = 0f64;
    for (i,f) in tool.faces().iter().enumerate() {
        let [lo,hi] = located.parameter_box(i);
        let domain = [0,1].map(|k| [lo[k],hi[k]]);
        let contact = sweep_surface(&f.surface,&path,domain,roll,4096)?;
        if !contact.unresolved.is_empty() {
            return Err(format!("face {i} has {} unresolved boxes",contact.unresolved.len()).into())
        }
        for sheet in contact.sheets {
            charts[3-sheet.parameters().iter().sum::<usize>()] += 1;
            if sheet.locally_buried(f.reversed) { buried += 1 }
            let grid = if out.is_some() { 8 } else { 1 };
            for a in 0..grid { for b in 0..grid {
                let uv = [0,1].map(|k| {
                    let [l,h] = sheet.domain()[k];
                    l+(h-l)*([a,b][k] as f64+0.5)/grid as f64
                });
                let Some((q,visibility)) = trim.at(i,&sheet,uv)? else { continue };
                let [u,v,t] = q.uvt;
                if !located.holds_parameters(i,[u,v]) { continue }
                let speed = path.at(t)?.velocity(f.surface.point([u,v]));
                worst = worst.max(dot(q.normal,speed).abs());
                // A point one micron along the source's outward normal.
                // This illustrates possible burial. It is a finite offset
                // test, never a decision to keep or discard a whole chart.
                let p = add(q.point,scale(q.normal,if f.reversed { -0.001 } else { 0.001 }));
                let side = match swept.band_clearance(p,0.).map_err(|e| format!("{e:?}"))? {
                    Some(false) => 0,Some(true) => 1,None => 2,
                };
                counts[side] += 1;
                let (decision,at) = match visibility {
                    Visibility::Exposed => (0,None),
                    Visibility::Buried {at} => (1,Some(at)),
                    Visibility::Unresolved => (2,None),
                };
                global[decision] += 1;
                if let Some(w) = &mut out {
                    let [x,y,z] = q.point;
                    let label = ["outside","inside","unresolved"][side];
                    let gap = if f.reversed { -q.gap_acceleration } else { q.gap_acceleration };
                    let verdict = ["exposed","buried","unresolved"][decision];
                    let time = at.map_or_else(String::new,|s| s.to_string());
                    writeln!(w,"{i},{u},{v},{t},{x},{y},{z},{},{gap},{label},{verdict},{time}",q.area_ratio)?;
                }
            } }
        }
    }
    if let Some(w) = &mut out { w.flush()? }
    println!("{} faces, charts solving for [u,v,t] {charts:?}, no unresolved boxes",tool.faces().len());
    println!("{buried} charts have strictly negative outward gap acceleration throughout");
    println!("Global trim [exposed,buried,unresolved] {global:?}");
    println!("Outward probes [outside,inside,unresolved] {counts:?}, peak normal speed {worst:e}");
    Ok(())
}
