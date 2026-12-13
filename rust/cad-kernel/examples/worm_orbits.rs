//! Construct the tapered worm sweep in observer coordinates. The
//! optional PLY is a display of the boundary, independent of the
//! equations used for sections and membership.
#[path = "support/worm.rs"]
mod worm;
use cad_kernel::{KernelError,sweeps::{BandSweep,OrbitEnd,Generator}};
use std::io::{BufWriter,Write};
use std::f64::consts::TAU;

fn sample(s: &BandSweep,n: usize,draw: bool) -> Result<(Vec<u8>,f64),KernelError> {
    let [[a,b],[c,d]] = s.domain();
    let dr = (b-a)/n as f64;
    let dz = (d-c)/n as f64;
    let step = dr.min(dz);
    let rows = cad_kernel::util::par::indices(n,|i| {
        let mut points = Vec::<u8>::new();
        let mut area = 0.;
        let mut plot = |q: OrbitEnd,wall: bool| {
            let Some(normal) = q.normal else { return };
            for x in q.point.into_iter().chain(normal) { points.extend((x as f32).to_le_bytes()) }
            let color = match (q.generator,wall) {
                (Generator::Pose {..},_) => [243,169,85],
                (Generator::Edge {..},false) => [87,188,191],
                (Generator::Edge {..},true) => [112,168,232],
                (Generator::Contact {..},_) => [132,215,149],
            };
            points.extend(color);
        };
        let z = c+dz*(0.5+i as f64);
        for j in 0..n {
            let r = a+dr*(0.5+j as f64);
            let mut refine = [1usize;2];
            for arc in s.section(r,z)? {
                area += r*(arc.end.angle-arc.start.angle);
                if draw {
                    for q in [arc.start,arc.end] {
                        plot(q,false);
                        // Near an orbit tangent to a surface, its
                        // graph is steep. Sample along the direction
                        // of greatest stretch for display only.
                        if let Some(d) = s.derivatives(&q) {
                            let size = d.map(cad_kernel::space::norm);
                            let k = usize::from(size[1] > size[0]);
                            refine[k] = refine[k].max((size[k]/1.8).ceil().min(48.) as usize);
                        }
                    }
                }
            }
            for (k,m) in refine.into_iter().enumerate() {
                for l in 1..m {
                    let shift = if l*2 <= m { l as f64/m as f64 } else { l as f64/m as f64-1. };
                    let (x,y) = if k == 0 { (r+dr*shift,z) } else { (r,z+dz*shift) };
                    for arc in s.section(x,y)? {
                        for q in [arc.start,arc.end] {
                            if s.derivatives(&q).is_some_and(|d| cad_kernel::space::norm(d[k]) > 1.5) {
                                plot(q,false);
                            }
                        }
                    }
                }
            }
        }
        if draw {
            for j in 0..4 {
                let u = (i as f64+(j as f64+0.5)/4.)/n as f64;
                for wall in s.walls(u)? {
                    let [l,h] = wall.angles;
                    let (_,d) = wall.at(l).unwrap();
                    let m = ((h-l)*cad_kernel::space::norm(d[1])/step).ceil() as usize;
                    for k in 0..=m {
                        let angle = (l+(h-l)*k as f64/m as f64).min(h);
                        plot(wall.at(angle).unwrap().0,true);
                    }
                }
            }
        }
        Ok::<_,KernelError>((points,area*dr*dz))
    });
    let mut points = Vec::new();
    let mut volume = 0.;
    for row in rows {
        let (mut cloud,v) = row?;
        volume += v;
        points.append(&mut cloud);
    }
    Ok((points,volume))
}

fn main() -> Result<(),Box<dyn std::error::Error>> {
    let w = worm::Worm::default();
    let tool = w.tool()?;
    let start = std::time::Instant::now();
    let s = BandSweep::new(&tool,&w.motion(),[0.,TAU])?;
    println!("Constructed in {:?}",start.elapsed());
    let file = std::env::args().nth(1);
    let n = std::env::args().nth(2).map(|s| s.parse::<usize>()).transpose()?.unwrap_or(320);
    if n == 0 { return Err("sample count must be positive".into()) }
    let (points,volume) = sample(&s,n,file.is_some())?;
    println!("{n} × {n} orbit quadrature, volume ≈ {volume:.6} mm³ in {:?}",start.elapsed());
    if let Some(file) = file {
        let mut out = BufWriter::new(std::fs::File::create(file)?);
        writeln!(out,"ply\nformat binary_little_endian 1.0\nelement vertex {}",points.len()/27)?;
        for k in ["x","y","z","nx","ny","nz"] { writeln!(out,"property float {k}")? }
        for k in ["red","green","blue"] { writeln!(out,"property uchar {k}")? }
        writeln!(out,"end_header")?;
        out.write_all(&points)?;
        out.flush()?;
    }
    Ok(())
}
