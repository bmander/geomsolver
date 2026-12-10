//! **A carried section's side is its continuation's** (`Blend::side`): a section screwed or slid
//! is read by its distance to the surface the carry makes of it, not to the finite patch — so the
//! side has no jump where the patch's nearest point changes edge, and its zero set is the surface
//! continued past either end of the run, and past either end of a line section, which runs on.
//! The distance is read in the carry's invariants (a screw's radius and height less its lead's
//! share of the angle, modulo the pitch; a slide's section plane), one foot on the section, then
//! the point carried level with the one read.
use cad_kernel::blend::Blend;
use cad_kernel::geom::{Carry,Curve,DefinedSurface,Frame,Surface,V};
use std::sync::Arc;

fn unit(v: V) -> V { let n = (v[0]*v[0]+v[1]*v[1]+v[2]*v[2]).sqrt(); [v[0]/n,v[1]/n,v[2]/n] }
fn cross(a: V,b: V) -> V { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }
fn along(x: V,d: f64,n: V) -> V { [x[0]+d*n[0],x[1]+d*n[1],x[2]+d*n[2]] }

/// A tapered thread's flank: a line off the axis screwed through less than half a turn; a screw
/// with no advance; a line slid.
fn carried() -> Vec<(&'static str,Arc<Blend>)> {
    let line = Curve::Line {p:[2.,0.,0.],d:unit([0.4,0.1,0.9])};
    let screw = |angle: f64,advance: f64| Carry::Screw {center:[0.3,-0.2,0.],axis:unit([0.,0.1,1.]),angle,advance};
    vec![
        ("a line screwed",Arc::new(Blend::of(line.clone(),[0.,1.5],line.clone(),[0.,1.5],screw(2.5,3.),false))),
        ("a line turned",Arc::new(Blend::of(line.clone(),[0.,1.5],line.clone(),[0.,1.5],screw(1.2,0.),false))),
        ("a line slid",Arc::new(Blend::of(line.clone(),[0.,1.5],line,[0.,1.5],Carry::Line {delta:[0.5,1.,-0.2]},false))),
    ]
}

#[test]
fn the_continued_surface_is_the_zero_set_and_the_side_its_normal_distance() {
    for (what,blend) in carried() {
        let surface = Surface::Defined(Frame::WORLD,DefinedSurface::of_shared(blend.clone()));
        // within the section and past either end of the line, which runs on
        for &u in &[-0.25,0.1,0.35,0.6,0.9,1.3] {
            // inside the run and past either end of it
            for &v in &[-0.6,-0.1,0.,0.3,0.5,0.8,1.,1.2,1.7] {
                let (x,su,sv) = blend.d1([u,v]);
                let n = unit(cross(su,sv));
                let (d,g) = blend.side(x).unwrap_or_else(|| panic!("{what}: no side at ({u}, {v})"));
                assert!(d.abs() < 1e-9,"{what}: the surface's own point at ({u}, {v}) is {d} off it");
                assert!(g[0]*n[0]+g[1]*n[1]+g[2]*n[2] > 1.-1e-9,"{what}: the side's normal at ({u}, {v})");
                // the surface's implicit is this side, not the patch's
                assert!(surface.implicit(x).abs() < 1e-9,"{what}: the implicit at ({u}, {v})");
                for &off in &[-0.05,-1e-3,1e-3,0.05] {
                    let (d,_) = blend.side(along(x,off,n)).unwrap();
                    assert!((d-off).abs() <= 0.05*off.abs(),"{what}: {off} along the normal at ({u}, {v}) read as {d}");
                }
            }
        }
    }
}

#[test]
fn the_side_is_continuous_past_the_patch_edges() {
    for (what,blend) in carried() {
        // a walk off the surface across the run's end, v = 1, and back across its start, v = 0
        let u = 0.45;
        let samples: Vec<f64> = (0..=400).map(|k| {
            let v = -0.5+2.*k as f64/400.;
            let (x,su,sv) = blend.d1([u,v]);
            blend.side(along(x,0.08,unit(cross(su,sv)))).unwrap().0
        }).collect();
        let worst = samples.windows(2).map(|w| (w[1]-w[0]).abs()).fold(0.,f64::max);
        assert!(worst < 1e-3,"{what}: the side jumps by {worst} along a walk across the patch's edges");
        assert!(samples.iter().all(|&d| (d-0.08).abs() < 0.01),"{what}: the side off the continued surface");
    }
}
