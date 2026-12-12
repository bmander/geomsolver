//! **A wall's fold, solved as a curve** (#1121 §1, `swept::fold`): where a contact wall's map from
//! its parameters is singular, its edge of regression — `{g = 0, F″ = 0}` over the wall's `(u, s)`.
use crate::swept_rings::polygon;
use cad_kernel::build::{kept,tapered};
use cad_kernel::family::Sheet;
use cad_kernel::geom::SurfaceDefinition;
use cad_kernel::swept::fold::SOLVED;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::space::{cross,distance,norm};
use std::f64::consts::{FRAC_PI_2,TAU};

/// brep-bench's tapered thread (`swept/tapered-thread-turned-once-in-mesh`): a rack's trapezoid on
/// a cone of 5° about the line through (0, 30, 6) along x, its flanks 20° from square to the axis,
/// a lead of 2π, cut off at x = 30 and 40.
pub(crate) fn thread() -> Brep {
    let at = [0.,30.,6.];
    let (tan5,tan20) = (5f64.to_radians().tan(),20f64.to_radians().tan());
    let (from,to) = (30.,40.);
    let w = |u: f64| FRAC_PI_2-u*tan20;
    let (s0,s1) = (from-TAU/2.-FRAC_PI_2-1.,to+TAU/2.+FRAC_PI_2+1.);
    let corner = |u: f64,side: f64| {
        let x = s0+side*w(u);
        let r = 6.+x*tan5+u;
        [at[0]+x,at[1]+r*s0.cos(),at[2]+r*s0.sin()]
    };
    let section = polygon(&[corner(-2.5,-1.),corner(2.5,-1.),corner(2.5,1.),corner(-2.5,1.)]);
    let thread = tapered(&section,at,[1.,0.,0.],s1-s0,s1-s0,5f64.to_radians()).unwrap();
    let thread = kept(&thread,[at[0]+from,0.,0.],[1.,0.,0.],0.).unwrap();
    kept(&thread,[at[0]+to,0.,0.],[-1.,0.,0.],0.).unwrap()
}

/// The worm's motion seen from its gear: a turn about the worm's axis, and a thirtieth of it the
/// other way about z.
pub(crate) fn in_mesh() -> Trajectory {
    let worm = Trajectory::Twist(Screw {origin:[0.,30.,6.],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1./30.,advance:0.});
    Trajectory::Relative {source:Box::new(worm),observer:Box::new(gear)}
}

/// How near the wall's map is to singular at `uv`: the sine of the angle between `W_u` and `W_s`.
fn singular(w: &Sheet,uv: [f64;2]) -> f64 {
    let (_,wu,ws) = SurfaceDefinition::d1(w,uv);
    norm(cross(wu,ws))/(norm(wu)*norm(ws))
}

/// **Each fold point solves both equations to the rounding, lies on its wall, and is where the
/// wall's map is singular**: the tapered thread in mesh over 0.3 rad folds each wall of its flank
/// along the roll. At each point `g`, over the size of its terms, and `F″`, over the size of its,
/// are nought within `SOLVED` (1e-12); the point is the wall's own at its `(u, s)`; and there — what
/// the fold's solve never reads — `W_u` and `W_s` stand parallel, an edge of regression, within a
/// thousandth of the angle between them a twentieth of the wall's width either side of it. The
/// fold runs the whole roll, from rim to rim, and its laid curve passes through every point.
#[test]
fn a_walls_fold_is_solved_as_a_curve() {
    let tool = thread();
    let path = in_mesh();
    let tol = cad_kernel::geom::tolerance(tool.size());
    let walls = cad_kernel::swept::strips::folds(&tool,&path,[0.,0.3],tol).unwrap();
    let folded: Vec<_> = walls.iter().filter(|(_,f)| !f.is_empty()).collect();
    assert_eq!(folded.len(),4,"the four walls of the thread's flank fold");
    for (w,folds) in folded {
        assert_eq!(folds.len(),1,"one fold a wall");
        let fold = &folds[0];
        let [a,b] = w.span();
        let (first,last) = (fold.points[0].us,fold.points[fold.points.len()-1].us);
        assert!(first[1] <= a+1e-9 && last[1] >= b-1e-9,"the fold runs the roll: {first:?} to {last:?}");
        let curve = fold.curve.as_ref().expect("the fold laid");
        for (p,t) in fold.points.iter().zip(fold.run()) {
            assert!(p.value.abs() <= SOLVED && p.contact.abs() <= SOLVED,"solved at {:?}: F″ {:.1e}, g {:.1e}",p.us,p.value,p.contact);
            assert!(distance(SurfaceDefinition::d1(&**w,p.us).0,p.x) <= 1e-9*tool.size(),"on its wall at {:?}",p.us);
            assert!(distance(curve.point(t),p.x) <= 1e-12*tool.size(),"its curve through it at {:?}",p.us);
            let off = [-0.05,0.05].map(|d| singular(&**w,[(p.us[0]+d).clamp(0.,1.),p.us[1]]));
            assert!(singular(&**w,p.us) <= 1e-3*off[0].min(off[1]),"singular at {:?}: {:.1e} against {off:?}",p.us,singular(&**w,p.us));
        }
    }
}

/// **The thread's flank read in series holds it** (`jets`, #1121 §1): each face of the tapered
/// thread that is a blend between trochoids (`Blend` over `Trochoid`, carried by a screw), its
/// series over boxes of three sizes holds its point and first partials, and its second partials
/// differenced (`series::encloses`).
#[test]
fn the_threads_flank_read_in_series_holds_it() {
    let tool = thread();
    let mut read = 0;
    for (i,f) in tool.faces().iter().enumerate() {
        let cad_kernel::geom::Surface::Defined(..) = f.surface else { continue };
        for w in [0.5,0.1,0.01] {
            let bx = [[0.3,0.3+w],[0.4,0.4+w]];
            crate::series::encloses(&format!("face {i}"),&|u,v| cad_kernel::jets::surface(&f.surface,u,v),&|u,v| f.surface.d1([u,v]),bx);
        }
        read += 1;
    }
    assert!(read >= 4,"the flank's blends read: {read}");
}
