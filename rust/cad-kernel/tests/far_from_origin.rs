//! **A solid is the same wherever it stands** (#1002): moving every input by one step decides
//! nothing the kernel reads but the rounding of its coordinates. The issue's blade (a face family
//! along a line) united with its hub, built at the origin and refused a metre from it; every kind
//! of solid the kernel builds cut where it stands 10 to 100 000 times its size from the origin, to
//! the volume it is cut to at it; a point of a patch its own foot wherever the patch stands; and
//! every kind of surface enclosed as closely far from the origin as at it.
//!
//! Three readings measured a patch by where it stood (`geom::NEAR`, `enclose`'s `lift` and the
//! blend's point): how near its point a foot found from the last one is to be taken for the
//! nearest, as a part of the point's distance from the origin; a rational spline's quotient, each
//! term read from the origin; and a blend's point between its sections, alike.
use crate::enclosures::surfaces;
use cad_kernel::enclose::Enclosed;
use cad_kernel::boolean::{boolean,Op};
use cad_kernel::build::{cone,prism,disc};
use cad_kernel::geom::{Rigid,Surface};
use cad_kernel::props::volume;
use cad_kernel::step::{write,Fit};
use cad_kernel::step_read::read;
use cad_kernel::util::interval::Iv;
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::norm;

/// **A surface is enclosed as closely far from the origin as at it** (#1002): every kind of
/// surface (`enclosures`' own), where it is and moved 30 000 out, over the same random boxes of
/// its parameters — each sample of its point and partials inside its enclosure there too, and the
/// enclosure's point and rates no wider than at the origin but by the rounding of coordinates that
/// far out. A rational net's rates (`A' − P W'`, each term read from the origin) and a blend's point
/// (`(1 − v) A + v B`) were as wide as the distance times the box.
#[test]
fn a_surface_is_enclosed_as_closely_far_from_the_origin_as_at_it() {
    let far = [3e4,-1e4,2e4];
    let out = Rigid {t:far,..Rigid::identity()};
    // what rounding coordinates that far out may widen an enclosure by: a part in 10¹⁰ of them
    let rounding = 1e-10*norm(far);
    let mut rng = Rng::new(1002);
    for (what,s,[du,dv]) in surfaces() {
        // (an offset's enclosure says nothing, anywhere)
        if matches!(s,Surface::Offset(..)) { continue }
        let moved = s.moved(&out);
        for _ in 0..40 {
            let x = [rng.uniform(du[0],du[1]),rng.uniform(dv[0],dv[1])];
            let w = [(du[1]-du[0])*rng.uniform(0.,1.).powi(3),(dv[1]-dv[0])*rng.uniform(0.,1.).powi(3)];
            let (u,v) = ([x[0],(x[0]+w[0]).min(du[1])],[x[1],(x[1]+w[1]).min(dv[1])]);
            let (near,there) = (s.enclose([u,v]),moved.enclose([u,v]));
            assert!(near.bounded() && there.bounded(),"{what} over {u:?} × {v:?}: no enclosure");
            for i in 0..=4 { for j in 0..=4 {
                let uv = [u[0]+(u[1]-u[0])*i as f64/4.,v[0]+(v[1]-v[0])*j as f64/4.];
                let (p,su,sv) = moved.d1(uv);
                let held = |iv: Iv,x: f64| iv.lo()-rounding <= x && x <= iv.hi()+rounding;
                assert!((0..3).all(|c| held(there.at[c],p[c]) && held(there.d[0][c],su[c]) && held(there.d[1][c],sv[c])),
                    "{what}, moved, over {u:?} × {v:?} at {uv:?}: {p:?} {su:?} {sv:?} outside {there:?}");
            } }
            let width = |iv: Iv| iv.hi()-iv.lo();
            for c in 0..3 {
                for (which,a,b) in [("point",near.at[c],there.at[c]),("rate along u",near.d[0][c],there.d[0][c]),("rate along v",near.d[1][c],there.d[1][c])] {
                    assert!(width(b) <= 1.01*width(a)+rounding,"{what} over {u:?} × {v:?}: its {which} enclosed {:e} wide at the origin and {:e} moved",
                        width(a),width(b));
                }
            }
        }
    }
}

/// **A solid whose faces do not quite meet measures the same wherever it stands** (#993): a rod's
/// half, its wall's radius written a hundred-thousandth of a millimetre large beside the circles it
/// ends on, read from its file and moved. The gap has a net area, and measured about the world's
/// origin its volume ran with the distance: from a hundred millimetres off to a hundred metres it is
/// one number, and beside the origin the same within the gap's area times the rod's own size.
#[test]
fn a_solid_closing_to_its_files_tolerance_measures_the_same_anywhere() {
    let rod = cone([0.; 3],[0.,0.,1.],5.,5.,4.).unwrap();
    let half = prism(&disc([-20.,0.,2.],[1.,0.,0.],15.),0.,20.).unwrap();
    let text = write(&boolean(&rod,&half,Op::Common,1e-9).unwrap(),"half",1e-7,Fit::Exact).unwrap();
    let at = text.find("CYLINDRICAL_SURFACE(").unwrap();
    let r = at+text[at..].find("5.0)").unwrap();
    let loose = format!("{}5.00001){}",&text[..r],&text[r+4..]);
    let b = &read(&loose).unwrap()[0].brep;
    let at = |off: [f64;3]| volume(&b.moved(&Rigid {r:Rigid::identity().r,t:off}));
    let (here,far) = (volume(b),at([1e3,0.,0.]));
    for off in [[1e2,0.,0.],[0.,-1e3,1e3],[1e4,1e4,0.],[0.,1e5,0.]] {
        let there = at(off);
        assert!((there-far).abs() <= 1e-9*far,"{off:?}: {there} against {far}");
    }
    assert!((here-far).abs() <= 4e-5*10.,"beside the origin {here}, far off {far}");
}
