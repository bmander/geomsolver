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
use cad_kernel::props::{moments_within,volume};
use cad_kernel::step::{write,Fit};
use cad_kernel::step_read::read;
use cad_kernel::util::interval::Iv;
use cad_kernel::util::rng::Rng;
use cad_kernel::topo::{Brep,EdgeId,FaceId,Pcurve};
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

/// A rod's half, 4 long, whose wall's radius its file writes as `wall` beside end circles of 5.
fn parted(wall: &str) -> Brep {
    let rod = cone([0.; 3],[0.,0.,1.],5.,5.,4.).unwrap();
    let half = prism(&disc([-20.,0.,2.],[1.,0.,0.],15.),0.,20.).unwrap();
    let text = write(&boolean(&rod,&half,Op::Common,1e-9).unwrap(),"half",1e-7,Fit::Exact).unwrap();
    let at = text.find("CYLINDRICAL_SURFACE(").unwrap();
    let r = at+text[at..].find("5.0)").unwrap();
    read(&format!("{}{wall}){}",&text[..r],&text[r+4..])).unwrap().remove(0).brep
}

/// **A solid whose faces do not quite meet has one volume** (#993): the wall's own, `½ π r² · 4`
/// with the wall's radius and not its circles', the gap closed by flat rings at its ends. It is
/// read so beside the origin and a hundred metres off, and by its moments as by its flux, with what
/// the gap can hide beside it: nothing where the file's faces meet.
#[test]
fn a_solid_whose_faces_part_measures_one_volume() {
    let want = [true,true,true,true,true,true,true,true,true,true];
    for (wall,r,hides) in [("5.0",5.,0.),("5.0001",5.0001,1e-5),("5.001",5.001,1e-3)] {
        let b = parted(wall);
        let v = 2.*std::f64::consts::PI*r*r;
        for off in [[0.;3],[1e2,0.,0.],[0.,-1e3,1e3],[1e4,1e4,0.],[0.,1e5,0.]] {
            let there = volume(&b.moved(&Rigid {r:Rigid::identity().r,t:off}));
            assert!((there-v).abs() <= 1e-9*v,"{wall} at {off:?}: {there} against {v}");
        }
        for c in [[0.;3],[2.5,0.,2.],[-7.,3.,1.]] {
            let (m,e) = moments_within(&b,c,5.,want);
            assert!((m[0]-v).abs() <= 1e-9*v,"{wall} about {c:?}: {} against {v}",m[0]);
            // the middle along the rod's axis, by symmetry
            assert!((m[3]/m[0]-(2.-c[2])/5.).abs() <= 1e-9,"{wall} about {c:?}: {}",m[3]/m[0]);
            assert!(if hides == 0. { e == [0.;10] } else { e[0] > 0. && e[0] < hides },"{wall}: ± {e:?}");
        }
    }
}

/// A block ten each way with a corner at `at`, the three edges there each ending `short` of it: at
/// that corner no two of a face's edges meet, and their vertex stands off both.
fn short_of_a_corner(at: [f64;3],short: f64) -> Brep {
    let whole = cad_kernel::block([0.;3],[10.;3]).unwrap();
    let mut ed = whole.clone().edit();
    let mut cut = Vec::new();
    for (i,e) in whole.edges().iter().enumerate() {
        let Some(k) = e.v.iter().position(|v| whole.vertices()[v.index()].p == at) else { continue };
        let mut t = e.t;
        t[k] += if k == 0 { short } else { -short };
        ed.replace_edge(EdgeId::new(i),e.curve.clone(),t,e.v);
        cut.push((i,t));
    }
    assert_eq!(cut.len(),3);
    for (i,f) in whole.faces().iter().enumerate() {
        let mut f = f.clone();
        for c in f.loops.iter_mut().flatten() {
            let Some((e,t)) = cut.iter().find(|(e,_)| *e == c.edge.index()) else { continue };
            let [a,b] = t.map(|t| f.surface.inverse(whole.edges()[*e].point(t,whole.vertices())));
            c.pcurve = Pcurve::Inverse {a,b};
        }
        ed.set_face(FaceId::new(i),f);
    }
    ed.measure_tolerances();
    ed.finish()
}

/// **A corner its edges stop short of is closed out to its vertex** (#993): the block whole,
/// wherever it stands and whichever corner is short. Its triangles turned as the face's loop runs,
/// and not as its strips do, the corner's gap was counted twice instead of closed: at a tenth of a
/// millimetre, 0.1 mm³ under the block.
#[test]
fn a_corner_its_edges_stop_short_of_is_closed_to_its_vertex() {
    for at in [[10.;3],[0.;3],[10.,0.,10.]] { for short in [1e-3,0.1] {
        let b = short_of_a_corner(at,short);
        for off in [[0.;3],[1e3,0.,0.],[0.,-1e3,1e3]] {
            let there = volume(&b.moved(&Rigid {r:Rigid::identity().r,t:off}));
            assert!((there-1e3).abs() <= 1e-9,"{at:?} short by {short} at {off:?}: {there}");
        }
        for c in [[0.;3],[5.;3],[-7.,3.,1.]] {
            let (m,e) = moments_within(&b,c,10.,[true;10]);
            assert!((m[0]-1e3).abs() <= 1e-9,"{at:?} short by {short} about {c:?}: {}",m[0]);
            for k in 0..3 { assert!((m[1+k]/m[0]-(5.-c[k])/10.).abs() <= 1e-12,"{at:?} short by {short} about {c:?}: {m:?}"); }
            // (three edges' ends and a ball at the corner, as wide as they fall short, and more than nothing)
            assert!(e[0] > 0. && e[0] < 20.*short.powi(3),"{at:?} short by {short}: ± {}",e[0]);
        }
    }}
}
