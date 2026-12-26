//! **A solid is the same bits on a machine of any number of cores**: built as on one of 1, 2, 3, 4
//! and 8 (`util::par::as_if`, whatever this one has) and on a worker of a parallel map, where the
//! kernel reads its own maps serially, as the page does. Each solid reads another part of what it
//! does on the cores: a Boolean's traced meetings, the faces' pieces, a hollow's slabs, rounds
//! rolled together, a sweep's coverage, the measures and the mesh.
use crate::brep::block;
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{ellipsoid,sphere,torus};
use cad_kernel::geom::tolerance;
use cad_kernel::swept::coverage::{sweep,Resolution};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::Trajectory;
use cad_kernel::util::par::{as_if,indices,threads};

/// Every number a solid is read by: its vertices, nine points along each edge, its volume and its
/// mesh, and its STEP file, which states its curves and surfaces.
fn bits(b: &Brep) -> (Vec<u64>,String) {
    let mut out: Vec<f64> = b.vertices().iter().flat_map(|v| v.p).collect();
    for e in b.edges() { for k in 0..=8 { out.extend(e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,b.vertices())) } }
    out.push(cad_kernel::props::volume(b));
    let m = cad_kernel::mesh::mesh(b,2e-3*b.size(),0.3).unwrap();
    out.extend(m.pts.iter().flatten());
    let step = cad_kernel::step::write(b,"any",tolerance(b.size()),cad_kernel::step::Fit::Exact).unwrap();
    let body = step.split("DATA;").nth(1).expect("a data section").to_string();
    (out.iter().map(|x| x.to_bits()).collect(),body)
}

fn same_on_any(what: &str,make: impl Fn() -> Brep + Sync) {
    let read = || bits(&make());
    let one = as_if(1,|| { assert_eq!(threads(),1); read() });
    let hold = |on: &str,got: (Vec<u64>,String)| {
        let apart = one.0.iter().zip(&got.0).filter(|(a,b)| a != b).count();
        assert!(one.0.len() == got.0.len() && apart == 0,"{what} on {on}: {apart} of {} numbers differ from one core's ({})",one.0.len(),got.0.len());
        assert!(one.1 == got.1,"{what} on {on}: another STEP file");
    };
    for n in [2,3,4,8] { hold(&format!("{n} cores"),as_if(n,|| { assert_eq!(threads(),n); read() })); }
    let inside = as_if(4,|| indices(2,|_| { assert_eq!(threads(),1); read() }));
    for got in inside { hold("a worker",got); }
}

#[test]
fn a_run_of_traced_booleans_is_the_same_on_any_number_of_cores() {
    same_on_any("a block less an ellipsoid, a torus and a ball",|| {
        let tools = [ellipsoid([1.,0.5,5.],[0.2,0.1,1.],[1.,0.,0.],[3.,2.,4.]).unwrap(),
            torus([4.,3.,5.],[0.3,1.,0.2],2.5,0.8).unwrap(),sphere([-3.,-2.5,5.],[0.,0.,1.],2.2).unwrap()];
        tools.iter().fold(block([-5.,-4.,0.],[5.,4.,5.]),|b,t| combined(&b,t,Op::Cut,0.).unwrap())
    });
    same_on_any("two crossed tori",|| {
        combined(&torus([0.;3],[0.,0.,1.],4.,1.).unwrap(),&torus([1.,0.5,0.2],[1.,0.2,0.3],4.,1.2).unwrap(),Op::Union,0.).unwrap()
    });
}

#[test]
fn a_hollow_and_rounds_are_the_same_on_any_number_of_cores() {
    use cad_kernel::offset::{hollow,Join};
    same_on_any("a frustum of sheets hollowed through its head",|| {
        hollow(&crate::brep_offset::frustum(4.,[true;4]),&[1],1.,Join::Round).unwrap()
    });
    same_on_any("a block rounded all over",|| {
        let b = block([0.;3],[12.,7.,4.]);
        let all: Vec<usize> = (0..b.edges().len()).collect();
        cad_kernel::rounds::rounded(&b,&all,1.5,tolerance(b.size())).unwrap()
    });
}

/// The hits of the sweep's prisms on a ray are taken in the order of its steps, however many
/// threads share them: the block's faces, moved along themselves, hit it at one height again and
/// again. (No sweep tried was read otherwise by the order the shares were joined in before; the
/// rule is held, not a fault shown.)
#[test]
fn a_sweeps_coverage_is_the_same_on_any_number_of_cores() {
    same_on_any("a block carried out and round",|| {
        let path = Trajectory::bezier_tumble([0.;3],[[0.;3],[2.,0.,0.],[3.,1.,0.],[4.,1.,0.]],[0.,0.,0.6]).unwrap();
        sweep(&block([-1.;3],[1.;3]),&path,[0.,1.],Resolution {sag:0.01,intervals:12,pitch:0.1,stride:4}).unwrap()
    });
}
