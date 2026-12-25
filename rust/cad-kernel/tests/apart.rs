//! **The proved gap between two solids** (#61, `apart`): never more than the distance their closed
//! forms give, and near it; nought where they meet; and none where a face has no proved bound.
use cad_kernel::apart::{faces_gap,gap};
use cad_kernel::facets::strays;
use cad_kernel::mesh::Mesh;
use cad_kernel::topo::Brep;
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{add,cross,dot,norm,scale,sub};
use cad_kernel::{disc,prism,sphere,square,torus};

type V = [f64;3];

fn proved(a: &Brep,b: &Brep,bar: f64) -> f64 {
    let (a,b) = (strays(a,bar,0.35).unwrap(),strays(b,bar,0.35).unwrap());
    faces_gap((&a.0,&a.1),(&b.0,&b.1)).unwrap()
}

/// The proof at a coarse mesh and a fine one: never past the closed form `true_gap`, and short of it
/// by no more than a few of the bar it was meshed to.
fn held(what: &str,a: &Brep,b: &Brep,true_gap: f64) {
    for bar in [0.05,0.002] {
        let d = proved(a,b,bar);
        println!("{what} at {bar}: {d} proved of {true_gap}");
        assert!(d <= true_gap,"{what} at {bar}: {d} proved, {true_gap} apart");
        assert!(d >= true_gap-4.*bar,"{what} at {bar}: {d} proved, {true_gap} apart");
    }
}

/// **The proved gap is under the closed form and near it**: two balls, a pin beside a plate's face, two
/// pins askew, and a ball inside a ring's hole; each pair turned to no axis of the drawing.
#[test]
fn a_proved_gap_is_under_its_closed_form_and_near_it() {
    let mut rng = Rng::new(61);
    for _ in 0..3 {
        let mut unit = || { let v: V = std::array::from_fn(|_| rng.uniform(-1.,1.)); scale(v,1./norm(v)) };
        let (n,w) = (unit(),unit());
        let o = scale(w,3.);
        let u = { let c = cross(n,w); scale(c,1./norm(c)) };
        held("two balls",&sphere(o,w,2.).unwrap(),&sphere(add(o,scale(n,3.25)),n,1.).unwrap(),0.25);
        // the pin along `u`, its side toward the plate's top, whose normal is `n`
        let plate = prism(&square(o,n,6.),0.,1.).unwrap();
        let pin = prism(&disc(add(o,add(scale(n,1.+0.4+0.8),scale(u,-2.))),u,0.8),0.,4.).unwrap();
        held("a pin beside a plate",&plate,&pin,0.4);
        // two pins whose axes pass at 2.3 along `n`, at 50° from each other
        let v = { let c = cross(n,u); add(scale(u,50f64.to_radians().cos()),scale(c,50f64.to_radians().sin())) };
        let one = prism(&disc(add(o,scale(u,-5.)),u,1.),0.,10.).unwrap();
        let two = prism(&disc(add(add(o,scale(n,2.3)),scale(v,-5.)),v,1.1),0.,10.).unwrap();
        assert!(dot(sub(v,u),n).abs() < 1e-12);
        held("two pins askew",&one,&two,2.3-2.1);
        held("a ball in a ring",&torus(o,n,3.,1.).unwrap(),&sphere(o,w,1.7).unwrap(),0.3);
    }
}

/// **Two meshes' gap is never over the least distance between their points, and gives it**: against
/// every pair of facets read by its corners' and sides' own distances, on meshes of random facets,
/// thin ones and points among them; and nought for facets that cross.
#[test]
fn a_meshes_gap_is_under_every_pair_and_reaches_the_nearest() {
    let mut rng = Rng::new(7);
    let mesh = |t: Vec<[V;3]>| Mesh {tris:(0..t.len() as u32).map(|i| [3*i,3*i+1,3*i+2]).collect(),
        of:vec![0;t.len()],pts:t.into_iter().flatten().collect(),..Mesh::default()};
    for round in 0..40 {
        let mut some = |shift: f64| -> Vec<[V;3]> { (0..60).map(|i| {
            let o: V = std::array::from_fn(|k| rng.uniform(-3.,3.)+if k == 2 { shift } else { 0. });
            let size = [1.,1.,1e-3,0.][i%4];
            let long: V = std::array::from_fn(|_| rng.uniform(-1.,1.));
            let side: V = std::array::from_fn(|_| rng.uniform(-size,size));
            [o,add(o,if size == 0. { [0.;3] } else { long }),add(o,side)]
        }).collect() };
        let (a,b) = (some(0.),some(9.));
        let mut least = f64::INFINITY;
        for s in &a { for t in &b {
            // sampled over both: never nearer than the gap said
            for i in 0..=4 { for j in 0..=4-i {
                let (x,y) = (i as f64/4.,j as f64/4.);
                let p: V = std::array::from_fn(|k| s[0][k]+x*(s[1][k]-s[0][k])+y*(s[2][k]-s[0][k]));
                least = least.min(norm(sub(p,cad_kernel::util::space::closest_on_triangle(p,t[0],t[1],t[2]).0)));
            } }
        } }
        let d = gap(&mesh(a.clone()),&mesh(b.clone()));
        assert!(d <= least,"round {round}: {d} said, {least} sampled");
        assert!(d > 0.7*least,"round {round}: {d} said, {least} sampled");
        assert_eq!(d,gap(&mesh(a.clone()),&mesh(b)),"the same said twice");
        // and across a facet through the first of them
        let t = a[0];
        let m = scale(add(add(t[0],t[1]),t[2]),1./3.);
        let n = cross(sub(t[1],t[0]),sub(t[2],t[0]));
        let through = [sub(m,n),add(m,n),add(add(m,n),[0.1,0.2,0.3])];
        assert_eq!(gap(&mesh(vec![t]),&mesh(vec![through])),0.,"crossing facets");
    }
}

/// **Solids that touch or cross have no gap proved**: two balls touching, two crossing, and one block
/// standing on another.
#[test]
fn solids_that_meet_have_no_gap_proved() {
    let ball = |x: f64| sphere([x,0.,0.],[0.,0.,1.],1.).unwrap();
    let block = |z: f64| prism(&square([0.,0.,z],[0.,0.,1.],2.),0.,1.).unwrap();
    for (what,a,b) in [("touching",ball(0.),ball(2.)),("crossing",ball(0.),ball(1.5)),("stacked",block(0.),block(1.))] {
        for bar in [0.05,0.002] { let d = proved(&a,&b,bar); assert!(d <= 0.,"{what}: {d}"); }
    }
}

/// **A face with no proved bound leaves the gap unproved, and is named**: a ball cut on the slant
/// through its own pole, whose edge has no rate in the ball's parameters there, and nothing is said
/// of its gap however far the other solid stands.
#[test]
fn a_face_with_no_bound_leaves_the_gap_unproved() {
    use cad_kernel::boolean::combined;
    use cad_kernel::Op;
    let ball = sphere([0.,0.,0.],[0.,0.,1.],2.).unwrap();
    let off = prism(&square([0.,0.,2.],[0.6,0.,0.8],9.),0.,9.).unwrap();
    let cut = strays(&combined(&ball,&off,Op::Cut,0.).unwrap(),0.05,0.35).unwrap();
    let far = strays(&sphere([50.,0.,0.],[0.,0.,1.],1.).unwrap(),0.05,0.35).unwrap();
    assert_eq!(faces_gap((&cut.0,&cut.1),(&far.0,&far.1)),Err("sphere"));
    assert_eq!(faces_gap((&far.0,&far.1),(&cut.0,&cut.1)),Err("sphere"));
}
