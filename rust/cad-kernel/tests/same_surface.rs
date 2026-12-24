//! **Which faces of thousands an arrangement reads for one surface** (contract/booleans.md, "A
//! face's pieces among thousands are read only against those near them"): the key each surface is
//! swept by is a necessary condition of the predicate it stands before, and the sweep joins the
//! classes every pair read would, reading faces in one plane once each.
use cad_kernel::boolean::classed_pairs;
use cad_kernel::geom::{Box3,Frame,Surface,V};
use cad_kernel::ssi::{same,same_key,same_window};
use cad_kernel::tolerant::Tol;
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{add,cross,distance,scale,unit};
use cad_kernel::util::union_find::UnionFind;

const TOL: f64 = 1e-7;

fn between(rng: &mut Rng,a: f64,b: f64) -> f64 { a+(b-a)*rng.next() }
fn way(rng: &mut Rng) -> V { unit(std::array::from_fn(|_| between(rng,-1.,1.))) }

/// A surface of kind `kind` in the frame about `o` along `z`, of the sizes `r` and `half`.
fn surface(kind: usize,o: V,z: V,r: f64,half: f64) -> Surface {
    let f = Frame::about(o,z);
    match kind {
        0 => Surface::Plane(f),
        1 => Surface::Cylinder(f,r),
        2 => Surface::Sphere(f,r),
        3 => Surface::Cone(f,r,half),
        _ => Surface::Torus(f,3.*r,r),
    }
}

/// Over planes, cylinders, spheres, cones and tori standing up to ten metres from the origin, each
/// written again in another frame — its normal turned over, its origin moved over the surface, both
/// turned and moved by up to as much as `same` allows and a little past it — every pair held the
/// same has its keys in one window, and enough of the pairs lie near the edge of the tolerance on
/// either side for that to say something.
#[test]
fn two_surfaces_the_same_have_their_keys_in_one_window() {
    let mut rng = Rng::new(1171);
    let tol = Tol::new(TOL);
    for kind in 0..5 {
        let (mut held,mut edge,mut apart) = (0,0,0);
        for _ in 0..4000 {
            let far = 10f64.powf(between(&mut rng,-1.,4.));
            let (o,z) = (scale(way(&mut rng),far),way(&mut rng));
            let (r,half) = (between(&mut rng,0.5,50.),between(&mut rng,0.1,1.3));
            let a = surface(kind,o,z,r,half);
            // along the surface, where moving the frame there leaves it the same
            let along = match kind {
                0 => scale(unit(cross(z,way(&mut rng))),between(&mut rng,-far,far)),
                1 | 3 => scale(z,between(&mut rng,-0.4,0.4)*r),
                _ => [0.;3],
            };
            let s = r+if kind == 3 { cad_kernel::util::space::dot(along,z)*half.tan() } else { 0. };
            let over = rng.next() < 0.5;
            let lean = between(&mut rng,0.,1.2e-12);
            let turned = unit(add(scale(z,if over { -1. } else { 1. }),scale(way(&mut rng),lean)));
            let off = between(&mut rng,0.,1.2)*TOL;
            let b = surface(kind,add(add(o,along),scale(way(&mut rng),off)),turned,s,if over { -half } else { half });
            if !same(&a,&b,TOL) { apart += 1; continue }
            held += 1;
            if off > 0.8*TOL { edge += 1; }
            let (p,q) = (same_key(&a).unwrap(),same_key(&b).unwrap());
            let window = same_window(tol,p.far.max(q.far));
            assert!(distance(p.at,q.at) <= window,"{a:?} and {b:?}: keys {:e} apart, window {window:e}",distance(p.at,q.at));
        }
        assert!(held > 400 && edge > 20 && apart > 100,"kind {kind}: {held} held the same, {edge} near the edge, {apart} apart");
    }
}

/// The classes `one` joins `n` things into by the pairs `pairs` hands it, and how many it read.
fn classes(n: usize,one: &dyn Fn(usize,usize) -> bool,pairs: &dyn Fn(&mut dyn FnMut(usize,usize) -> bool)) -> (Vec<usize>,usize) {
    let (mut of,mut read) = (UnionFind::new(n),0);
    pairs(&mut |i,j| { read += 1; let same = one(i,j); if same { of.union(i,j); } same });
    (of.labels().0,read)
}

/// The caps of ten thousand drills, on two planes with none touching another: each is read a few
/// times and not against every other, and the two planes are two classes.
#[test]
fn ten_thousand_caps_in_a_plane_are_read_once_each() {
    let n = 100;
    let (mut surfaces,mut boxes) = (Vec::new(),Vec::<Box3>::new());
    for k in 0..n*n {
        let (x,y) = (4.*(k/n) as f64,4.*(k%n) as f64);
        for z in [-1.,3.] {
            surfaces.push(Surface::Plane(Frame::about([x,y,z],[0.,0.,z.signum()])));
            boxes.push(([x-1.5,y-1.5,z],[x+1.5,y+1.5,z]));
        }
    }
    let (of,read) = classes(surfaces.len(),&|i,j| same(&surfaces[i],&surfaces[j],TOL),
        &|one| classed_pairs(&boxes,&|i| &surfaces[i],Tol::new(TOL),one));
    assert!(of.iter().enumerate().all(|(i,&c)| c == i%2),"the two planes' caps, two classes");
    assert!(read <= 2*surfaces.len(),"{read} readings of {} caps",surfaces.len());
}

/// Faces on planes a fraction of the tolerance apart, a chain of them each the same as the next and
/// its ends not, among cylinders, cones and tori crowded in the same few places: the classes are
/// those every pair read would give, whatever class a face was read against first.
#[test]
fn the_classes_are_those_every_pair_read_would_give() {
    let mut rng = Rng::new(7);
    for round in 0..40 {
        let n = 120;
        let surfaces: Vec<Surface> = (0..n).map(|_| {
            let (kind,over) = (rng.int(5),rng.next() < 0.5);
            let at = [5.,-5.][rng.int(2)]+between(&mut rng,0.,20.)*TOL;
            let o = if kind == 0 { [between(&mut rng,-50.,50.),between(&mut rng,-50.,50.),at] } else { [at,at,0.] };
            surface(kind,o,[0.,0.,if over { -1. } else { 1. }],2.,if over { -0.5 } else { 0.5 })
        }).collect();
        // boxes that none of the others meets: what is joined is joined by the keys alone
        let boxes: Vec<Box3> = (0..n).map(|i| { let x = 10.*i as f64; ([x,0.,0.],[x+1.,1.,1.]) }).collect();
        let one = |i: usize,j: usize| same(&surfaces[i],&surfaces[j],TOL);
        let (swept,_) = classes(n,&one,&|one| classed_pairs(&boxes,&|i| &surfaces[i],Tol::new(TOL),one));
        let (every,_) = classes(n,&one,&|one| for i in 0..n { for j in i+1..n { one(i,j); } });
        assert_eq!(swept,every,"round {round}");
    }
}
