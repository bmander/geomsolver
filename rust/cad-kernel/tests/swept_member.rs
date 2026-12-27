//! **Whether a point is in a swept solid, the kernel's reading** (#721 X0, step 1,
//! `brep::swept::member`): the tool's B-rep meshed, its signed distance read at the point carried
//! back, branch and bound over the roll with the trajectory's speed bound. Held here: a point's
//! side off the tool's nearest feature is its windings'. (Its agreement with the solver's material
//! field over the solid sweeps series is the solver's suite's, geomsolver's
//! `gcs-core/tests/swept_member.rs`.)
use cad_kernel::swept::member::Solid;

/// **A point's side read off the nearest feature's pseudo-normal is the winding number's**
/// (`Solid::signed_near`, Bærentzen & Aanæs): on a torus, a leaning V wheel and a box, at points
/// spread through a box twice the tool's, every one farther than the mesh's sag from it, the side
/// `signed_near` reads — off the nearest triangle's normal, or its vertex's or edge's pseudo-normal —
/// is the generalised winding number's. The meshes are welded: nearly every vertex has a
/// pseudo-normal, so the winding is not what is read.
#[test]
fn a_points_side_off_its_nearest_feature_is_the_windings() {
    use cad_kernel::build::{prism,square,torus};
    let tools = [
        torus([11.5,0.,0.],[0.,0.7,-0.7],6.,2.).unwrap(),
        crate::swept_contacts::v_wheel(),
        prism(&square([8.,0.,-1.],[0.3,0.2,1.],1.5),0.,2.).unwrap(),
    ];
    let mut rng = cad_kernel::util::rng::Rng::new(880);
    for (k,tool) in tools.iter().enumerate() {
        let solid = Solid::new(tool,0.02,1.).unwrap();
        assert!(solid.manifold_vertices() as f64 >= 0.99*solid.vertices() as f64,
            "tool {k}: {} of {} vertices have a pseudo-normal",solid.manifold_vertices(),solid.vertices());
        let (lo,hi) = tool.bounds();
        let (mut read,mut inside) = (0,0);
        for _ in 0..4000 {
            let p: [f64;3] = std::array::from_fn(|c| { let (m,w) = ((lo[c]+hi[c])/2.,hi[c]-lo[c]); m+w*rng.uniform(-1.,1.) });
            let (d,inn) = solid.signed_near(p);
            if d <= 4.*solid.sag { continue }
            assert_eq!(inn,solid.winding(p) > 0.5,"tool {k}: {p:?} read {} by its nearest feature",if inn { "inside" } else { "outside" });
            read += 1;
            if inn { inside += 1 }
        }
        assert!(read > 3000 && inside > 10,"tool {k}: {read} points read, {inside} inside");
    }
}

/// **A flat-faced tool under a turn is read in closed form** (`Swept::member`): an ell turned about a
/// line square to its ends, whole and a part of the way, at points spread through what it reaches is
/// read as its section is at many poses, and a hair off its end, where the end slides in its own plane, every point is
/// settled: inside on the one side, outside on the other.
#[test]
fn an_ell_turned_square_to_its_ends_is_read_a_hair_off_them() {
    use cad_kernel::build::{prism,Profile,ProfileEdge};
    use cad_kernel::swept::member::Swept;
    use cad_kernel::trajectory::{Screw,Trajectory};
    let ell = [[4.,-3.],[11.,-3.],[11.,0.],[7.,0.],[7.,5.],[4.,5.]];
    let within = |x: f64,y: f64,m: f64| x > 4.-m && y > -3.-m && (x < 11.+m && y < m || x < 7.+m && y < 5.+m);
    let edges = (0..6).map(|i| {
        let [a,b] = [ell[i],ell[(i+1)%6]].map(|p: [f64;2]| [p[0],p[1],0.]);
        ProfileEdge::Line {a,b}
    }).collect();
    let section = Profile {origin:[0.;3],normal:[0.,0.,1.],names:Vec::new(),loops:vec![edges]};
    let tool = prism(&section,0.,2.).unwrap();
    let solid = Solid::new(&tool,0.01,1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.});
    for angle in [1.1,std::f64::consts::TAU] {
        let swept = Swept::new(&solid,&path,[0.,angle]);
        let mut rng = cad_kernel::util::rng::Rng::new(881);
        let (mut held,mut left) = (0,0);
        for _ in 0..400 {
            let (r,a) = (rng.uniform(3.5,12.),rng.uniform(0.,std::f64::consts::TAU));
            // carried back through the turn in steps finer than any of its sides is seen under
            let n = 20_000;
            let on = |margin: f64| (0..=n).any(|i| {
                let b = a-angle*i as f64/n as f64;
                within(r*b.cos(),r*b.sin(),margin)
            });
            if on(5e-3) != on(-5e-3) { continue }
            for (z,inn) in [(1.,true),(2.-1e-7,true),(2.+1e-7,false),(-1e-7,false)] {
                let x = [r*a.cos(),r*a.sin(),z];
                assert_eq!(swept.member(x),Ok(inn && on(0.)),"{x:?} over {angle}");
            }
            if on(0.) { held += 1 } else { left += 1 }
        }
        assert!(held > 50 && left > 20,"{held} in and {left} out over {angle}");
    }
}
