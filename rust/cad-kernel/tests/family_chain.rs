//! **A face family over a chain is cut where its motion changes** (`build::family::joints`): a
//! section carried along lines and arcs that meet tangent has no crease at a joint, yet each link
//! is its own rigid motion, so each is a band of its own on the plane, cylinder or torus it is.  A
//! link no rigid motion carries stays on its sheets, alone; and a path that bends smoothly, read in
//! however many short pieces, is one band.
use cad_kernel::family::{Run,Sheet,Stations,Wall,NODES};
use cad_kernel::geom::Surface;
use cad_kernel::offset::{Join,Side};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;

type V = [f64;3];

/// How many pieces a link is read in.
const PIECES: usize = 8;

/// A link of a path in plan, `t` from 0 to 1 along it.
enum Link {
    Line([f64;2],[f64;2]),
    /// Its centre, radius, start angle and signed turn.
    Arc([f64;2],f64,f64,f64),
    /// A cubic Bézier.
    Cubic([[f64;2];4]),
}

impl Link {
    /// The point at `t` and the unit tangent there.
    fn at(&self,t: f64) -> ([f64;2],[f64;2]) {
        let (p,d) = match *self {
            Link::Line(a,b) => ([a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])],[b[0]-a[0],b[1]-a[1]]),
            Link::Arc(c,r,from,turn) => {
                let (s,k) = (from+t*turn).sin_cos();
                ([c[0]+r*k,c[1]+r*s],[-s*turn,k*turn])
            }
            Link::Cubic(p) => {
                let u = 1.-t;
                (std::array::from_fn(|i| u*u*u*p[0][i]+3.*u*u*t*p[1][i]+3.*u*t*t*p[2][i]+t*t*t*p[3][i]),
                 std::array::from_fn(|i| 3.*(u*u*(p[1][i]-p[0][i])+2.*u*t*(p[2][i]-p[1][i])+t*t*(p[3][i]-p[2][i]))))
            }
        };
        let l = d[0].hypot(d[1]);
        (p,[d[0]/l,d[1]/l])
    }
}

/// The stations over `n` links, each in `PIECES`, and the point and tangent at each node.
fn stations(links: &[Link]) -> (Arc<Stations>,Vec<([f64;2],[f64;2])>) {
    let h = 1./PIECES as f64;
    let spans: Vec<[f64;2]> = (0..links.len()*PIECES).map(|j| [j as f64*h,(j+1) as f64*h]).collect();
    let at: Vec<[f64;6]> = spans.iter().map(|s| NODES.map(|t| 0.5*(s[0]+s[1])+0.5*t*(s[1]-s[0]))).collect();
    let frames = at.iter().enumerate().flat_map(|(j,ss)| ss.map(|s| links[j/PIECES].at(s-(j/PIECES) as f64))).collect();
    (Arc::new(Stations::new(spans,at).unwrap()),frames)
}

/// The point `x` to the right of the path and `z` above it.
fn off(([px,py],[dx,dy]): ([f64;2],[f64;2]),x: f64,z: f64) -> V { [px+x*dy,py-x*dx,z] }

/// The path carrying a box's section, `x` from −4 to 4 and `z` from −3 to 3.
fn boxed(links: &[Link]) -> Brep {
    let (st,frames) = stations(links);
    let corners = [(-4.,-3.),(4.,-3.),(4.,3.),(-4.,3.)];
    let walls = ["bottom","right","top","left"].iter().enumerate().map(|(k,&name)| {
        let ((x0,z0),(x1,z1)) = (corners[k],corners[(k+1)%4]);
        let nodes = frames.iter().map(|&f| [off(f,x0,z0),off(f,x1,z1)].concat()).collect();
        Wall {sheet:Arc::new(Sheet::new(Run::Line,st.clone(),nodes,false).unwrap()),name:name.into()}
    }).collect();
    built(vec![walls])
}

/// The path carrying a circle of radius 4.
fn round(links: &[Link]) -> Brep {
    let (st,frames) = stations(links);
    let nodes = frames.iter().map(|&f| {
        let [dx,dy] = f.1;
        let mut n = off(f,0.,0.).to_vec();
        n.extend([4.*dy,-4.*dx,0.,0.,0.,4.,2.*PI]);
        n
    }).collect();
    built(vec![vec![Wall {sheet:Arc::new(Sheet::new(Run::Round,st,nodes,true).unwrap()),name:"wall".into()}]])
}

fn built(loops: Vec<Vec<Wall>>) -> Brep {
    let b = cad_kernel::family(&loops,0.,None).unwrap();
    b.check(1e-9*b.size()).unwrap_or_else(|k| panic!("{}",k.msg));
    b
}

/// How many faces each kind of surface has, by the wall's name.
fn kinds(b: &Brep) -> BTreeMap<(String,&'static str),usize> {
    let mut out = BTreeMap::new();
    for f in b.faces() {
        let kind = match f.surface {
            Surface::Plane(_) => "plane",
            Surface::Cylinder(..) => "cylinder",
            Surface::Torus(..) => "torus",
            _ => "sheet",
        };
        *out.entry((f.name.face.clone(),kind)).or_insert(0) += 1;
    }
    out
}

fn count(k: &BTreeMap<(String,&'static str),usize>,name: &str,kind: &'static str) -> usize {
    k.get(&(name.to_string(),kind)).copied().unwrap_or(0)
}

fn near(got: f64,want: f64,rel: f64) { assert!((got-want).abs() <= rel*want.abs(),"{got} against {want}") }

/// A line of 20, a quarter turn of radius 25 and a line of 20, tangent at both joints.
fn bend() -> Vec<Link> {
    vec![Link::Line([0.,0.],[0.,20.]),Link::Arc([-25.,20.],25.,0.,PI/2.),Link::Line([-25.,45.],[-45.,45.])]
}

/// **Each link of a round pipe is its own cylinder or torus**, the volume the closed form.
#[test]
fn a_round_pipes_links_are_cylinders_and_tori() {
    let b = round(&bend());
    let k = kinds(&b);
    assert_eq!((count(&k,"wall","cylinder"),count(&k,"wall","torus"),count(&k,"wall","sheet")),(2,1,0),"{k:?}");
    near(volume(&b),16.*PI*(40.+25.*PI/2.),1e-9);
}

/// **A box's walls are planes and cylinders, and a wall that is one plane over every link is one
/// face**: the top and the bottom whole, the two sides a face a link.
#[test]
fn a_box_pipes_flat_walls_stay_whole() {
    let b = boxed(&bend());
    let k = kinds(&b);
    for flat in ["top","bottom"] { assert_eq!((count(&k,flat,"plane"),k.keys().filter(|(n,_)| n == flat).count()),(1,1),"{k:?}") }
    for side in ["left","right"] { assert_eq!((count(&k,side,"plane"),count(&k,side,"cylinder"),count(&k,side,"sheet")),(2,1,0),"{k:?}") }
    near(volume(&b),48.*(40.+25.*PI/2.),1e-9);
}

/// **A link no rigid motion carries is the only one on sheets**: a cubic between two lines, tangent
/// to both.
#[test]
fn a_spline_link_among_lines_is_alone_on_its_sheets() {
    let links = [Link::Line([0.,0.],[0.,20.]),Link::Cubic([[0.,20.],[0.,40.],[-20.,60.],[-40.,60.]]),
                 Link::Line([-40.,60.],[-60.,60.])];
    let k = kinds(&round(&links));
    assert_eq!((count(&k,"wall","cylinder"),count(&k,"wall","torus"),count(&k,"wall","sheet")),(2,0,1),"{k:?}");
    let k = kinds(&boxed(&links));
    for side in ["left","right"] { assert_eq!((count(&k,side,"plane"),count(&k,side,"sheet")),(2,1),"{k:?}") }
}

/// **A path that bends smoothly is not cut**, however short its pieces: neighbours differ by the
/// path's own bending and no joint.
#[test]
fn a_smooth_path_is_one_band() {
    let whole: [[f64;2];4] = [[0.,0.],[0.,30.],[-20.,60.],[-60.,60.]];
    // (the cubic cut in halves again and again: one curve in 16 links, 128 pieces)
    let mut parts = vec![whole];
    for _ in 0..4 {
        parts = parts.iter().flat_map(|p| {
            let m = |a: [f64;2],b: [f64;2]| [0.5*(a[0]+b[0]),0.5*(a[1]+b[1])];
            let (a,b,c) = (m(p[0],p[1]),m(p[1],p[2]),m(p[2],p[3]));
            let (d,e) = (m(a,b),m(b,c));
            let f = m(d,e);
            [[p[0],a,d,f],[f,e,c,p[3]]]
        }).collect();
    }
    let links: Vec<Link> = parts.into_iter().map(Link::Cubic).collect();
    let k = kinds(&round(&links));
    assert_eq!(k.iter().filter(|((n,_),_)| n == "wall").map(|(_,c)| c).sum::<usize>(),1,"{k:?}");
}

/// **One motion over several links is one band**: two lines on one line, two arcs of one circle.
#[test]
fn links_of_one_motion_are_one_face() {
    let k = kinds(&round(&[Link::Line([0.,0.],[0.,20.]),Link::Line([0.,20.],[0.,50.])]));
    assert_eq!(count(&k,"wall","cylinder"),1,"{k:?}");
    let k = kinds(&round(&[Link::Arc([0.,0.],25.,0.,0.7),Link::Arc([0.,0.],25.,0.7,0.8)]));
    assert_eq!(count(&k,"wall","torus"),1,"{k:?}");
}

/// **A pipe is hollowed as its cylinders and tori are**: a tube of wall 1, open at both ends.
#[test]
fn a_pipe_is_hollowed_link_by_link() {
    let b = round(&bend());
    let length = 40.+25.*PI/2.;
    let named = |n: &str| b.faces().iter().position(|f| f.name.face == *n).unwrap();
    let ends: Vec<usize> = ["start","end"].map(named).to_vec();
    let tube = cad_kernel::shelled(&b,&ends,1.,Side::In,Join::Sharp).unwrap();
    tube.check(1e-9*tube.size()).unwrap_or_else(|k| panic!("{}",k.msg));
    near(volume(&tube),7.*PI*length,1e-9);
}
