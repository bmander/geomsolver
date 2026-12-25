//! A sheet read at a parameter: its point, its rates and its second derivatives, in whichever of
//! the bases' tables the two ways are read (`nurbs::basis_pair`, one way after the other, the
//! Bernstein basis), what a sheet and a boundary keep of themselves, and a Boolean's reads shared
//! among the cores.
use cad_kernel::build::{prism, Profile, ProfileEdge};
use cad_kernel::nurbs::{BSpline, Net};
use cad_kernel::geom::V;

/// Numbers in `[0, 1)`, the same every run.
struct Draw(u64);
impl Draw {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64/(1u64 << 53) as f64
    }
}

/// Clamped knots for `count` poles of degree `d`, their steps uneven.
fn knots(draw: &mut Draw,d: usize,count: usize) -> Vec<f64> {
    let mut inner: Vec<f64> = (0..count-d-1).map(|_| 0.05+0.9*draw.next()).collect();
    inner.sort_by(f64::total_cmp);
    [vec![0.;d+1],inner,vec![1.;d+1]].concat()
}

/// **A sheet's point and rates are the same to the bit however many orders are asked with them**:
/// Newton's method takes a step's point off its second derivatives (`geom::net_foot`).
#[test]
fn a_sheets_point_and_rates_are_one_reading_whatever_is_asked_with_them() {
    let mut draw = Draw(7);
    for du in 1..=5 { for dv in 1..=5 { for weighed in [false,true] { for more in [1,4] {
        let (nu,nv) = (du+more,dv+more+1);
        let (uk,vk) = (knots(&mut draw,du,nu),knots(&mut draw,dv,nv));
        let poles: Vec<Vec<V>> = (0..nu).map(|_| (0..nv).map(|_| std::array::from_fn(|_| 10.*draw.next()-3.)).collect()).collect();
        let weights = weighed.then(|| (0..nu).map(|_| (0..nv).map(|_| 0.5+draw.next()).collect()).collect());
        let n = Net::of(du,dv,uk,vk,poles,weights);
        for _ in 0..40 {
            let (u,v) = (1.2*draw.next()-0.1,1.2*draw.next()-0.1);
            let (p,(x,xu,xv),jet) = (n.point(u,v),n.d1(u,v),n.d2(u,v));
            assert_eq!(p,x,"{du} × {dv}");
            assert_eq!([x,xu,xv],[jet[0],jet[1],jet[2]],"{du} × {dv}");
        }
    } } } }
}

/// **A product of two curves' heights is the product of their readings, each order**: the two ways
/// read in one table (one degree both ways) or two are the curves' own bases.
#[test]
fn a_sheets_two_ways_are_its_curves_bases() {
    let mut draw = Draw(11);
    for du in 1..=5 { for dv in 1..=5 { for more in [1,5] {
        let (nu,nv) = (du+more,dv+more+2);
        let (uk,vk) = (knots(&mut draw,du,nu),knots(&mut draw,dv,nv));
        let (a,b): (Vec<f64>,Vec<f64>) = ((0..nu).map(|_| 1.+draw.next()).collect(),(0..nv).map(|_| 1.+draw.next()).collect());
        let n = Net::of(du,dv,uk.clone(),vk.clone(),a.iter().map(|&a| b.iter().map(|&b| [a*b,a,b]).collect()).collect(),None);
        let curve = |d: usize,k: Vec<f64>,h: &[f64]| BSpline::of(d,k,h.iter().map(|&h| [h,0.,0.]).collect(),None,false);
        let (ca,cb) = (curve(du,uk,&a),curve(dv,vk,&b));
        for _ in 0..40 {
            let (u,v) = (draw.next(),draw.next());
            let ((a0,a1,a2),(b0,b1,b2)) = (ca.d2(u),cb.d2(v));
            let want = [a0[0]*b0[0],a1[0]*b0[0],a0[0]*b1[0],a2[0]*b0[0],a1[0]*b1[0],a0[0]*b2[0]];
            let size = [a0,a1,a2].iter().map(|x| x[0].abs()).fold(1.,f64::max)*[b0,b1,b2].iter().map(|x| x[0].abs()).fold(1.,f64::max);
            for (got,want) in n.d2(u,v).iter().zip(want) {
                assert!((got[0]-want).abs() <= 1e-10*size,"{du} × {dv} at {u}, {v}: {} for {want}",got[0]);
            }
        }
    } } }
}

/// **A boundary's box is kept, and is never an edited one's**: read before an edit, the box after it
/// holds where the vertex went, and the first boundary's is what it was.
#[test]
fn a_boundary_changed_after_its_box_was_read_is_boxed_again() {
    let at = [[0.;3],[1.,0.,0.],[1.,1.,0.],[0.,1.,0.]];
    let sides = (0..4).map(|k| ProfileEdge::Line {a:at[k],b:at[(k+1)%4]}).collect();
    let square = Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![sides],names:Vec::new()};
    let b = prism(&square,0.,1.).unwrap();
    let was = b.bounds();
    let mut e = b.clone().edit();
    let v = b.vertex_ids().next().unwrap();
    e.move_vertex(v,[-5.,0.,0.]);
    let moved = e.finish();
    assert!(moved.bounds().0[0] <= -5.);
    assert_eq!(b.bounds(),was);
    assert!(was.0[0] > -1.);
}

/// **A Boolean read on every core is the one read on one, to the bit** (`Arrangement::faces_split`,
/// a piece's place): a plate drilled of forty holes, a ball sunk in it, read here and again on a
/// worker, which has no core but its own.
#[test]
fn a_boolean_is_the_same_on_one_core_as_on_every_one() {
    use cad_kernel::boolean::{combined, Op};
    use cad_kernel::build::{block, disc, sphere};
    let made = || {
        let plate = block([0.,0.,0.],[16.,10.,1.]).unwrap();
        let holes: Vec<_> = (0..40).map(|k| {
            prism(&disc([1.+2.*(k%8) as f64,1.+2.*(k/8) as f64,-1.],[0.,0.,1.],0.4),0.,3.).unwrap()
        }).collect();
        let drilled = holes.iter().fold(plate,|b,h| combined(&b,h,Op::Cut,0.).unwrap());
        let sunk = combined(&drilled,&sphere([7.,5.,1.2],[0.,0.,1.],3.).unwrap(),Op::Cut,0.).unwrap();
        cad_kernel::swept::dump::write(&sunk).unwrap()
    };
    let everywhere = made();
    let alone = cad_kernel::util::par::map(&[0,1],|_| made());
    assert!(alone.iter().all(|a| *a == everywhere),"the same solid on one core");
}
