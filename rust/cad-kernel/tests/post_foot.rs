//! **A post's foot rounded where it stands through a leaning wall** (#1161, brep-bench's benchy,
//! its rod holder): a slab under a well whose floor rounds up into a wall leaning back, the wall
//! a cubic bowed gently toward the well and rounded over into the top, and a post leaning with the
//! wall standing half in the well and half in the wall. Its foot is one smooth crease round the
//! post, across the floor, the foot's round, the wall, the rim's round and the top, the ball's
//! contact crossing each seam in another section than the crease does; on the post the strip
//! between the crease and the contact is a ring round the post's period.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Surface,V};
use cad_kernel::nurbs::BSpline;
use cad_kernel::props::volume;
use cad_kernel::topo::{Brep,EdgeCurve};
use cad_kernel::util::space::{add,cross,dot,norm,scale,sub,unit};
use std::sync::Arc;

/// The wall's lean, up and back from the well in `(x, z)`, and its normal into the well.
const LEAN: [f64;2] = [-0.28,0.96];
const INTO: [f64;2] = [0.96,0.28];
/// The wall's length along its lean, its bow toward the well, and the post's radius and how far
/// its axis stands in front of the wall's chord.
const WALL: f64 = 2.5;
const BOW: f64 = 0.05;
const POST: f64 = 1.75;
const FRONT: f64 = 0.5;
/// The foot's ball.
const R: f64 = 0.2;

fn at(p: [f64;2],y: f64) -> V { [p[0],y,p[1]] }

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The slab under the well, `|y| ≤ 6`: the floor `z = 0` from `x = 8` to the wall's foot at the
/// origin, the wall up its lean bowed toward the well, the top level back to `x = −6`; the
/// floor's corner with the wall rounded to 1 and the wall's with the top to 0.3.
fn walled() -> Brep {
    let top = [WALL*LEAN[0],WALL*LEAN[1]];
    let pole = |s: f64| at([s*top[0]+BOW*INTO[0],s*top[1]+BOW*INTO[1]],0.);
    let wall = BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![at([0.,0.],0.),pole(1./3.),pole(2./3.),at(top,0.)]).unwrap();
    let line = |a: [f64;2],b: [f64;2]| ProfileEdge::Line {a:at(a,0.),b:at(b,0.)};
    let edges = vec![line([-6.,-3.],[8.,-3.]),line([8.,-3.],[8.,0.]),line([8.,0.],[0.,0.]),
        ProfileEdge::Spline(Arc::new(wall)),line(top,[-6.,top[1]]),line([-6.,top[1]],[-6.,-3.])];
    let slab = named(prism(&Profile {origin:[0.;3],normal:[0.,1.,0.],loops:vec![edges],names:vec![]},-6.,6.).unwrap());
    let tol = tolerance(slab.size());
    let foot = roll(&slab,[0.,2.,0.],1.,tol).unwrap();
    assert!(foot.concave);
    let slab = named(combined(&slab,&foot.piece,Op::Union,0.).unwrap());
    let rim = roll(&slab,at(top,2.),0.3,tol).unwrap();
    assert!(!rim.concave);
    named(combined(&slab,&rim.piece,Op::Cut,0.).unwrap())
}

/// The post: radius `POST` about the line along the lean `FRONT` in front of the wall's foot, from
/// below the floor to above the top.
fn post() -> (Brep,V,V) {
    let axis = at(LEAN,0.);
    let o = add(at([FRONT*INTO[0],FRONT*INTO[1]],0.),scale(axis,-2.5));
    let post = cad_kernel::build::prism(&cad_kernel::build::disc(o,axis,POST),0.,6.).unwrap();
    (post,o,axis)
}

/// **The foot's ball rolls round the post on one crease across every seam**: the post united
/// with the slab, its foot (the crease through the floor in front of it) rounded by a ball of
/// `R` all the way round. The piece, a closed canal, is a solid of its own and adds itself to the
/// body whole; its strip on the post is joined across its period by a seam along the post's
/// generator — a line along the axis, on the post — from a vertex of the crease to the contact's
/// vertex on that line (before, a chord from the crease's vertex to the contact's start, which lies
/// in the ball's section and so on another generator, and the Booleans refused the piece).
#[test]
fn a_posts_foot_through_a_leaning_wall_is_rounded_round_the_post() {
    let (post,o,axis) = post();
    let body = named(combined(&walled(),&post,Op::Union,0.).unwrap());
    let tol = tolerance(body.size());
    // (the floor's crease in front of the post: where the post's front meets z = 0)
    let front = add(o,scale(axis,-o[2]/axis[2]));
    let foot = roll(&body,[front[0]+POST/axis[2],0.,0.],R,tol).unwrap();
    assert!(foot.concave);
    let piece = &foot.piece;
    piece.check(10.*tol).unwrap();
    let after = combined(&body,piece,Op::Union,0.).unwrap();
    after.check(10.*tol).unwrap();
    let added = volume(&after)-volume(&body);
    let own = volume(piece);
    assert!(added > 0. && (added-own).abs() <= 1e-9*body.size(),"the foot adds {added}, its piece holds {own}");
    // every line of the piece on the post's cylinder runs along the post, on it
    let on_post: Vec<_> = piece.faces().iter().filter(|f| matches!(f.surface,Surface::Cylinder(..))).collect();
    assert_eq!(on_post.len(),1,"the piece's strips on the post");
    let mut seams = 0;
    for u in on_post[0].loops.iter().flatten() {
        let e = &piece.edges()[u.edge.index()];
        if let EdgeCurve::Curve(c @ cad_kernel::geom::Curve::Line {..}) = &e.curve {
            let (p,q) = (c.point(e.t[0]),c.point(e.t[1]));
            let d = unit(sub(q,p));
            assert!(norm(cross(d,axis)) <= 1e-9,"a line of the strip on the post leans {:e} off the axis",norm(cross(d,axis)));
            for x in [p,q] {
                let off = sub(x,o);
                let r = norm(sub(off,scale(axis,dot(off,axis))));
                assert!((r-POST).abs() <= 1e3*tol,"the seam's end stands {:e} off the post",r-POST);
            }
            seams += 1;
        }
    }
    assert_eq!(seams,2,"the strip's seam, used both ways");
}
