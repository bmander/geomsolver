//! **A run ending at a shallow crease, and a spline swept along a line run on past its ends** (#1154
//! item 3): a slab's front wall is a spline swept along `z`, and past its end a plane wall goes on
//! out of its line by a few degrees; the top rims of both are rounded, each cut off where the other
//! wall meets it, or, under ten degrees, both by one call turning at the crease. Written with a
//! straight spline, each round takes off what the same slab with a plane front takes; the swept
//! spline runs on past its curve's ends along its tangents, as its signed distance always read it;
//! and one run on so is the surface it was.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,BSpline,Curve,Frame,Surface,V};
use cad_kernel::props::volume;
use std::sync::Arc;

const L: f64 = 60.;

/// The slab under `z = 5`: its front from `(0, 0)` to `(L, 0)` — a line, or a cubic along it with
/// its poles `bow` off at a third of the way (0: the line, written as a spline) — then a plane wall
/// turning `bend` degrees in from the front's line, `L` long, and back square to `x = 0`.
fn slab(bend: f64,front: Option<f64>) -> cad_kernel::topo::Brep {
    let a = bend.to_radians();
    let e = [L+L*a.cos(),L*a.sin(),0.];
    let front = match front {
        None => ProfileEdge::Line {a:[0.,0.,0.],b:[L,0.,0.]},
        Some(bow) => ProfileEdge::Spline(Arc::new(BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],
            vec![[0.,0.,0.],[L/3.,bow,0.],[2.*L/3.,0.,0.],[L,0.,0.]]).unwrap())),
    };
    let back = [e[0],e[1]+8.,0.];
    let edges = vec![front,ProfileEdge::Line {a:[L,0.,0.],b:e},ProfileEdge::Line {a:e,b:back},
        ProfileEdge::Line {a:back,b:[0.,8.,0.]},ProfileEdge::Line {a:[0.,8.,0.],b:[0.,0.,0.]}];
    let mut b = prism(&Profile {origin:[0.,0.,0.],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,5.).unwrap();
    // (each face its own name: faces of one name are read as pieces of one face)
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// What rounding the rim through `at` to radius 1 takes off the slab.
fn taken(b: &cad_kernel::topo::Brep,at: V) -> f64 {
    let round = cad_kernel::fillet::roll(b,at,1.,tolerance(b.size())).unwrap();
    let rounded = combined(b,&round.piece,Op::Cut,0.).unwrap();
    rounded.check(1e-7).unwrap();
    volume(b)-volume(&rounded)
}

/// **A rim ending where a wall goes on out of its line by a few degrees**: the ball rolls on past
/// the vertex until its section is past the wall's plane — some twenty radii at three degrees —
/// over the swept spline run on along its tangent, and takes off what the plane front's round
/// does; and the plane wall's rim, ending on the spline, likewise. At three degrees either way the
/// rim turns at the crease (`turning`), cut off at its mitre, which holds the crease.
#[test]
fn a_rim_ending_at_a_shallow_crease_rounds_as_its_plane_does() {
    for bend in [90.,15.,3.,-3.] {
        let (plane,spline) = (slab(bend,None),slab(bend,Some(0.)));
        let a = bend.to_radians();
        for at in [[L/2.,0.,5.],[L+L/2.*a.cos(),L/2.*a.sin(),5.]] {
            let (exact,swept) = (taken(&plane,at),taken(&spline,at));
            assert!((exact-swept).abs() <= 1e-7*exact,"bent {bend}° at {at:?}: {swept} taken off, the plane's {exact}");
        }
    }
}

/// **A rim on a curved spline wall ending at a shallow crease** is rounded, the ball carried on
/// past the vertex along the wall's tangent there: it takes off what the straight wall's round
/// does and the corner's section, `(1 − π/4) r²`, along the length the bow adds to the rim — to
/// the little the rim's turning moves the section's middle (Pappus); the crease bent either way.
#[test]
fn a_curved_rim_ending_at_a_shallow_crease_is_rounded() {
    let corner = 1.-std::f64::consts::PI/4.;
    let curve = BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![[0.,0.,0.],[L/3.,-1.,0.],[2.*L/3.,0.,0.],[L,0.,0.]]).unwrap();
    let length: f64 = (0..4096).map(|k| cad_kernel::space::distance(curve.point(k as f64/4096.),curve.point((k+1) as f64/4096.))).sum();
    for bend in [15.,3.,-3.] {
        let (straight,bowed) = (taken(&slab(bend,Some(0.)),[L/2.,0.,5.]),taken(&slab(bend,Some(-1.)),[L/2.,0.,5.]));
        let added = bowed-straight;
        assert!((added-corner*(length-L)).abs() <= 1e-5,"bent {bend}°: {added} more taken off, the length adding {}",corner*(length-L));
    }
}

/// **An extrusion of a spline runs on past its curve's ends along its tangents**: its point there,
/// its parameters read back, and its signed distance agree, and its offset sheet stands its
/// distance off there too.
#[test]
fn a_swept_spline_runs_on_along_its_tangents() {
    let spline = BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[-3.,0.5,0.],[-1.5,1.,0.],[0.,0.6,0.],[1.5,0.,0.],[3.,0.5,0.]]).unwrap();
    let frame = Frame::new([0.,0.,0.],[0.,0.,1.],[1.,0.,0.]);
    let swept = Surface::Extrusion(frame,Arc::new(Curve::BSpline(Arc::new(spline.clone()))));
    let tangent = |t: f64| { let e = if t < 0. { 0. } else { 1. }; let (x,d) = spline.d1(e); [x[0]+d[0]*(t-e),x[1]+d[1]*(t-e)] };
    for t in [-0.4,-0.1,1.05,1.3] {
        let [x,y] = tangent(t);
        let p = swept.point([t,2.]);
        assert!(cad_kernel::space::distance(p,[x,y,2.]) <= 1e-12,"at {t}: {p:?}");
        let uv = swept.inverse(p);
        assert!((uv[0]-t).abs() <= 1e-9 && (uv[1]-2.).abs() <= 1e-9,"at {t}: {uv:?}");
        // a point off it, square to the tangent: its signed distance and the offset's
        let (_,d) = spline.d1(if t < 0. { 0. } else { 1. });
        let n = cad_kernel::space::unit([d[1],-d[0],0.]);
        let q = cad_kernel::space::add(p,cad_kernel::space::scale(n,0.3));
        assert!((swept.implicit(q).abs()-0.3).abs() <= 1e-9,"at {t}: {}",swept.implicit(q));
        let off = swept.parallel(0.3*swept.implicit(q).signum(),1e-9).and_then(|o| o.surface()).unwrap();
        assert!(off.implicit(q).abs() <= 1e-9,"at {t}: the offset {}",off.implicit(q));
    }
}

/// **A spline run on past its ends is the curve it was**: swept along one line, the two are one
/// surface (a face's strip carried on past its edge is the face's surface), and a spline that is
/// not the same over the domain they share is not.
#[test]
fn a_spline_run_on_is_the_same_surface() {
    let spline = BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[-3.,0.5,0.],[-1.5,1.,0.],[0.,0.6,0.],[1.5,0.,0.],[3.,0.5,0.]]).unwrap();
    let on = spline.run_on(4.);
    assert_eq!(on.domain()[1]-on.domain()[0] > 1.,true);
    for t in [0.,0.2,0.5,0.9,1.] {
        assert!(cad_kernel::space::distance(on.point(t),spline.point(t)) <= 1e-12,"at {t}");
    }
    let frame = Frame::new([0.,0.,0.],[0.,0.,1.],[1.,0.,0.]);
    let swept = |b: BSpline| Surface::Extrusion(frame,Arc::new(Curve::BSpline(Arc::new(b))));
    assert!(cad_kernel::ssi::same(&swept(spline.clone()),&swept(on.clone()),1e-9));
    assert!(cad_kernel::ssi::same(&swept(on),&swept(spline.clone()),1e-9));
    let mut bent = spline.clone();
    bent.poles[2][1] += 0.01;
    assert!(!cad_kernel::ssi::same(&swept(bent.run_on(4.)),&swept(spline),1e-9));
}

/// What a round of radius `r` along a wall takes off at a crease turning it by `th` (radians, toward
/// the body positive) under a plane face across, beyond the corner's section `S = (1 − π/4) r²`
/// along each wall's length to the crease. Turned toward the body, the ball touching both walls
/// and the face stands still while the run turns (`mitre_at`'s pivot): each run is cut off at its
/// section through that centre, `r tan(θ/2)` short of the crease, and between the two the corner
/// they leave, the kite of the walls and the sections `r` deep, `r³ tan(θ/2)`, less the ball's
/// wedge of `θ` over its middle, `θ r³ / 3`. Turned away, the two cylinders are mitred at the
/// plane bisecting the crease, the mitre adding what it takes from the fibres standing in from the
/// wall, `−2 tan(θ/2) S ȳ`, `ȳ = r (10 − 3π) / (3 (4 − π))` the section's middle's depth. The two
/// agree to first order in `θ`: `−θ r³ (5/6 − π/4)`.
fn turned(th: f64,r: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let area = (1.-pi/4.)*r*r;
    let t = (th/2.).tan();
    if th > 0. { -2.*r*t*area+r*r*r*(t-th/3.) } else { -2.*t*area*r*(10.-3.*pi)/(3.*(4.-pi)) }
}

/// **A rim turning at a crease of a few degrees is one run** (#1154 item 3): a box whose front is
/// broken 3° along a vertical line, its top rim rounded by one call. Both edges are rolled, and the
/// round is the two cylinders joined where the ball pivots at the crease (`turned`). Bent the other
/// way (#1159), the crease reflex, the two are mitred, which adds what it took: each run was cut
/// off by the other's wall, which crossed it lengthwise over the whole stretch the wall bends off
/// by, and 11.05 was taken off where the round takes 12.88.
#[test]
fn a_rim_turning_at_a_shallow_crease_is_one_run() {
    let (l,w,h,r) = (30.,10.,5.,1.);
    for bend in [3.,4.5,-3.,-4.5] {
        let th = f64::to_radians(bend);
        let (c,s) = (th.cos(),th.sin());
        let corners: [V;5] = [[-l,0.,0.],[0.,0.,0.],[l*c,l*s,0.],[l*c-w*s,l*s+w*c,0.],[-l,w,0.]];
        let edges = (0..5).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%5]}).collect();
        let mut b = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,h).unwrap();
        b.rename_faces(|i,n| *n = format!("face {i}").into());
        let round = cad_kernel::fillet::roll(&b,[-l/2.,0.,h],r,tolerance(b.size())).unwrap();
        assert_eq!(round.chain.len(),2,"bent {bend}°: {:?}",round.chain);
        // the spine, joined where the ball touches both walls: everywhere `r` under the top and
        // from the nearer wall (bent away from the ball, the farther), across the crease too
        let [t0,t1] = round.spine.domain();
        for k in 0..=200 {
            let p = round.spine.point(t0+(t1-t0)*k as f64/200.);
            let walls = [p[1],-p[0]*s+p[1]*c];
            let wall = if bend > 0. { walls[0].min(walls[1]) } else { walls[0].max(walls[1]) };
            assert!((p[2]-(h-r)).abs() <= 1e-9 && (wall-r).abs() <= 1e-9,"bent {bend}°: the spine at {p:?}");
        }
        let rounded = combined(&b,&round.piece,Op::Cut,0.).unwrap();
        rounded.check(1e-7).unwrap();
        let area = (1.-std::f64::consts::PI/4.)*r*r;
        let exact = 2.*l*area+turned(th,r);
        let taken = volume(&b)-volume(&rounded);
        assert!((taken-exact).abs() <= 1e-9*volume(&b),"bent {bend}°: {taken} taken off, the closed form {exact}");
    }
}

/// **A rim turning twice across a narrow face is one run** (#1159): a box whose front turns 4° onto
/// a face 2 wide and 7.5° more onto a second wall — #3DBenchy's bow, whose rims turn from the wall
/// onto a narrow face and on onto a net, by 2.6° to 7.6° — its top rim rounded by one call, the
/// creases turned both ways. All three edges are in the run, and the round is the three prisms of
/// the corner's section `S` along the front's three lengths, joined at each crease (`turned`).
#[test]
fn a_rim_turning_twice_across_a_narrow_face_is_one_run() {
    let (l,narrow,w,h,r) = (30.,2.,10.,5.,1.);
    for sign in [1.,-1.] {
        let turns = [4f64.to_radians()*sign,7.5f64.to_radians()*sign];
        let way = |a: f64| [a.cos(),a.sin(),0.];
        let at = |p: V,a: f64,d: f64| { let u = way(a); [p[0]+d*u[0],p[1]+d*u[1],0.] };
        let (a,b) = (turns[0],turns[0]+turns[1]);
        let p1 = at([0.,0.,0.],a,narrow);
        let p2 = at(p1,b,l);
        let p3 = at(p2,b+std::f64::consts::FRAC_PI_2,w);
        let corners: [V;6] = [[-l,0.,0.],[0.,0.,0.],p1,p2,p3,[-l,w,0.]];
        let edges = (0..6).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%6]}).collect();
        let mut body = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,h).unwrap();
        body.rename_faces(|i,n| *n = format!("face {i}").into());
        let round = cad_kernel::fillet::roll(&body,[-l/2.,0.,h],r,tolerance(body.size())).unwrap();
        assert_eq!(round.chain.len(),3,"turned {sign}: {:?}",round.chain);
        let rounded = combined(&body,&round.piece,Op::Cut,0.).unwrap();
        rounded.check(1e-7).unwrap();
        let area = (1.-std::f64::consts::PI/4.)*r*r;
        let exact = (2.*l+narrow)*area+turns.iter().map(|&t| turned(t,r)).sum::<f64>();
        let taken = volume(&body)-volume(&rounded);
        assert!((taken-exact).abs() <= 1e-9*volume(&body),"turned {sign}: {taken} taken off, the closed form {exact}");
    }
}

/// **The run that never returned** (#1154 item 3): a slab 20 long whose front is a spline bowing
/// out and curling back in at its end, where a plane wall goes on out of its line by 15°. The ball
/// was rolled on past the end along the spline's spine, which held its point at the end of its
/// domain, and never cleared the wall: the search ran past ten minutes. The spine now runs on along
/// the wall's tangent, the run clears the wall within the spine it has, and the round is built.
#[test]
fn a_run_past_a_wall_curling_in_returns() {
    let s = BSpline::new(3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![[0.,0.,0.],[20./3.,-1.,0.],[40./3.,0.,0.],[20.,0.,0.]]).unwrap();
    let a = f64::to_radians(15.);
    let e = [20.+10.*a.cos(),10.*a.sin(),0.];
    let edges = vec![ProfileEdge::Spline(Arc::new(s)),ProfileEdge::Line {a:[20.,0.,0.],b:e},
        ProfileEdge::Line {a:e,b:[e[0],8.,0.]},ProfileEdge::Line {a:[e[0],8.,0.],b:[0.,8.,0.]},
        ProfileEdge::Line {a:[0.,8.,0.],b:[0.,0.,0.]}];
    let mut b = prism(&Profile {origin:[0.,0.,0.],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,5.).unwrap();
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    let removed = taken(&b,[10.,-0.75,5.]);
    // (the corner's section along the 20 of front, and a little of the wedge past its end)
    let corner = 1.-std::f64::consts::PI/4.;
    assert!(removed > corner*19. && removed < corner*22.,"{removed}");
}

/// **A rim turning at a crease that slants across the face across** (#1159): the bent box of
/// `a_rim_turning_at_a_shallow_crease_is_one_run` with its top tilted `±25°` along the run, so
/// that the crease, upright, meets it slanting, and its ends square to the rim's two edges, each
/// `l` long. Where the ball pivots, the crease leaves the cell between the two runs' sections not
/// through the top but through one run's section, the vertex inside that run's piece
/// (`pivot_cell`): that piece is kept within the other wall, and the cell between the sections is
/// the walls', the top's and the plane through both walls' touches, less the ball. Rolled from
/// either edge — the crease leaving through this run's section or the next one's — the round is the
/// same, its spine `r` under the top and from the nearer wall throughout; and it takes off each
/// edge's section along its length, to within the corner's hundredth of `r³`.
#[test]
fn a_rim_turning_at_a_slanted_crease_is_one_run() {
    let (l,w,h,r) = (30.,10.,30.,1.);
    let th = f64::to_radians(4.5);
    let (c,s) = (th.cos(),th.sin());
    let pi = std::f64::consts::PI;
    for tilt in [25f64,-25.] {
        let (tc,ts) = (tilt.to_radians().cos(),tilt.to_radians().sin());
        let big = 2.*l;
        let corners: [V;5] = [[-big,0.,0.],[0.,0.,0.],[big*c,big*s,0.],[big*c-w*s,big*s+w*c,0.],[-big,w,0.]];
        let edges = (0..5).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%5]}).collect();
        let prism = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,2.*h).unwrap();
        // (the top: the plane through `(0, 0, h)` tilted along `x`; each end square to its edge,
        // `l` along it from the crease)
        let vertex = [0.,0.,h];
        let ways = [[-tc,0.,-ts],[c,s,c*ts/tc]].map(|u: V| { let n = (u[0]*u[0]+u[1]*u[1]+u[2]*u[2]).sqrt(); u.map(|x| x/n) });
        let mut b = cad_kernel::build::kept(&prism,vertex,[ts,0.,-tc],0.).unwrap();
        for u in ways {
            b = cad_kernel::build::kept(&b,[vertex[0]+l*u[0],vertex[1]+l*u[1],vertex[2]+l*u[2]],u.map(|x| -x),0.).unwrap();
        }
        b.rename_faces(|i,n| *n = format!("face {i}").into());
        let top = |p: V| tc*(p[2]-h)-ts*p[0];
        let mut taken = Vec::new();
        for u in ways {
            let at = [vertex[0]+0.5*l*u[0],vertex[1]+0.5*l*u[1],vertex[2]+0.5*l*u[2]];
            let round = cad_kernel::fillet::roll(&b,at,r,tolerance(b.size())).unwrap();
            assert_eq!(round.chain.len(),2,"tilted {tilt}° from {at:?}: {:?}",round.chain);
            let [t0,t1] = round.spine.domain();
            for k in 0..=200 {
                let p = round.spine.point(t0+(t1-t0)*k as f64/200.);
                let wall = p[1].min(-p[0]*s+p[1]*c);
                assert!((top(p)+r).abs() <= 1e-9 && (wall-r).abs() <= 1e-9,"tilted {tilt}° from {at:?}: the spine at {p:?}");
            }
            let rounded = combined(&b,&round.piece,Op::Cut,0.).unwrap();
            rounded.check(1e-7).unwrap();
            taken.push(volume(&b)-volume(&rounded));
        }
        assert!((taken[0]-taken[1]).abs() <= 1e-9*volume(&b),"tilted {tilt}°: {taken:?} taken off from either edge");
        // (each edge's section: the corner of its wall and the top, `r² cot(α/2) − r² (π − α)/2` at
        // their dihedral angle `α`, square on the front and opened by `asin(sin θ sin tilt)` on the
        // wall turned)
        let section = |alpha: f64| r*r/(alpha/2.).tan()-r*r*(pi-alpha)/2.;
        let near = l*(section(pi/2.)+section(pi-(-s*ts).acos()));
        assert!((taken[0]-near).abs() <= 0.01*r*r*r,"tilted {tilt}°: {} taken off, the sections {near}",taken[0]);
    }
}
