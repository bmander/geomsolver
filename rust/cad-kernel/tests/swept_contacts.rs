//! **A face's contact under a constant twist, in pieces** (#880 Q1b S1, `brep::swept::contacts`,
//! docs/swept-solid-design.md §13): the zero set of `g = n · v` over a face's parameters, for any
//! surface. Held to what is known apart from the reading: every point of a piece on `g = 0` and in its
//! face; no change of sign of `g` on a grid four times finer without a piece beside it (the set read
//! whole); on a face turned about its own axis, each ring's two closed-form roots (`ring_contact`)
//! on a piece, within the tolerance; and a face the motion keeps in its own surface read whole.
use cad_kernel::build::{disc,prism,revolve,torus};
use cad_kernel::geom::Surface;
use cad_kernel::query::Located;
use cad_kernel::swept::contacts::{Contact,Piece,face_contact,CELLS};
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Twist};
use cad_kernel::util::space::{distance,segment_distance};

type V = [f64;3];

/// The tolerance pieces are read within, and the model's size it is a part of.
const TOL: f64 = 1e-5;

/// The screw of brep-bench's `swept/torus-screwed-through-rod` and `v-wheel-screwed-through-rod`:
/// about z, rising 30 a turn.
fn rod_screw() -> Screw { Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:30.} }

/// The torus of `torus-screwed-through-rod`: radii 6 and 2 about (11.5, 0, 0), leaning by the helix
/// angle of the point (5.5, 0, 0).
fn leaning_torus() -> Brep {
    let h = (std::f64::consts::TAU*5.5/30.).atan();
    torus([11.5,0.,0.],[0.,h.cos(),-h.sin()],6.,2.).unwrap()
}

/// The V wheel of `v-wheel-screwed-through-rod`: a triangle revolved about the axis through (14, 0, 0)
/// leaning by the helix angle of (4.5, 0, 0): two cones meeting in a sharp rim, and a bore.
pub(crate) fn v_wheel() -> Brep {
    let h = (std::f64::consts::TAU*4.5/30.).atan();
    let axis = [0.,h.cos(),-h.sin()];
    let half = cad_kernel::util::space::scale(axis,2.5*30f64.to_radians().tan());
    let back = [6.5,0.,0.];
    let tri = crate::swept_rings::polygon(&[[4.,0.,0.],cad_kernel::util::space::add(back,half),cad_kernel::util::space::add(back,cad_kernel::util::space::scale(half,-1.))]);
    revolve(&tri,[14.,0.,0.],axis,std::f64::consts::TAU).unwrap()
}

/// Every face's contact under `twist`, its pieces' faces read.
fn contacts(tool: &Brep,located: &Located,twist: &Twist) -> Vec<(usize,Contact)> {
    (0..tool.faces().len()).map(|fi| (fi,face_contact(tool,located,fi,twist,TOL,CELLS))).collect()
}

/// **Each piece is on the contact and in its face**: `g` within rounding of nought at every point
/// (beside its greatest over the face), the point on the surface at its parameters, and in the face.
fn on_contact(tool: &Brep,located: &Located,twist: &Twist,fi: usize,pieces: &[Piece]) {
    let s = &tool.faces()[fi].surface;
    let [lo,hi] = located.parameter_box(fi);
    let most = (0..=40).flat_map(|i| (0..=40).map(move |j| [lo[0]+(hi[0]-lo[0])*i as f64/40.,lo[1]+(hi[1]-lo[1])*j as f64/40.]))
        .filter_map(|uv| s.normal_velocity(uv,twist)).fold(0f64,|m,x| m.max(x.abs()));
    for p in pieces {
        assert!(p.uv.len() >= 2,"face {fi}: a piece of one point");
        for (k,&uv) in p.uv.iter().enumerate() {
            let g = s.normal_velocity(uv,twist).unwrap();
            assert!(g.abs() <= 1e-9*most,"face {fi}: g = {g:e} at {uv:?} (its greatest {most:e})");
            assert!(distance(s.point(uv),p.points[k]) <= 1e-12*(1.+tool.size()));
            // (an end on the boundary lies on it, read either way)
            let inner = k > 0 && k+1 < p.uv.len();
            if inner { assert!(located.holds_parameters(fi,uv),"face {fi}: a piece's point {uv:?} outside it") }
        }
    }
}

/// **The set read whole**: on a grid four times finer than the reading's, every cell edge inside the
/// face where `g` changes sign has a piece's point within a cell of it.
fn complete(tool: &Brep,located: &Located,twist: &Twist,fi: usize,pieces: &[Piece]) {
    let s = &tool.faces()[fi].surface;
    let [lo,hi] = located.parameter_box(fi);
    let n = 4*CELLS;
    let cell = [(hi[0]-lo[0])/n as f64,(hi[1]-lo[1])/n as f64];
    let at = |i: usize,j: usize| [lo[0]+cell[0]*i as f64,lo[1]+cell[1]*j as f64];
    let points: Vec<[f64;2]> = pieces.iter().flat_map(|p| p.uv.iter().copied()).collect();
    let mut missed = 0;
    for i in 0..n { for j in 0..=n {
        let (a,b) = (at(i,j),at(i+1,j));
        let (Some(ga),Some(gb)) = (s.normal_velocity(a,twist),s.normal_velocity(b,twist)) else { continue };
        if (ga < 0.) == (gb < 0.) || !located.holds_parameters(fi,a) || !located.holds_parameters(fi,b) { continue }
        let m = [(a[0]+b[0])/2.,(a[1]+b[1])/2.];
        let near = points.iter().any(|q| (q[0]-m[0]).abs() <= 1.5*cell[0]*4. && (q[1]-m[1]).abs() <= 1.5*cell[1]*4.);
        if !near { missed += 1 }
    } }
    assert_eq!(missed,0,"face {fi}: {missed} sign changes of g with no piece beside them");
}

/// **A face turned about its own axis agrees with its rings' closed form**: on rings across the face,
/// each root of `A cos u + B sin u + C` (`Surface::ring_contact`) inside the face within the tolerance
/// of a piece's polyline.
fn rings_agree(tool: &Brep,located: &Located,twist: &Twist,fi: usize,pieces: &[Piece]) -> usize {
    let s = &tool.faces()[fi].surface;
    let [lo,hi] = located.parameter_box(fi);
    let near_piece = |x: V| pieces.iter().any(|p| p.points.windows(2).any(|w| segment_distance(x,w[0],w[1]) <= TOL));
    let mut read = 0;
    for k in 1..60 {
        let v = lo[1]+(hi[1]-lo[1])*k as f64/60.;
        let Some(ring) = s.ring_contact(v,twist) else { continue };
        let (a,b,c) = (ring.a,ring.b,ring.c);
        let r = (a*a+b*b).sqrt();
        if !(r > c.abs()) { continue }
        let phase = b.atan2(a);
        for sign in [1.,-1.] {
            let u = phase+sign*(-c/r).acos();
            // on the face's branch of the turn
            let mut u = cad_kernel::geom::around(u,lo[0],std::f64::consts::TAU);
            if u > hi[0] { u -= std::f64::consts::TAU }
            if u < lo[0] || !located.holds_parameters(fi,[u,v]) { continue }
            let x = s.point([u,v]);
            assert!(near_piece(x),"face {fi}: the ring at v = {v}'s root u = {u} is on no piece");
            read += 1;
        }
    }
    read
}

/// **The leaning torus of `torus-screwed-through-rod` under its screw**: its one face's contact on
/// the contact, read whole, and on each ring at the closed form's two roots.
#[test]
fn a_leaning_torus_screwed_is_in_contact_where_its_rings_say() {
    let tool = leaning_torus();
    let twist = rod_screw().twist();
    let located = Located::new(&tool,TOL);
    let read = contacts(&tool,&located,&twist);
    let mut agreed = 0;
    for (fi,c) in &read {
        let Contact::Pieces(pieces) = c else { panic!("the torus is in contact all over") };
        assert!(!pieces.is_empty(),"the torus is in contact somewhere");
        on_contact(&tool,&located,&twist,*fi,pieces);
        complete(&tool,&located,&twist,*fi,pieces);
        agreed += rings_agree(&tool,&located,&twist,*fi,pieces);
    }
    assert!(agreed > 100,"{agreed} ring roots held");
}

/// **The V wheel of `v-wheel-screwed-through-rod` under its screw**: each of its cones' and its
/// bore's contact on the contact, read whole, and at its rings' closed-form roots.
#[test]
fn a_v_wheel_screwed_is_in_contact_where_its_rings_say() {
    let tool = v_wheel();
    let twist = rod_screw().twist();
    let mut faces_in_contact = 0;
    let located = Located::new(&tool,TOL);
    for (fi,c) in contacts(&tool,&located,&twist) {
        let Contact::Pieces(pieces) = c else { panic!("face {fi} is in contact all over") };
        if pieces.is_empty() { continue }
        faces_in_contact += 1;
        on_contact(&tool,&located,&twist,fi,&pieces);
        complete(&tool,&located,&twist,fi,&pieces);
        if matches!(tool.faces()[fi].surface,Surface::Cone(..) | Surface::Cylinder(..)) { rings_agree(&tool,&located,&twist,fi,&pieces); }
    }
    assert!(faces_in_contact >= 2,"{faces_in_contact} faces in contact");
}

/// **A box under a screw leaning to it**: each face a plane, its contact a line across it
/// (`Surface::plane_contact`), read on the contact and whole, each piece ending on the face's boundary.
#[test]
fn a_box_screwed_is_in_contact_along_lines_across_its_faces() {
    let tool = prism(&cad_kernel::build::square([8.,0.,-1.],[0.3,0.2,1.],1.5),0.,2.).unwrap();
    let twist = rod_screw().twist();
    let located = Located::new(&tool,TOL);
    for (fi,c) in contacts(&tool,&located,&twist) {
        let Contact::Pieces(pieces) = c else { panic!("face {fi} is in contact all over") };
        on_contact(&tool,&located,&twist,fi,&pieces);
        complete(&tool,&located,&twist,fi,&pieces);
        for p in &pieces {
            assert_eq!(p.ends,[cad_kernel::swept::contacts::End::Boundary;2],"face {fi}: a line across a plane ends on its boundary");
            // straight: every point on the chord between its ends
            let (a,b) = (p.points[0],*p.points.last().unwrap());
            assert!(p.points.iter().all(|&x| segment_distance(x,a,b) <= 1e-9),"face {fi}: a plane's contact is a line");
        }
    }
}

/// **A face the motion keeps in its own surface is read whole**: a drum's side turned about its own
/// axis, `n · v ≡ 0`.
#[test]
fn a_drum_turned_about_its_own_axis_is_in_contact_all_over_its_side() {
    let tool = prism(&disc([0.,0.,0.],[0.,0.,1.],3.),0.,4.).unwrap();
    let twist = Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.}.twist();
    let located = Located::new(&tool,TOL);
    let read = contacts(&tool,&located,&twist);
    let side = read.iter().find(|(fi,_)| matches!(tool.faces()[*fi].surface,Surface::Cylinder(..))).unwrap();
    assert!(matches!(side.1,Contact::Whole),"the side is in contact all over: {:?}",side.1);
}

/// **A piece carried over the roll is a sheet read back exactly** (#880 Q1b S3, `contacts::carried`,
/// `Blend::carried_uv`): the leaning torus's contact under its screw over `torus-screwed-through-rod`'s
/// roll, carried 456° — a closed curve more than a turn — cut into stretches (`stretches`), each a
/// sheet inverted at its own points to rounding (from the screw's invariants: radius and height along
/// the helix), the two end poses after them, and each two neighbouring stretches given to meet along
/// the rail they share, lying on both sheets (every two given their meeting:
/// `every_two_sheets_of_one_carry_are_given_the_paths_they_share`).
#[test]
fn a_contact_carried_over_the_roll_is_inverted_exactly_at_its_own_points() {
    use cad_kernel::swept::contacts::candidates;
    use cad_kernel::trajectory::Trajectory;
    let tool = leaning_torus();
    let path = Trajectory::Twist(rod_screw());
    let roll = [(-108f64).to_radians(),348f64.to_radians()];
    let (cands,given) = candidates(&tool,&path,roll,TOL).unwrap();
    let sheets = cands.len()-2;
    assert!(sheets >= 4,"the closed contact in four stretches at least: {sheets}");
    assert!(cands[..sheets].iter().all(|c| matches!(c.faces()[..],[ref f] if f.surface.defined::<cad_kernel::blend::Blend>().is_some())),"each stretch one sheet");
    assert!(cands[sheets..].iter().all(|c| matches!(c.faces()[0].surface,Surface::Torus(..))),"the end poses last");
    assert_eq!(given.len(),sheets*(sheets-1)/2+2*sheets,"every two sheets given their meeting, and each sheet its meeting with each end pose");
    for c in &cands[..sheets] {
        let sheet = &c.faces()[0].surface;
        for i in 0..=10 { for j in 0..=10 {
            let uv = [i as f64/10.,j as f64/10.];
            let p = sheet.point(uv);
            let back = sheet.inverse(p);
            assert!(distance(sheet.point(back),p) <= 1e-9,"a sheet at {uv:?} read back at {back:?}");
        } }
    }
    // each neighbour's rail, its given's first curve
    let rails = given.iter().filter(|g| g.curves.first().is_some_and(|c| {
        let Some(&cad_kernel::blend::Iso {u,..}) = c.defined::<cad_kernel::blend::Iso>() else { return false };
        u == 1. || u == 0.
    }));
    assert!(rails.clone().count() >= sheets,"each two neighbours of a closed piece given their rail");
    for (k,g) in rails.enumerate() {
        for c in &g.curves[..1] {
            for s in &g.surfaces {
                let off = (0..=100).map(|i| s.implicit(c.point(i as f64/100.)).abs()).fold(0f64,f64::max);
                assert!(off <= 1e-7,"rail {k} off a sheet it is given on by {off:e}");
            }
        }
    }
}

/// **A branch arriving at a touch along an edge joins it** (#880 Q1b, `boolean::landing`): the
/// stretch of the leaning torus's carried contact that runs back through the start pose touches
/// that pose along its rim, and its re-entry into it — a transversal branch of the two's meeting —
/// runs to the rim, where the two part too slowly for a march to land. Followed down to the rim, it
/// ends there, one curve; before, it stopped short, the stop read as a touch of its own and its
/// other half-branches traced along the rim, and the arrangement's pieces did not close.
#[test]
fn a_contact_carried_back_through_its_start_pose_is_arranged_with_it() {
    use cad_kernel::boolean::arrangement;
    use cad_kernel::swept::contacts::candidates;
    use cad_kernel::trajectory::Trajectory;
    let tool = leaning_torus();
    let path = Trajectory::Twist(rod_screw());
    let roll = [(-108f64).to_radians(),348f64.to_radians()];
    let (cands,_) = candidates(&tool,&path,roll,TOL).unwrap();
    let start = &cands[cands.len()-2];
    if let Err(e) = arrangement(&[&cands[8],start],TOL) { panic!("the stretch through the start pose arranged with it: {e}") }
}

/// **A path two sections share at their ends is placed on the ends, whichever way the last digits
/// fall** (`contacts::shared_paths`): the leaning torus's four stretches end on their double point's
/// path, and carried over a roll begun a few degrees apart each two are given it exactly there. It
/// was given where the search closed: at one roll in six, 1e-12 to 6e-11 beside the end, by which
/// neither the rail nor the end was known for what it is.
#[test]
fn a_path_shared_at_two_sections_ends_is_given_on_the_ends() {
    use cad_kernel::blend::Iso;
    use cad_kernel::swept::contacts::candidates;
    use cad_kernel::trajectory::Trajectory;
    let path = Trajectory::Twist(rod_screw());
    for back in [0.,5.,7.,8.,12.] {
        let roll = [(-108f64-back).to_radians(),(348f64-back).to_radians()];
        let (_,given) = candidates(&leaning_torus(),&path,roll,TOL).unwrap();
        let at: Vec<f64> = given.iter().flat_map(|g| &g.curves).filter_map(|c| c.defined::<Iso>().map(|i| i.u)).collect();
        let beside: Vec<f64> = at.iter().copied().filter(|&u| u != 0. && u != 1. && (u <= 1e-9 || u >= 1.-1e-9)).collect();
        assert!(beside.is_empty() && at.iter().any(|&u| u == 0. || u == 1.),"rolled {back}° back, paths beside an end: {beside:?}");
    }
}

/// **Every two sheets of one carry are given the paths they share** (#880 Q1b, `contacts::candidates`'s
/// `shared_paths`): two sheets a screw sweeps from two curves meet only along whole helices of it,
/// where the curves cross — or touch — in its invariants, so each pair's meeting is given and not
/// sought. Of the leaning torus's stretches, every path given lies in both sheets (in each sheet's own
/// invariants, `Blend::carried_gap`: a crossing to rounding, a touch within the sections' fit, a
/// tenth of the tolerance). Its contact crosses itself at a double point (a saddle of the contact,
/// on the crossing of the torus's seams, where the grid's node hid it): cut there
/// (`face_contact`), four stretches end on that point's path, every two of them tangent there in
/// the invariants as every two branches through one point of the tool are, and every two are given
/// that path once — where Newton alone read a touch as five paths a hair apart, and the sections'
/// own fit, parting so slowly from it, crossed again 7e-3 along — and the four arrange with them.
#[test]
fn every_two_sheets_of_one_carry_are_given_the_paths_they_share() {
    use cad_kernel::boolean::arrangement_given;
    use cad_kernel::build::{prism,square};
    use cad_kernel::swept::contacts::candidates;
    use cad_kernel::trajectory::Trajectory;
    let tool = leaning_torus();
    let path = Trajectory::Twist(rod_screw());
    let roll = [(-108f64).to_radians(),348f64.to_radians()];
    let (cands,given) = candidates(&tool,&path,roll,TOL).unwrap();
    let blend = |s: &Surface| s.defined_shared::<cad_kernel::blend::Blend>().expect("a sheet");
    let mut paths = 0;
    for g in given.iter().filter(|g| g.surfaces.iter().all(|s| s.defined::<cad_kernel::blend::Blend>().is_some())) {
        for c in &g.curves {
            if c.defined::<cad_kernel::blend::Iso>().is_none() { panic!("a path of the carry") }
            paths += 1;
            for s in &g.surfaces {
                for k in 0..=8 {
                    let (gap,_) = blend(s).carried_gap(c.point(k as f64/8.)).unwrap();
                    assert!(gap <= 0.1*TOL,"a given path {gap:e} off a sheet's paths");
                }
            }
        }
    }
    let sheets = cands.len()-2;
    assert!(paths > sheets,"the sheets cross back over one another, beyond their rails: {paths} paths");
    // the double point: where the most sections end — four stretches, those of them that bound
    // (`contacts::buried` leaves out the ones that do not)
    let ends: Vec<(usize,[f64;3])> = (0..sheets).flat_map(|k| { let a = blend(&cands[k].faces()[0].surface).a.clone(); [(k,a.point(0.)),(k,a.point(1.))] }).collect();
    let count = |p: [f64;3]| ends.iter().filter(|&&(_,q)| distance(p,q) <= 1e-9).count();
    let at = ends.iter().map(|&(_,p)| p).max_by_key(|&p| count(p)).filter(|&p| count(p) >= 2)
        .expect("the contact cut at its double point, its stretches ending there");
    let four: Vec<usize> = ends.iter().filter(|&&(_,q)| distance(at,q) <= 1e-9).map(|&(k,_)| k).collect();
    let key = |s: &Surface| s.point([0.37,0.61]);
    let of = |i: usize,j: usize| given.iter().find(|g| {
        let (a,b) = (key(&g.surfaces[0]),key(&g.surfaces[1]));
        let (x,y) = (key(&cands[i].faces()[0].surface),key(&cands[j].faces()[0].surface));
        (a == x && b == y) || (a == y && b == x)
    }).expect("every two sheets given their meeting").clone();
    let mut among = Vec::new();
    for (n,&i) in four.iter().enumerate() { for &j in &four[n+1..] {
        let g = of(i,j);
        let on = g.curves.iter().filter(|c| c.defined::<cad_kernel::blend::Iso>().is_some_and(|i| i.u == 0. || i.u == 1.)).count();
        assert_eq!(on,1,"stretches {i} and {j} given the double point's path once: {:?}",g.curves.iter().map(|c| c.defined::<cad_kernel::blend::Iso>().map_or(-1.,|i| i.u)).collect::<Vec<_>>());
        among.push(g);
    } }
    let domain = prism(&square([0.,0.,-30.],[0.,0.,1.],40.),0.,90.).unwrap();
    let operands: Vec<_> = four.iter().map(|&k| &cands[k]).collect();
    if let Err(e) = arrangement_given(&domain,&operands,&among,TOL) { panic!("the double point's four stretches arranged with their paths: {e}") }
}

/// **Each sheet is given its whole meeting with the tool at each end of the roll** (#880 Q1b,
/// `contacts::pose_meeting`): the sheet touches the pose its own end is carried to along that end's
/// rim, its distance from it `(v − e)² h` across, so what of it passes back into the tool there is
/// the zero set of `h`, read in the sheet's own parameters — a curve where a march reached the rim
/// only as a step it could not land. Every curve given lies on both surfaces within the
/// tolerance; and at the contact's double point, where every sheet and the pose are tangent, a
/// branch leaves the corner of a stretch ending there from the corner, to rounding, not from a hair
/// beside it on the rim or the rail.
#[test]
fn each_sheet_is_given_its_meeting_with_the_tool_at_each_end() {
    use cad_kernel::swept::contacts::candidates;
    use cad_kernel::trajectory::Trajectory;
    let tool = leaning_torus();
    let path = Trajectory::Twist(rod_screw());
    let roll = [(-108f64).to_radians(),348f64.to_radians()];
    let (cands,given) = candidates(&tool,&path,roll,TOL).unwrap();
    let sheets = cands.len()-2;
    let poses = [&cands[sheets].faces()[0].surface,&cands[sheets+1].faces()[0].surface];
    let posed: Vec<_> = given.iter().filter(|g| matches!(g.surfaces[1],Surface::Torus(..))).collect();
    assert_eq!(posed.len(),2*sheets,"each sheet given its meeting with each end pose");
    let mut worst = 0f64;
    for g in &posed {
        for c in &g.curves {
            for k in 0..=32 {
                let p = c.point(k as f64/32.);
                for s in &g.surfaces { worst = worst.max(s.implicit(p).abs()); }
            }
        }
    }
    assert!(worst <= TOL,"the meetings given lie on both surfaces: {worst:e} off");
    assert!(posed.iter().any(|g| !g.curves.is_empty()),"the sheets pass back into the tool at its ends");
    // the four stretches ending at the double point: a branch leaving each pose's corner from it
    let blend = |s: &Surface| s.defined_shared::<cad_kernel::blend::Blend>().expect("a sheet");
    let ends: Vec<[f64;3]> = (0..sheets).flat_map(|k| { let a = blend(&cands[k].faces()[0].surface).a.clone(); [a.point(0.),a.point(1.)] }).collect();
    let count = |p: [f64;3]| ends.iter().filter(|&&q| distance(p,q) <= 1e-9).count();
    let at = *ends.iter().max_by_key(|&&p| count(p)).filter(|&&p| count(p) >= 2).expect("the double point");
    let meeting = count(at);
    let mut from_corner = 0;
    for g in &posed {
        let b = blend(&g.surfaces[0]);
        let e = if g.surfaces[1] == *poses[0] { 0. } else { 1. };
        let corner = b.carry.at(at,e);
        from_corner += g.curves.iter().filter(|c| [c.point(0.),c.point(1.)].iter().any(|&p| distance(p,corner) <= 1e-9)).count();
    }
    assert!(from_corner >= meeting,"branches leave the double point's corners from them exactly: {from_corner} for {meeting} stretches");
}

/// **The rod grooved by the leaning torus screwed along it** (#880 Q1b S4's gate; brep-bench's
/// `swept/torus-screwed-through-rod`): the candidates trimmed by membership into the closed sweep,
/// judged by the sweep's definition, and cut from the rod, held to the groove's volume computed
/// apart from the build — the groove's section square to the axis the same at every height, turned,
/// so the cut is 20 A, A the rod's disc covered at radius ρ by the helical heights `z − c φ` the
/// torus's exact signed distance reaches, over `c` (`scratch: groove.py`, Gauss–Legendre in ρ over
/// [3.5, 5], each height's depth by golden section over a turn, converged at 12 and 24 points to
/// 1460.6300031715 left of the rod). Built to 1e-5 and to 1e-6, each within ten tolerances of it.
#[test]
fn a_rod_grooved_by_a_leaning_torus_screwed_along_it_is_its_volume() {
    use cad_kernel::boolean::{combined,Op};
    use cad_kernel::swept::contacts::candidates;
    use cad_kernel::swept::trim::{trimmed,Trim};
    let Case {blank,tool,path,roll,bar,volume:known,..} = torus_case();
    let rod = blank.unwrap();
    let size = tool.size();
    for tol in [TOL,0.1*TOL] {
        let (cands,given) = candidates(&tool,&path,roll,tol).unwrap();
        let (swept,_) = trimmed(&tool,&path,roll,&cands,&given,bar,tol,Trim {resolution:size/32.,hair:4.*tol,reach:None,plug:false,by_burial:false})
            .unwrap_or_else(|e| panic!("the sweep trimmed to {tol:e}: {e:?}"));
        let grooved = combined(&rod,&swept,Op::Cut,tol).unwrap();
        let volume = cad_kernel::props::volume(&grooved);
        assert!((volume-known).abs() <= 10.*tol,"to {tol:e}, the grooved rod's volume {volume}, apart from the build {known}");
    }
}

/// **A sharp edge's fan in contact, in stretches** (#880 Q1b S2's gate, `contacts::fan_runs`): on
/// each sharp rim of the V wheel and of the leaning drum under their screws, each stretch ends where
/// `n · v` of one of the edge's two faces is nought (within the tolerance, against the speed), the
/// two faces' `n · v` differ in sign inside every stretch and agree between them, on a grid a
/// hundred times finer than the stretches; and each tool has a stretch.
#[test]
fn a_sharp_edges_fan_is_in_contact_between_its_faces_contacts() {
    use cad_kernel::swept::contacts::{fan_runs,sharp_edges};
    use cad_kernel::topo::EdgeCurve;
    for Case {what,tool,path,..} in [v_wheel_case(),drum_case()] {
        let twist = path.screw().unwrap().twist();
        let mut stretches = 0;
        for (e,[f1,f2]) in sharp_edges(&tool).unwrap() {
            let edge = &tool.edges()[e];
            let EdgeCurve::Curve(curve) = &edge.curve else { continue };
            let [t0,t1] = edge.t;
            let at = |t: f64| curve.point(if t > t1 { t-(t1-t0) } else { t });
            let nv = |f: usize,t: f64| { let p = at(t); cad_kernel::util::space::dot(tool.faces()[f].outward(p).unwrap(),twist.velocity(p)) };
            let speed = |t: f64| cad_kernel::util::space::norm(twist.velocity(at(t)));
            let runs = fan_runs(&tool,e,[f1,f2],&twist);
            let closed = edge.closed();
            for run in &runs {
                for t in *run {
                    if !closed && (t == t0 || t == t1) { continue }
                    let least = nv(f1,t).abs().min(nv(f2,t).abs());
                    assert!(least <= TOL*speed(t),"{what}: a stretch of edge {e} ends at {t} where n · v is {least}");
                }
            }
            stretches += runs.len();
            let inside = |t: f64| runs.iter().any(|r| (r[0]..=r[1]).contains(&t) || (r[0]..=r[1]).contains(&(t+(t1-t0))));
            let n = 51_200;
            for k in 0..=n {
                let t = t0+(t1-t0)*k as f64/n as f64;
                let fan = nv(f1,t)*nv(f2,t);
                let near = runs.iter().flatten().any(|&r| (r-t).abs() <= 1e-3*(t1-t0) || (r-(t1-t0)-t).abs() <= 1e-3*(t1-t0));
                if near { continue }
                assert_eq!(fan < 0.,inside(t),"{what}: edge {e} at {t}, the faces' n · v {} and {}",nv(f1,t),nv(f2,t));
            }
        }
        assert!(stretches > 0,"{what}: a fan in contact");
    }
}

/// One of S4's three bench cases (#880 Q1b): the blank, the tool, its screw and roll, the mesh's bar,
/// and the volume of the blank less the sweep computed apart from the build, with how closely that
/// reading is known.
pub(crate) struct Case { pub(crate) what: &'static str,pub(crate) blank: Option<Brep>,pub(crate) tool: Brep,
    pub(crate) path: cad_kernel::trajectory::Trajectory,pub(crate) roll: [f64;2],pub(crate) bar: f64,
    pub(crate) volume: f64,pub(crate) known: f64 }

/// The rod of `torus-screwed-through-rod` and `v-wheel-screwed-through-rod`.
fn rod() -> Brep { prism(&disc([0.;3],[0.,0.,1.],5.),0.,20.).unwrap() }

/// `torus-screwed-through-rod`: the groove's volume by the helical heights the torus reaches at
/// each radius (`a_rod_grooved_by_a_leaning_torus_screwed_along_it_is_its_volume`).
fn torus_case() -> Case {
    Case {what:"the torus",blank:Some(rod()),tool:leaning_torus(),path:cad_kernel::trajectory::Trajectory::Twist(rod_screw()),
        roll:[(-108f64).to_radians(),348f64.to_radians()],bar:0.01,volume:1460.6300031715,known:1e-9}
}

/// `v-wheel-screwed-through-rod`: each point of the rod cut where its helical invariants
/// `(ρ, z − c φ)` lie in the wheel's shadow, the radii integrated by Gauss–Legendre — 1554.3809694 at
/// forty points, moving by 1e-5 a doubling, so known to a few millionths.
fn v_wheel_case() -> Case {
    Case {what:"the V wheel",blank:Some(rod()),tool:v_wheel(),path:cad_kernel::trajectory::Trajectory::Twist(rod_screw()),
        roll:[(-144f64).to_radians(),384f64.to_radians()],bar:0.01,volume:1554.3809694,known:1e-5}
}

/// `drum-leaning-to-a-screw`: a cylinder of radius 0.8 and length 3 about (10, 0, 0), its axis
/// leaning 25° toward +y, screwed about z rising 1 a turn from −140° to 140° through a ring sector
/// (radii 8 to 12, z from −1 to 1, 0° to 60°). The sector less the sweep, apart from the build: the
/// strip of helical heights the drum's shadow covers at each radius integrated by eight-point
/// Gauss–Legendre over sixteen pieces of each panel between the strip's kinks (where its shadow
/// splits and where its ends cross the window's), each panel's ends tamed by a cosine (over eight
/// pieces, 2e-10 less).
fn drum_case() -> Case {
    let section = crate::swept_rings::polygon(&[[8.,0.,-1.],[12.,0.,-1.],[12.,0.,1.],[8.,0.,1.]]);
    let sector = revolve(&section,[0.;3],[0.,0.,1.],std::f64::consts::FRAC_PI_3).unwrap();
    let (s,c) = 25f64.to_radians().sin_cos();
    let along = [0.,s,c];
    let drum = prism(&disc(cad_kernel::util::space::sub([10.,0.,0.],cad_kernel::util::space::scale(along,1.5)),along,0.8),0.,3.).unwrap();
    let turn = 140f64.to_radians();
    Case {what:"the drum",blank:Some(sector),tool:drum,
        path:cad_kernel::trajectory::Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:1.}),
        roll:[-turn,turn],bar:0.002,volume:50.2500186377,known:1e-9}
}

/// The case cut through the front door (`graph::cut_from`, or `closed` where it has no
/// blank) at `tol`, held to its volume within ten tolerances or what it is known to, and written as a
/// STEP file that reads back as the solid (the S4 gate's closed file).
fn cut_through_the_front_door(case: &Case,tol: f64) { cut_within(case,tol,|_| 10.*tol) }

impl Case {
    /// The kernel's own tolerance for the case: at the size of its blank or its tool, the greater.
    pub(crate) fn tolerance(&self) -> f64 { cad_kernel::geom::tolerance(self.blank.as_ref().map_or(0.,|b| b.size()).max(self.tool.size())) }
}

/// The case cut at the kernel's own tolerance, held to its volume within its boundary's area times it.
fn cut_within_its_area(case: &Case) {
    let tol = case.tolerance();
    cut_within(case,tol,|cut| tol*crate::brep::total_area(cut));
}

/// `cut_through_the_front_door`, its volume held within what `within` reads off the cut (or what the
/// volume is known to).
fn cut_within(case: &Case,tol: f64,within: impl Fn(&Brep) -> f64) {
    let cut = match &case.blank {
        Some(blank) => cad_kernel::graph::cut_from(blank,&case.tool,&case.path,case.roll,case.bar,tol),
        None => cad_kernel::swept::closed::closed(&case.tool,&case.path,case.roll,case.bar,tol),
    }.unwrap_or_else(|e| panic!("{}: {e:?}",case.what));
    let volume = cad_kernel::props::volume(&cut);
    let within = within(&cut).max(case.known);
    assert!((volume-case.volume).abs() <= within,"{}: the cut's volume {volume}, apart from the build {}",case.what,case.volume);
    let text = cad_kernel::step::write(&cut,"swept",tol,cad_kernel::step::Fit::Exact).unwrap();
    cad_kernel::step_check::verify(&text,&cad_kernel::step_check::Solid::of(&cut))
        .unwrap_or_else(|e| panic!("{}: its STEP: {e}",case.what));
}

/// **The front door takes a torus screwed along a rod** (#880 Q1b S4, `graph::cut_from`):
/// the closed class refuses a torus by what it is (`Curved`), and the contact's road — candidates,
/// trimmed by membership, judged, and cut from the blank — builds it, to the groove's volume computed
/// apart from the build, and writes it as a STEP file that reads back as the solid.
#[test]
fn a_torus_screwed_through_a_rod_is_cut_through_the_front_door() { cut_through_the_front_door(&torus_case(),TOL) }

/// **The front door takes a V wheel screwed through a rod** (#880 Q1b S2 and S4, brep-bench's
/// `swept/v-wheel-screwed-through-rod`): the wheel's two cones meet in a sharp rim, whose stretch
/// where the cones' `n·v` differ in sign is the fan, carried as a sheet of its own.
#[test]
fn a_v_wheel_screwed_through_a_rod_is_cut_through_the_front_door() { cut_through_the_front_door(&v_wheel_case(),TOL) }

/// **The front door takes a drum leaning to a screw** (#880 Q1b S2 and S4, brep-bench's
/// `swept/drum-leaning-to-a-screw`): both rims' fans are carried as sheets.
#[test]
fn a_drum_leaning_to_a_screw_is_cut_through_the_front_door() { cut_through_the_front_door(&drum_case(),TOL) }

/// **S4's three cases at the kernel's own tolerance** (`geom::tolerance`, a billionth of the size,
/// what the bench builds them at): each cut through the front door, to its volume and a STEP file.
/// At it the leaning torus's sheet beside its rim read its rate across the rim by five-point
/// differences of `F` a thousandth of the roll apart, 2.7e-5 for its own 1e-8, and its branch there
/// stood 4e-8 off the tool (`pose_meeting`).
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute: three screwed sweeps at the kernel's tolerance")]
fn the_three_cases_are_cut_at_the_kernels_own_tolerance() {
    for case in [torus_case(),v_wheel_case(),drum_case()] {
        cut_through_the_front_door(&case,case.tolerance());
    }
}

/// The turn of brep-bench's spun and swung cases: about z, a radian a radian of the roll.
fn turn_about_z() -> cad_kernel::trajectory::Trajectory {
    cad_kernel::trajectory::Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.})
}

/// `rod-spun-about-a-line-through-it`: the rod `x ∈ [−3, 5]`, `y² + z² ≤ 1/4`, turned 120° about z.
/// Apart from the build: at height `z` (`w = √(r² − z²)`) and radius `ρ`, with `α = asin(w/ρ)`, the turn
/// sweeps the whole circle out to `ρ = 2w` (the two arcs' sweeps meeting there), then `2(2α + T)`
/// while the arcs about 0 and π both reach, out to `√(9 + w²)`, then `2α + T` out to `√(25 + w²)`;
/// with `∫ρ asin(w/ρ) dρ = ρ²/2 asin(w/ρ) + w/2 √(ρ² − w²)` each slice's area is closed, and the
/// height is integrated by Gauss–Legendre in `θ`, `z = r sin θ`: 41.685706292608 at sixteen points
/// and at a hundred and twenty-eight.
fn rod_spun_case() -> Case {
    Case {what:"the spun rod",blank:None,tool:prism(&disc([-3.,0.,0.],[1.,0.,0.],0.5),0.,8.).unwrap(),path:turn_about_z(),
        roll:[0.,120f64.to_radians()],bar:0.005,volume:41.685706292608,known:1e-9}
}

/// `ball-swung-across-its-own-center-line`: the ball of radius 2 about (1, 0, 0) turned 120° about z.
/// Apart from the build: at `(ρ, z)` its points on the circle are `|φ| ≤ acos k`, `k = (ρ² + z² − 3)/(2ρ)`,
/// and the turn sweeps `min(2π, 2 acos k + T)` of it; the volume is the integral of `ρ` times that,
/// split where the sweep closes the circle and where the slice leaves the axis, each panel's ends
/// tamed by a cosine (square roots at the ball's rim): 59.333194348871 from 32 points to 128.
fn ball_swung_case() -> Case {
    Case {what:"the swung ball",blank:None,tool:cad_kernel::build::sphere([1.,0.,0.],[0.,0.,1.],2.).unwrap(),path:turn_about_z(),
        roll:[0.,120f64.to_radians()],bar:0.01,volume:59.333194348871,known:1e-9}
}

/// `coin-turned-about-a-line-through-its-rim`: the disc `(x − 2)² + z² ≤ 4`, `0 ≤ y ≤ 1/2`, turned 90° about
/// z. Apart from the build: at `(ρ, z)`, `w = √(4 − z²)`, the disc's points on the circle are one arc
/// `[lo, hi]`, `lo = acos((2 + w)/ρ)` past `ρ = 2 + w` (else nought) and `hi = min(asin(1/(2ρ)),
/// acos((2 − w)/ρ))`, which the turn sweeps to `hi − lo + T`; the volume integrated over `ρ` split at
/// its kinks and over `z = 2 sin θ`, each panel's ends tamed by a cosine: 46.547001074918 at 32 and
/// 64 points.
fn coin_turned_case() -> Case {
    Case {what:"the turned coin",blank:None,tool:prism(&disc([2.,0.,0.],[0.,1.,0.],2.),0.,0.5).unwrap(),path:turn_about_z(),
        roll:[0.,90f64.to_radians()],bar:0.01,volume:46.547001074918,known:1e-9}
}

/// `pin-swung-through-ring-sector`: the pin `x ∈ [6, 11]`, `y² + z² ≤ 1/4`, turned about z from −140° to
/// 140°, cut from the ring sector of `drum_case`. Apart from the build: the turn reaches all of the
/// sector's 60° at each height `z` out to the radius `√(121 + w²)` of the pin's far corners, `w² = 1/4 −
/// z²`, so the slot is `(π/6) ∫ (121 + w² − 64) dz = (π/6)(57 + 1/6)` and the cut the sector's `80π/3`
/// less it, closed.
fn pin_swung_case() -> Case {
    let section = crate::swept_rings::polygon(&[[8.,0.,-1.],[12.,0.,-1.],[12.,0.,1.],[8.,0.,1.]]);
    let sector = revolve(&section,[0.;3],[0.,0.,1.],std::f64::consts::FRAC_PI_3).unwrap();
    let pi = std::f64::consts::PI;
    Case {what:"the swung pin",blank:Some(sector),tool:prism(&disc([6.,0.,0.],[1.,0.,0.],0.5),0.,5.).unwrap(),
        path:turn_about_z(),roll:[(-140f64).to_radians(),140f64.to_radians()],bar:0.005,
        volume:80.*pi/3.-pi/6.*(57.+1./6.),known:1e-9}
}

/// `cone-spun-about-a-line-through-it`: the cone with its point at `−2w`, `w = (cos 30°, 0, sin 30°)`,
/// opening at 50° to a base at `5w`, turned 150° about z. Apart from the build: at `(ρ, z)` a point of
/// the circle at `φ` stands `t = ρ cos 30° cos φ + z sin 30°` along the cone's axis and is in the cone
/// where `−2 ≤ t ≤ 5` and `ρ² + z² − t² ≤ tan²25° (t + 2)²`, so the cone holds the arcs of the
/// `t`-intervals that holds on, which the turn sweeps each on by `T`; the measure of their union
/// times `ρ`, integrated over `ρ` and `z` by adaptive Gauss–Kronrod from as many pieces each way:
/// 288.4950263 at a hundred-millionth over 64, 288.4950446 at a billionth over 128 and 288.4950501 at
/// a ten-billionth over 256, still rising by a third as much a step — so known to a hundred-thousandth,
/// its kinks (where the arcs' ends change what bounds them, merge, or leave the axis) what the
/// integration is slow on.
fn cone_spun_case() -> Case {
    let (s,c) = 30f64.to_radians().sin_cos();
    let w = [c,0.,s];
    let tool = cad_kernel::build::cone(cad_kernel::util::space::scale(w,-2.),w,0.,7.*25f64.to_radians().tan(),7.).unwrap();
    Case {what:"the spun cone",blank:None,tool,path:turn_about_z(),roll:[0.,150f64.to_radians()],bar:0.002,volume:288.49505,known:1e-5}
}

/// The rod of brep-bench's screwed-through-rod cases: radius 5 about z from 0 to 20.
fn screwed_rod() -> Brep { prism(&disc([0.;3],[0.,0.,1.],5.),0.,20.).unwrap() }

/// Their screw: about z, a radian a radian of the roll, rising 6 a turn, from −90° to 1350°.
fn rising_six() -> (cad_kernel::trajectory::Trajectory,[f64;2]) {
    (cad_kernel::trajectory::Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:6.}),
        [(-90f64).to_radians(),1350f64.to_radians()])
}

/// `drum-end-screwed-through-rod`: the drum `4 ≤ x ≤ 12`, `y² + z² ≤ 1.44` screwed through the rod.
/// Apart from the build: a point `(ρ, φ, z)` is swept where some `θ` of the roll pulls it back into the
/// drum — `ψ = φ + 2πm − θ`, `h = z − aθ`, `a = 6/2π` — and at radius `ρ` the drum holds `|ψ| ≤ P`
/// (`ρ cos ψ ≥ 4`, `ρ |sin ψ| ≤ 1.2`) and `|h| ≤ H(ψ) = √(1.44 − ρ² sin² ψ)`; for each `m` the heights
/// it covers are the one interval `[min (c − H), max (c + H)]` over the `ψ` the roll allows, `c =
/// a(φ + 2πm − ψ)` (the windings 6 apart, the drum 2.4 tall). Unrolled about the axis the screw moves
/// each radius's section `(ψ, h)` along `(1, a)`, and the roll passes the whole section at every height
/// of the rod (its ends 1.5 below and 22.5 above any), so the sweep covers at each height the
/// section's width across the screw, `W(ρ) = 2 max (ψ + H(ψ)/a)`: the rod less `20 ∫ ρ W(ρ) dρ`,
/// panels split where the most leaves for the flat end and where `P` changes its bound, each tamed
/// by a cosine: 1339.548902340676 from 16 points to 64 (and by Gauss–Kronrod over `φ` and `ρ`,
/// 2e-10 less).
fn drum_end_case() -> Case {
    let (path,roll) = rising_six();
    Case {what:"the drum's end",blank:Some(screwed_rod()),tool:prism(&disc([4.,0.,0.],[1.,0.,0.],1.2),0.,8.).unwrap(),path,roll,
        bar:0.01,volume:1339.548902340676,known:1e-9}
}

/// `cone-point-screwed-through-rod`: the cone with its point at `(4, 0, 0)` along x, opening at 60° to
/// a base at `x = 12`, screwed through the rod. Apart from the build as the drum's end, the cone holding
/// at radius `ρ` the `|ψ| ≤ P` where `(ρ cos ψ − 4) tan 30° ≥ ρ |sin ψ|`, and `|h| ≤ H(ψ) = √(((ρ cos ψ −
/// 4) tan 30°)² − ρ² sin² ψ)`: 1513.245603582067 from 16 points to 64, one panel (and by Gauss–Kronrod
/// over `φ` and `ρ`, 4.5e-9 less).
fn cone_point_case() -> Case {
    let (path,roll) = rising_six();
    let tool = cad_kernel::build::cone([4.,0.,0.],[1.,0.,0.],0.,8.*30f64.to_radians().tan(),8.).unwrap();
    Case {what:"the cone's point",blank:Some(screwed_rod()),tool,path,roll,bar:0.01,volume:1513.245603582067,known:1e-9}
}

/// **A rod spun about a line through it** (#880 Q1b S5, brep-bench's
/// `swept/rod-spun-about-a-line-through-it`): under the turn each sheet lies on the surface of
/// revolution of its section's meridian (`meridian_surface`) — the top and bottom lines' sectors on
/// planes, the end rims' fans on balls, both halves of each rim on one — the end discs' lines and the
/// middle ring, whose paths bend inward, buried and left out; the lines' sheets close at a pole on
/// the axis, a degenerate edge.
#[test]
fn a_rod_spun_about_a_line_through_it_is_swept_through_the_front_door() { cut_through_the_front_door(&rod_spun_case(),TOL) }

/// **A ball swung across its own centre line** (#880 Q1b S5, brep-bench's
/// `swept/ball-swung-across-its-own-center-line`): its contact, the great circle in the plane through
/// the axis and its centre, is cut where it crosses the axis; the arc beyond it buried, the rest on
/// one spindle torus closing at the axis at both ends — the ball drawn about the plane's normal, its
/// poles off its contact.
#[test]
fn a_ball_swung_across_its_own_centre_line_is_swept_through_the_front_door() { cut_through_the_front_door(&ball_swung_case(),TOL) }

/// **A coin turned about a line through its rim** (#880 Q1b S5, brep-bench's
/// `swept/coin-turned-about-a-line-through-its-rim`): its rim in the plane through the axis is in its
/// side's contact all round, read as the edge's (`fan_runs`), and cut where it touches the axis, half
/// way round and where the side's top and bottom lines reach it; its far half, which moves into the
/// coin, buried; the rest on one horn torus closing at the axis, the other rim's fan on a surface of
/// revolution, the lines' sectors on planes.
#[test]
fn a_coin_turned_about_a_line_through_its_rim_is_swept_through_the_front_door() { cut_through_the_front_door(&coin_turned_case(),TOL) }

/// **A pin swung through a ring sector** (#880 Q1b S5, brep-bench's
/// `swept/pin-swung-through-ring-sector`): turned 280°, its end rims' images reach past a whole turn of
/// the angle about the axis, each read ahead by the turn so that the far end stands where the walk
/// left it (`carried`).
#[test]
fn a_pin_swung_through_a_ring_sector_is_cut_through_the_front_door() { cut_through_the_front_door(&pin_swung_case(),TOL) }

/// **S5's cases at the kernel's own tolerance** (`geom::tolerance`), what the bench builds them at: the
/// rims' parameter curves on their surfaces of revolution refined until they stand within a tenth of
/// it of the rim (`carried`).
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about half a minute: five turned sweeps at the kernel's tolerance")]
fn the_turned_cases_are_cut_at_the_kernels_own_tolerance() {
    for case in [rod_spun_case(),ball_swung_case(),coin_turned_case(),pin_swung_case(),cone_spun_case()] {
        cut_through_the_front_door(&case,case.tolerance());
    }
}

/// **A cone spun about a line through it** (#880 Q1b S5, brep-bench's
/// `swept/cone-spun-about-a-line-through-it`): its two generators in the plane through the axis run on
/// to its apex, a pole of its parameters where no node of the grid reads its contact, and the one
/// along its seam is its own (`face_contact`); each crosses the turn's axis and the circle of the cone
/// where both branches of its contact cross, beside which the sheet is covered by both end poses
/// less deeply than membership's sag, read exactly against them (`trim`).
#[test]
fn a_cone_spun_about_a_line_through_it_is_swept_through_the_front_door() { cut_through_the_front_door(&cone_spun_case(),TOL) }

/// **A drum's end and a cone's point screwed through a rod** (#880 Q1b S5, brep-bench's
/// `swept/drum-end-screwed-through-rod` and `swept/cone-point-screwed-through-rod`), at the kernel's
/// tolerance as the bench builds them: four turns, each end disc's rim's fans sharing the path of the
/// rim's points a tenth of a turn apart, met at a degree (`boolean`'s crossings on a given meeting);
/// a disc whose plane holds the screw's axis touched each turn by its rim's fan (`pose_meeting`);
/// and the cone's start pose along its base rim read by how it leads the motion (`trim`). Each cut is
/// held within its boundary's area times the tolerance, how far a volume moves whose faces stand that
/// far off true: four turns of grooves, its faces' trims fitted along helices hundreds long, the cone's
/// cut stood 4.6e-7 off, nineteen tolerances (twelve at 1e-5), the drum's 1.5e-7.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: two sweeps of four turns at the kernel's tolerance")]
fn a_drum_end_and_a_cone_point_screwed_through_a_rod_are_cut_through_the_front_door() {
    for case in [drum_end_case(),cone_point_case()] {
        cut_within_its_area(&case);
    }
}

/// `spheroid-wheel-screwed-through-rod`: the oblate spheroid about (10.5, 0, 0), semi-axes 6, 6 and 1.5,
/// its short axis `(0, cos h, −sin h)`, `h = atan(2π·4.75/30)`, screwed about z rising 30 a turn from
/// −90° to 330° through the rod. Apart from the build as the drum's end (`drum_end_case`): the roll
/// passes the whole section at every height of the rod (its ends 7.5 below and 27.5 above any), the
/// windings 30 apart, so the sweep covers at each height the section's width across the screw,
/// twice the most of `ψ − z_lo(ψ)/a` (the spheroid symmetric under a half turn about its centre's
/// radius, `z_lo` its lowest point on the upright line at `ψ`): the rod less `20 ∫ ρ W(ρ) dρ`,
/// 1559.464104558205 from 16 points to 64.
fn spheroid_wheel_case() -> Case {
    let h = (std::f64::consts::TAU*4.75/30.).atan();
    let tool = cad_kernel::build::ellipsoid([10.5,0.,0.],[0.,h.cos(),-h.sin()],[1.,0.,0.],[6.,6.,1.5]).unwrap();
    Case {what:"the spheroid wheel",blank:Some(screwed_rod()),tool,
        path:cad_kernel::trajectory::Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:30.}),
        roll:[(-90f64).to_radians(),330f64.to_radians()],bar:0.01,volume:1559.464104558205,known:1e-9}
}

/// `coil-spring-pushed-aslant-through-plate`: the spring — the balls of radius 0.4 about three turns
/// of the helix of radius 2 about z rising 1.5 a turn from (2, 0, −12), `build::canal` — slid along
/// (3, 1, 18) through the plate `|x|, |y| ≤ 15`, `0 ≤ z ≤ 4`, from wholly below it to wholly above.
/// Apart from the build: every line along the slide through the spring crosses the plate within the
/// slide, so the hole is the plate's thickness times the area of the spring's shadow along the slide on
/// a level plane — the union of its balls' shadows, ellipses, mapped by `(M Mᵀ)^(-1/2)` (`M` the
/// projection) to discs of radius 0.4 about the mapped helix, measured by scanlines over discs a
/// quarter and a tenth of a thousandth apart at 64,000 to 256,000 levels: 3541.9379700, to 5e-7.
pub(crate) fn coil_spring_case() -> Case {
    let start = [2.,0.,-12.];
    let spring = cad_kernel::build::canal(start,0.4,[0.;3],[0.,0.,1.],3.*std::f64::consts::TAU,4.5,"spring").unwrap();
    let plate = prism(&cad_kernel::build::square([0.;3],[0.,0.,1.],15.),0.,4.).unwrap();
    let push = [3.,1.,18.];
    Case {what:"the coil spring",blank:Some(plate),tool:spring,
        path:cad_kernel::trajectory::Trajectory::Twist(Screw {origin:start,axis:cad_kernel::util::space::unit(push),ratio:0.,advance:cad_kernel::util::space::norm(push)}),
        roll:[0.,std::f64::consts::TAU],bar:0.002,volume:3541.9379700,known:1e-6}
}

/// `drafted-slot-screwed-through-rod`: the slot of half discs of radius 1 about (12, ±1.5, 0) carried
/// along −x to x = 4 drafted 3° inward (`build::drafted`: two planes and two half cones), screwed
/// through the rod as the drum's end. Apart from the build as the drum's end: at `x` the half discs'
/// radius is `r(x) = 1 − (12 − x) tan 3°`, and the slot's half height at `(ρ cos ψ, ρ sin ψ)` is `r` where
/// `|y| ≤ 1.5` and `√(r² − (|y| − 1.5)²)` beyond; the rod less `20 ∫ ρ W(ρ) dρ`, panels split where the
/// most of `ψ + H/a` leaves the flat end `x = 4` and the flat sides: 1401.313962654651 at 64 points
/// (1e-12 from 16).
fn drafted_slot_case() -> Case {
    use std::f64::consts::{FRAC_PI_2,PI};
    let normal = [-1.,0.,0.];
    let arc = |y: f64,from: f64| cad_kernel::build::ProfileEdge::Arc {frame:cad_kernel::geom::Frame::new([12.,y,0.],normal,[0.,1.,0.]),r:1.,span:Some([from,from+PI])};
    let edges = vec![arc(1.5,-FRAC_PI_2),cad_kernel::build::ProfileEdge::Line {a:[12.,1.5,-1.],b:[12.,-1.5,-1.]},
        arc(-1.5,FRAC_PI_2),cad_kernel::build::ProfileEdge::Line {a:[12.,-1.5,1.],b:[12.,1.5,1.]}];
    let slot = cad_kernel::build::Profile {origin:[12.,0.,0.],normal,loops:vec![edges],names:Vec::new()};
    let (path,roll) = rising_six();
    Case {what:"the drafted slot",blank:Some(screwed_rod()),tool:cad_kernel::build::drafted(&slot,0.,8.,3f64.to_radians()).unwrap(),
        path,roll,bar:0.002,volume:1401.313962654651,known:1e-9}
}

/// `spline-bar-screwed-through-rod`: the bar whose section in `y = 0` is the closed uniform cubic
/// B-spline on (3.5, 0), (4.5, −1.5), (8, −1.5), (12, −1), (12, 1), (8, 1.5), (4.5, 1.5) in `(x, z)`,
/// carried from `y = −8` to 8, screwed through the rod as the drum's end. Apart from the build as the
/// drum's end: `ψ = acos(x/ρ)` falls with `x` and `−h/a` with `h`, so the most of `ψ − h/a` over the
/// section at radius `ρ` stands on its lower left boundary, the most of `acos(x(s)/ρ) − z(s)/a` over
/// the spline's points with `x(s) ≤ ρ`: the rod less `20 ∫ ρ W(ρ) dρ` from the least `x`, 23/6,
/// 1335.319593047173 from 16 points to 64.
fn spline_bar_case() -> Case {
    const CONTROL: [[f64;2];7] = [[3.5,0.],[4.5,-1.5],[8.,-1.5],[12.,-1.],[12.,1.],[8.,1.5],[4.5,1.5]];
    let poles: Vec<_> = (0..CONTROL.len()+3).map(|k| { let [x,z] = CONTROL[k%CONTROL.len()]; [x,0.,z] }).collect();
    let knots = (0..poles.len()+4).map(|k| k as f64).collect();
    let curve = cad_kernel::nurbs::BSpline::new(3,knots,poles).unwrap();
    let section = cad_kernel::build::Profile {origin:[0.;3],normal:[0.,1.,0.],
        loops:vec![vec![cad_kernel::build::ProfileEdge::Spline(std::sync::Arc::new(curve))]],names:Vec::new()};
    let (path,roll) = rising_six();
    Case {what:"the spline bar",blank:Some(screwed_rod()),tool:prism(&section,-8.,8.).unwrap(),path,roll,bar:0.01,
        volume:1335.319593047173,known:1e-9}
}

/// **Free-form faces: a spheroid wheel, a drafted slot and a spline bar screwed through a rod and a coil
/// spring pushed aslant through a plate** (#880 Q1b S6's gate, brep-bench's
/// `swept/spheroid-wheel-screwed-through-rod`, `swept/drafted-slot-screwed-through-rod`,
/// `swept/spline-bar-screwed-through-rod` and `swept/coil-spring-pushed-aslant-through-plate`), at the
/// kernel's tolerance, each within its
/// boundary's area times the tolerance of its volume made apart. The spheroid's face is a ball's affine
/// image, its contact read numerically as any face's; the spring's tube is a blend (its disc screwed
/// along the helix), its contact under the slide two curves along it passing smoothly into its ball
/// ends, each piece ending on the face's boundary at `g`'s root along that edge (`face_contact`), so
/// the tube's and the cap's sheets share their rail exactly.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about four minutes: S6's four cases at the kernel's tolerance")]
fn s6s_free_form_faces_are_cut_through_the_front_door() {
    for case in [spheroid_wheel_case(),coil_spring_case(),drafted_slot_case(),spline_bar_case()] {
        cut_within_its_area(&case);
    }
}

/// `ring-pushed-in-past-its-fold`: the torus about `(0, 0, 4)` along `(sin 65°, 0, cos 65°)`, radii
/// 3 and 1, pushed straight down 8 into the block `(−8, −8, −8)`–`(8, 8, 0)`. Leaning past `tan² β
/// = (R − r)/r` its inner outline seen down the push cusps, four times, and the sheet its inner
/// contact sweeps folds there. Apart from the build: on each vertical line the torus's intervals (a
/// quartic's roots) pushed down 8, their union clipped to the block, integrated over the lines with
/// the outline's crossings as breakpoints, each line's length read across `y` to its share of the
/// tolerance (`swept_slid::torus_pushed_by_lines`, 140.9978845384 away at 1e-9, unchanged at 1e-6;
/// `the_fold_cases_references_are_their_definitions`).
pub(crate) fn ring_fold_case() -> Case {
    let lean = 65f64.to_radians();
    Case {what:"the ring past its fold",blank:Some(crate::brep::block([-8.,-8.,-8.],[8.,8.,0.])),
        tool:torus([0.,0.,4.],[lean.sin(),0.,lean.cos()],3.,1.).unwrap(),
        path:cad_kernel::trajectory::Trajectory::Twist(Screw {origin:[0.,0.,4.],axis:[0.,0.,-1.],ratio:0.,advance:8.}),
        roll:[0.,std::f64::consts::TAU],bar:0.01,volume:2048.-140.9978845384,known:1e-9}
}

/// `ball-screwed-round-a-tight-helix`: the ball of radius 2 about `(1.5, 0, 0)` screwed about z, a
/// radian a radian, rising 3 a turn, two turns. The helix's radius of curvature, about 1.65, is
/// less than the ball's, so the pipe about it folds, and the turns overlap. Apart from the build:
/// each circle about the axis covered `min(L, 2π)`, `L` the unwrapped stretch the poses' arcs on it
/// run together into, integrated over `ρ` and `z` (`swept_loci::swept_by_circles`: 253.4493738313
/// at 1e-9, 253.4493737350 at 1e-7). brep-bench's cadrs builds 282.091, 11% over.
fn ball_helix_case() -> Case {
    Case {what:"the ball round a tight helix",blank:None,tool:cad_kernel::build::sphere([1.5,0.,0.],[0.,0.,1.],2.).unwrap(),
        path:cad_kernel::trajectory::Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:3.}),
        roll:[0.,2.*std::f64::consts::TAU],bar:0.002,volume:253.4493738313,known:2e-7}
}

/// **A sheet that folds goes the contact's road** (#880 T1, brep-bench's
/// `swept/ring-pushed-in-past-its-fold` and `swept/ball-screwed-round-a-tight-helix`): the closed
/// class refuses each as it reads it (`Folded`: the ring's inner contact cusps seen down the push,
/// the ball's pipe folds round the helix), and under a constant twist that refusal, as `Curved`, is
/// asked of the road — each face's contact carried exactly over the roll, the end poses, every
/// meeting given, trimmed by membership, which keeps of each folded sheet what bounds the sweep —
/// and each builds to its volume made apart from the build, within ten tolerances at 1e-5, and to a
/// STEP file that reads back as the solid; at the kernel's tolerance, within 2e-7
/// (`the_fold_cases_hold_at_the_kernels_tolerance`).
#[test]
fn a_sheet_that_folds_is_cut_through_the_front_door() {
    for case in [ring_fold_case(),ball_helix_case()] { cut_through_the_front_door(&case,TOL) }
}

/// **The fold cases at the kernel's tolerance** (#880 T1b): each cut from its blank, or built
/// alone, at the kernel's own tolerance and held within 2e-7 of its volume made apart — the ring
/// 7.6e-8 off (5e-10 of what it takes away), the ball 1.1e-7 (4e-10 of itself, its reference read
/// to 1e-7) — and to a STEP file that reads back.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about thirty seconds: the fold cases at the kernel's tolerance")]
fn the_fold_cases_hold_at_the_kernels_tolerance() {
    for case in [ring_fold_case(),ball_helix_case()] { cut_within(&case,case.tolerance(),|_| 2e-7) }
}

/// **The fold cases' references are their definitions**, recomputed: the ring's pushed line by line
/// to 1e-9 (`swept_slid::torus_pushed_by_lines`), the ball's circle by circle to 1e-7
/// (`swept_loci::swept_by_circles`), each the constant its case holds to within what it is read to.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: the ball's circles to 1e-7")]
fn the_fold_cases_references_are_their_definitions() {
    let lean = 65f64.to_radians();
    let away = crate::swept_slid::torus_pushed_by_lines([0.,0.,4.],[lean.sin(),0.,lean.cos()],3.,1.,-8.,Some([-8.,0.]),1e-9);
    assert!((2048.-away-ring_fold_case().volume).abs() <= 1e-9,"the ring: {away}");
    let ball = crate::swept_loci::swept_by_circles(2.,1.5,3./std::f64::consts::TAU,2.*std::f64::consts::TAU,1e-7);
    assert!((ball-ball_helix_case().volume).abs() <= ball_helix_case().known,"the ball: {ball}");
}

/// The ring of `ring_fold_case` leaning `lean` degrees, pushed straight down 8 into the block
/// `(−8, −8, −8)`–`(8, 8, 0)`, given its volume pushed whole apart from the build
/// (`swept_slid::torus_pushed_by_lines` at 1e-9): the block loses half of it, the lower half of a
/// sweep symmetric about the plane `z = 0` it ends on.
fn ring_pushed_at(lean: f64,whole: f64) -> (Case,Case) {
    let lean = lean.to_radians();
    let tool = torus([0.,0.,4.],[lean.sin(),0.,lean.cos()],3.,1.).unwrap();
    let path = cad_kernel::trajectory::Trajectory::Twist(Screw {origin:[0.,0.,4.],axis:[0.,0.,-1.],ratio:0.,advance:8.});
    let roll = [0.,std::f64::consts::TAU];
    (Case {what:"the ring cut",blank:Some(crate::brep::block([-8.,-8.,-8.],[8.,8.,0.])),tool:tool.clone(),path:path.clone(),roll,bar:0.01,
        volume:2048.-0.5*whole,known:1e-9},
     Case {what:"the ring alone",blank:None,tool,path,roll,bar:0.01,volume:whole,known:1e-9})
}

/// **A swallowtail narrower than a stretch is cut at its double point** (#880 T1e): the ring pushed
/// in at 56°, just past its fold (54.7°), its inner contact's image turning back twice 0.02 apart
/// and its outer leaves crossing over one path between. Its stretch held both folds and both leaves
/// of the crossing, a sheet crossing itself that the trim never parts, and the tool posed at the
/// roll's start read a hole in no piece. Cut there exactly (`contacts::double_points`), the
/// crossing's leaves meet as two stretches, and on the posed tool the rim of one leaf crosses the
/// other's branch, now laid (`boolean::crossings_among` by enclosures): cut from the block and built
/// alone, each within ten tolerances of its volume apart from the build (1.5e-6 and 1.2e-6 as built).
#[test]
fn a_narrow_swallowtail_is_cut_at_its_double_point() {
    let (cut,alone) = ring_pushed_at(56.,299.0601238921);
    cut_through_the_front_door(&cut,TOL);
    cut_through_the_front_door(&alone,TOL);
}

/// The ring pushed in at 58°, 60°, 70° and 80°, cut and alone, within ten tolerances of their
/// volumes, and those volumes recomputed from the ring's definition, the block's loss half of each. The 60° ring stood 1.6e-4 and
/// 4.7e-4 off before its swallowtail was cut at its double point. At 70°, half a degree before its
/// two double points meet and vanish, their spans nest and neither is cut. At 80° a branch crossing
/// the torus's seam shallowly read a hole in no piece until the crossing was placed on the sheet
/// (`boolean::on_surface`). (Every whole lean from 55° to 85° builds so; at exactly 57° the line
/// integral reads its own volume 4.7e-4 low, the build smooth through it to 4e-8 and the reference
/// not, its second differences jumping there.)
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute: four leans built twice, their references recomputed")]
fn swallowtails_cut_at_their_double_points_hold_past_the_fold() {
    for (lean,whole) in [(58.,295.3915511799),(60.,291.6826672865),(70.,270.5138966616),(80.,238.2579813606)] {
        let (cut,alone) = ring_pushed_at(lean,whole);
        cut_through_the_front_door(&cut,TOL);
        cut_through_the_front_door(&alone,TOL);
        let axis = [lean.to_radians().sin(),0.,lean.to_radians().cos()];
        let (w,a) = (crate::swept_slid::torus_pushed_by_lines([0.,0.,4.],axis,3.,1.,-8.,None,1e-9),
            crate::swept_slid::torus_pushed_by_lines([0.,0.,4.],axis,3.,1.,-8.,Some([-8.,0.]),1e-9));
        assert!((w-whole).abs() <= 1e-9 && (a-0.5*whole).abs() <= 1e-9,"at {lean}°: {w} and {a}");
    }
}
