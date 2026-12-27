//! **A leg under a slide `D`, its candidates** (the module's list, `super`): each plane face at the
//! end pose it leaves by, each silhouette edge swept, each round face at both end poses with its
//! contact swept, and each circle edge swept.
use crate::geom::{Curve,Frame,Surface};
use crate::query::Place;
use crate::trajectory::Pose;
use crate::turned::Exact;
use crate::util::space::{add,cross,dot,norm,scale,sub,unit};
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::{BandContact,Cutter,PAST,SITES,Touch,V,outward,within};
use super::gather::{Candidates,Leg,Round};

/// Every candidate `leg`, a slide, gathers.
pub(super) fn gather(leg: &Leg,cand: &mut Candidates) {
    let d = sub(leg.end.point([0.;3]),leg.start.point([0.;3]));
    faces(leg,cand,d);
    edges(leg,cand,d);
    // a face no plane: at each end pose its own surface over the stretch it spans (a cylinder's
    // solid, a cone's frustum), and its contact swept: each ruling where its normal is square to the
    // slide swept into the plane tangent there, or a cylinder along the slide swept along itself
    for &k in &leg.read.round {
        let round = Round::new(leg,k);
        match &round.face.surface {
            &Surface::Cylinder(f,r) => cylinder(leg,cand,&round,(f,r.abs()),d),
            &Surface::Cone(f,_,half) => cone(leg,cand,&round,(f,half),d),
            &Surface::Sphere(f,r) => ball(leg,cand,&round,(f,r.abs()),d),
            &Surface::Torus(f,big,small) => torus(leg,cand,&round,(f,big.abs(),small.abs()),d),
            Surface::Extrusion(f,c) => wall(leg,cand,&round,(f,c),d),
            _ => unreachable!("`read` takes only cylinders, cones, balls and tori round"),
        }
    }
    rims(leg,cand,d);
    curves(leg,cand,d);
    touched_at_seams(cand);
}

/// **Where a band's contact crosses a seam, its neighbour touches the sheet it sweeps there, and
/// nowhere else** (#942 F3): the neighbour's face at each end pose is the tool's boundary there, and
/// the sheet is the sweep's — the tool posed lies within its sweep — so the two meet only where the
/// face's contact lies on the sheet, at the seam: so is every face of the solid the face's candidate
/// bounds, which lies within the tool posed. Given each, those points alone (`Touch`'s points): the
/// circle where the neighbour meets the band touches the sheet there, a double root no search proves
/// by a change of sign (brep-bench's bull-nose pushed in at a lean, its side's rim touching its
/// round's sheet mid-span).
fn touched_at_seams(cand: &mut Candidates) {
    let found: Vec<Touch> = cand.crossings.iter().flat_map(|&(sheet,k,pose,p)| cand.posed.iter()
        .filter(move |&&(face,at,_)| face == k && at == pose).map(move |&(_,_,c)| Touch {cutters:[c,sheet],curves:Vec::new(),touches:vec![p]}))
        .collect();
    cand.touches.extend(found);
}

/// Each plane face at the end pose it leaves the slide by (at the start where it enters it, either
/// where it runs along it: one plane), read at its own points there.
fn faces(leg: &Leg,cand: &mut Candidates,d: V) {
    for (k,&(o,n)) in leg.read.faces.iter().enumerate() {
        if leg.read.round.contains(&k) { continue }
        let pose = if dot(n,d) > leg.eps { &leg.end } else { &leg.start };
        cand.add(Cutter::Plane((pose.point(o),n)),leg.face_sites(k).into_iter().map(|x| (pose.point(x),n)).collect());
    }
}

/// Each silhouette edge (its faces' `n·D` of both signs) swept, in the plane through it holding
/// `D`.
fn edges(leg: &Leg,cand: &mut Candidates,d: V) {
    let eps = leg.eps;
    for (&(p,q,_),&[n1,n2]) in leg.read.edges.iter().zip(&leg.read.normals) {
        let (s1,s2) = (dot(n1,d),dot(n2,d));
        if s1*s2 > 0. || (s1.abs() <= eps && s2.abs() <= eps) { continue }
        let n = cross(sub(q,p),d);
        if norm(n) <= eps*norm(d) { continue }
        let n = unit(n);
        let sites = (0..=SITES).flat_map(|i| leg.poses.iter().map(move |m| (m.point(add(p,scale(sub(q,p),within(i)))),n))).collect();
        cand.add(Cutter::Plane((leg.start.point(p),n)),sites);
    }
}

/// A cylinder's face of radius `r`: at both end poses its own solid, and its two rulings square to
/// the slide each swept into its tangent plane — or, along the slide, the face swept along itself.
fn cylinder(leg: &Leg,cand: &mut Candidates,round: &Round,(f,r): (Frame,f64),d: V) {
    let [lo,hi] = round.span;
    let a = unit(f.z);
    let across = sub(d,scale(a,dot(d,a)));
    for (at,pose) in [&leg.start,&leg.end].into_iter().enumerate() {
        let c = cand.add(Cutter::Cylinder {o:pose.point(f.o),axis:a,r,span:[lo,hi]},round.sites_at(pose));
        cand.posed.push((round.k,at,c));
    }
    if norm(across) <= 1e-9*norm(d) {
        let s = dot(d,a);
        cand.add(Cutter::Cylinder {o:leg.start.point(f.o),axis:a,r,span:[lo+s.min(0.),hi+s.max(0.)]},round.sites_over(&leg.poses));
        return
    }
    let w = unit(cross(a,across));
    for w in [w,scale(w,-1.)] {
        let u = dot(w,f.y).datan2(dot(w,f.x));
        tangent_plane(leg,cand,round,u,w);
    }
}

/// The face of a cylinder over the closed curve `c` in the plane square to `f.z`, as `cylinder`'s:
/// its rulings where the curve runs along the slide each swept into its tangent plane.
fn wall(leg: &Leg,cand: &mut Candidates,round: &Round,(f,c): (&Frame,&std::sync::Arc<Curve>),d: V) {
    let [lo,hi] = round.span;
    let a = unit(f.z);
    let over = |pose: &Pose,[lo,hi]: [f64;2]| {
        let by = add(pose.point([0.;3]),scale(a,lo));
        let curve = c.moved(&crate::geom::Rigid {r:crate::geom::Rigid::identity().r,t:by});
        Cutter::Prism {c:curve.point(0.),curve:curve.into(),a,d:scale(a,hi-lo)}
    };
    let across = sub(d,scale(a,dot(d,a)));
    if norm(across) <= 1e-9*norm(d) {
        let s = dot(d,a);
        let mut sites = round.sites_over(&leg.poses);
        sites.extend([&leg.start,&leg.end].into_iter().flat_map(|m| round.sites_at(m)));
        cand.add(over(&leg.start,[lo+s.min(0.),hi+s.max(0.)]),sites);
        return
    }
    for (at,pose) in [&leg.start,&leg.end].into_iter().enumerate() {
        let c = cand.add(over(pose,[lo,hi]),round.sites_at(pose));
        cand.posed.push((round.k,at,c));
    }
    let w = unit(cross(a,across));
    let whole = c.period().expect("`read` takes only closed ones");
    let lean = |u: f64| dot(c.d1(u).1,w);
    const STEPS: usize = 512;
    for i in 0..STEPS {
        let [mut l,mut h] = [i,i+1].map(|i| whole*i as f64/STEPS as f64);
        let up = lean(h) > 0.;
        if (lean(l) > 0.) == up { continue }
        for _ in 0..80 { let m = 0.5*(l+h); if (lean(m) > 0.) == up { h = m } else { l = m } }
        tangent_plane(leg,cand,round,0.5*(l+h),w);
    }
}

/// A cone's face of half angle `half`: at both end poses its frustum, and each ruling whose normal
/// is square to the slide (two, one or none) swept into its tangent plane.
fn cone(leg: &Leg,cand: &mut Candidates,round: &Round,(f,half): (Frame,f64),d: V) {
    let [lo,hi] = round.span;
    let (sa,ca) = half.dsin_cos();
    // the generator through the cone's point at `u = 0`, turned about its axis
    let p0 = round.face.surface.point([0.,0.]);
    let e = unit(add(scale(f.x,sa),scale(f.z,ca)));
    for (at,pose) in [&leg.start,&leg.end].into_iter().enumerate() {
        let c = cand.add(Cutter::Revolved {o:pose.point(f.o),axis:f.z,p:pose.point(p0),e,span:[lo*ca,hi*ca]},round.sites_at(pose));
        cand.posed.push((round.k,at,c));
    }
    // the normal `cos α ρ̂(u) − sin α z` square to the slide:
    // `A cos u + B sin u = C`
    let (aa,bb,cc) = (ca*dot(d,f.x),ca*dot(d,f.y),sa*dot(d,f.z));
    let rr = aa.dhypot(bb);
    if !(rr > 1e-12*norm(d)) || cc.abs() > rr { return }
    let (phi,delta) = (bb.datan2(aa),(cc/rr).clamp(-1.,1.).dacos());
    for u in [phi+delta,phi-delta] {
        let w = unit(round.face.surface.normal_raw([u,0.5*(lo+hi)]));
        tangent_plane(leg,cand,round,u,w);
    }
}

/// A ball's face of radius `r`: at both end poses its ball, and its great circle square to the
/// slide carried from the start to the end — the cylinder of its radius about the centre's path,
/// over that path.
fn ball(leg: &Leg,cand: &mut Candidates,round: &Round,(f,r): (Frame,f64),d: V) {
    for pose in [&leg.start,&leg.end] {
        cand.add(Cutter::Ball {c:pose.point(f.o),axis:pose.vector(f.z),r},round.sites_at(pose));
    }
    let (len,dd) = (norm(d),unit(d));
    cand.add(Cutter::Cylinder {o:leg.start.point(f.o),axis:dd,r,span:[0.,len]},circle(leg,round.k,f.o,dd,r));
}

/// A torus's face, its tube's middle circle of radius `big` and its tube of radius `small`: at both
/// end poses its torus, and its contact swept — along its axis, across it, or leaning to it
/// (`torus_leaning`).
fn torus(leg: &Leg,cand: &mut Candidates,round: &Round,(f,big,small): (Frame,f64,f64),d: V) {
    let (k,z) = (round.k,unit(f.z));
    let tori = [&leg.start,&leg.end].map(|pose| {
        (cand.add(Cutter::Torus {c:pose.point(f.o),axis:pose.vector(z),major:big,minor:small},round.sites_at(pose)),pose)
    });
    let (len,dd) = (norm(d),unit(d));
    if norm(cross(z,dd)) <= 1e-9 {
        // along the axis: its equators, inner and outer, swept into coaxial cylinders
        let s = dot(d,z);
        for r in [big+small,big-small] {
            cand.add(Cutter::Cylinder {o:leg.start.point(f.o),axis:z,r,span:[s.min(0.),s.max(0.)]},circle(leg,k,f.o,z,r));
        }
    } else if dot(z,dd).abs() > 1e-9 {
        torus_leaning(leg,cand,round,(f,big,small),d,tori)
    } else {
        // across the axis: its top and bottom rings swept within their level planes
        for side in [1.,-1.] {
            let o = add(f.o,scale(z,side*small));
            let sites: Vec<(V,V)> = circle(leg,k,o,z,big).into_iter().map(|(x,_)| (x,scale(z,side))).collect();
            cand.add(Cutter::Plane((leg.start.point(o),z)),sites);
        }
        // and its meridians square to the slide swept into cylinders along it
        let w = unit(cross(z,dd));
        for side in [1.,-1.] {
            let centre = add(f.o,scale(w,side*big));
            cand.add(Cutter::Cylinder {o:leg.start.point(centre),axis:dd,r:small,span:[0.,len]},circle(leg,k,centre,dd,small));
        }
    }
}

/// A torus's face leaning to the slide: a whole ring's two contacts (#805), each a closed curve
/// smooth across the branch locus, swept along the slide into the cylinder over its apparent
/// contour (the contour's region extruded from short of the torus at the start pose to past it at
/// the end) — or a band's (#810), its outer contact's cylinder where the band holds all of it, else
/// its arc on the band swept into the sheet over that arc of the contour, cut at the seams it
/// crosses (`Cutter::Sheet`), so no part of it stands inside the sweep, and at each seam that
/// point's path along the slide given as the sheet's touch with the plane the neighbour's ruling
/// there sweeps (`topo::Given`), the sheet's rim on it. Each read at the contact's points on the
/// face carried over the roll with the torus's normal there. `tori` are the torus's candidates at
/// the two end poses.
fn torus_leaning(leg: &Leg,cand: &mut Candidates,round: &Round,(f,big,small): (Frame,f64,f64),d: V,tori: [(usize,&Pose);2]) {
    let (k,z) = (round.k,unit(f.z));
    let (len,dd) = (norm(d),unit(d));
    // the torus at each end pose touches a contour's cylinder or sheet along the contact there, and
    // only there short of the fold (#805, `Slid::meets_again`): given whole, each half or arc of it
    // on its own face
    let contacts = |sheet: usize,on: &[crate::slid::Slid]| -> Vec<Touch> {
        tori.iter().flat_map(|&(torus,pose)| on.iter().map(move |h| Touch {cutters:[torus,sheet],
            curves:vec![h.at(pose.point(f.o),false).curve()],touches:Vec::new()})).collect()
    };
    let band = leg.read.bands.iter().find(|b| b.0 == k).map(|&(_,band,contact)| (band,contact));
    let carried = |h: &crate::slid::Slid| -> Vec<(V,V)> {
        (0..=SITES).map(|i| h.d2(h.span[0]+(h.span[1]-h.span[0])*within(i)).0)
            .filter(|&x| leg.located.face_place(k,x) != Place::Out)
            .flat_map(|x| leg.carry(x,outward(round.face,x))).collect()
    };
    let sides: &[f64] = match band { None => &[1.,-1.],Some((_,BandContact::Whole)) => &[1.],Some(_) => &[] };
    let reach = big*norm(sub(dd,scale(z,dot(dd,z))))+small;
    let span = [-(1.+PAST)*reach,len+(1.+PAST)*reach];
    for &side in sides {
        let on = crate::slid::halves(f,big,small,dd,side,false);
        let sites = on.iter().flat_map(|h| carried(h)).collect();
        let contour = cand.add(Cutter::Contour {halves:on.map(|h| h.at(leg.start.point(f.o),true)),span},sites);
        cand.touches.extend(contacts(contour,&on));
    }
    if let Some((band,BandContact::Arc {centre,half,seam})) = band {
        let arc = band.arc(dd,centre,half);
        let sheet = cand.add(Cutter::Sheet {arc:arc.at(leg.start.point(f.o),true)},carried(&arc));
        cand.touches.extend(contacts(sheet,&[arc]));
        // where the contact crosses the seam: its path along the slide, on the plane the
        // neighbour's ruling there sweeps (entered by that neighbour, `tangent_plane`; here, with no
        // sites, it is named)
        for u in [centre-half,centre+half] {
            let (x,n) = band.at(u,band.v[seam]);
            let plane = cand.add(Cutter::Plane((leg.start.point(x),n)),Vec::new());
            cand.touches.push(Touch {cutters:[plane,sheet],curves:vec![Curve::Line {p:leg.start.point(x),d:dd}],touches:Vec::new()});
            cand.seams.extend([leg.start.point(x),leg.end.point(x)]);
            // (and the neighbour across the seam, at each end pose, touches the sheet there alone:
            // the round face other than the band holding the seam's point, `touched_at_seams`)
            let neighbour = leg.read.round.iter().copied().find(|&j| j != k && leg.located.face_place(j,x) != Place::Out);
            if let Some(j) = neighbour {
                for (at,pose) in [&leg.start,&leg.end].into_iter().enumerate() { cand.crossings.push((sheet,j,at,pose.point(x))) }
            }
        }
    }
}

/// A circle edge swept: an oblique cylinder (the circle carried along the slide), or within its own
/// plane where the slide lies in it.
fn rims(leg: &Leg,cand: &mut Candidates,d: V) {
    for rim in &leg.read.rims {
        let (f,r) = (rim.frame,rim.r);
        let a = unit(f.z);
        let n_of = |phi: f64| -> V {
            let (sp,cp) = phi.dsin_cos();
            let t = add(scale(f.x,-sp),scale(f.y,cp));
            let n = cross(t,d);
            if norm(n) <= 1e-12*norm(d) { a } else { unit(n) }
        };
        let sites: Vec<(V,V)> = (0..=SITES).flat_map(|i| {
            let phi = rim.span[0]+(rim.span[1]-rim.span[0])*within(i);
            let (sp,cp) = phi.dsin_cos();
            let x = f.at([r*cp,r*sp,0.]);
            let n = n_of(phi);
            leg.poses.iter().map(move |m| (m.point(x),n))
        }).collect();
        let c = leg.start.point(f.o);
        if dot(d,a).abs() <= 1e-9*norm(d) { cand.add(Cutter::Plane((c,a)),sites); }
        else { cand.add(Cutter::Oblique {c,a,r:r.abs(),d},sites); }
    }
}

/// Every other closed plane curve that has an edge, swept: within its plane where the slide lies in
/// it, and else into the cylinder over it.
fn curves(leg: &Leg,cand: &mut Candidates,d: V) {
    let eps = 1e-9*norm(d);
    // (the rim of a face the slide runs along sweeps that face's own surface)
    let walls: Vec<&Surface> = leg.read.round.iter().map(|&k| &leg.tool.faces()[k].surface)
        .filter(|s| matches!(s,Surface::Extrusion(f,_) if norm(cross(f.z,d)) <= eps)).collect();
    for (curve,(c,a),span) in &leg.read.curves {
        let at = |f: f64| curve.d1(span[0]+(span[1]-span[0])*f);
        if walls.iter().any(|s| (0..=4).all(|i| s.implicit(at(i as f64/4.).0).abs() <= leg.eps)) { continue }
        let sites = (0..=SITES).flat_map(|i| {
            let (x,t) = at(within(i));
            let n = cross(t,d);
            let n = if norm(n) <= 1e-12*norm(d)*norm(t) { *a } else { unit(n) };
            leg.poses.iter().map(move |m| (m.point(x),n))
        }).collect();
        let c = leg.start.point(*c);
        if dot(d,*a).abs() <= eps { cand.add(Cutter::Plane((c,*a)),sites); }
        else {
            let by = crate::geom::Rigid {r:crate::geom::Rigid::identity().r,t:leg.start.point([0.;3])};
            cand.add(Cutter::Prism {curve:curve.moved(&by).into(),c,a:*a,d},sites);
        }
    }
}

/// The circle about `centre` of radius `r` square to `n`, read where it is on the tool's face `k`,
/// each point carried over the roll with its way out from the centre.
fn circle(leg: &Leg,k: usize,centre: V,n: V,r: f64) -> Vec<(V,V)> {
    let g = Frame::about(centre,n);
    leg.ring(k,centre,g.x,g.y,r).into_iter().flat_map(|(x,w)| leg.poses.iter().map(move |m| (m.point(x),w))).collect()
}

/// A round face's ruling at `u` over its span, where its normal `w` is square to the slide, swept:
/// the plane tangent to the face there, holding the slide, read at the ruling's points carried over
/// the roll (none where the ruling is not on the face).
fn tangent_plane(leg: &Leg,cand: &mut Candidates,round: &Round,u: f64,w: V) {
    let [lo,hi] = round.span;
    let surface = &round.face.surface;
    let at = |s: f64| surface.point([u,lo+(hi-lo)*s]);
    if leg.located.face_place(round.k,at(0.5)) == Place::Out { return }
    let sites = (0..=SITES).flat_map(|i| { let x = at(within(i)); leg.poses.iter().map(move |m| (m.point(x),w)) }).collect();
    cand.add(Cutter::Plane((leg.start.point(at(0.5)),w)),sites);
}
