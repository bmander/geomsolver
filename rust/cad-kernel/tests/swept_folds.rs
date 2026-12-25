//! **A wall's fold, solved as a curve** (#1121 §1, `swept::fold`): where a contact wall's map from
//! its parameters is singular, its edge of regression — `{g = 0, F″ = 0}` over the wall's `(u, s)`.
use crate::swept_rings::polygon;
use cad_kernel::build::{kept,tapered};
use cad_kernel::family::Sheet;
use cad_kernel::geom::SurfaceDefinition;
use cad_kernel::swept::fold::{Field,Folding,SOLVED};
use cad_kernel::swept::strips::Wall;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::model::Model;
use cad_kernel::util::interval::Num;
use cad_kernel::util::space::{cross,distance,norm};
use cad_kernel::util::taylor::Tay;
use std::f64::consts::{FRAC_PI_2,TAU};

/// brep-bench's tapered thread (`swept/tapered-thread-turned-once-in-mesh`): a rack's trapezoid on
/// a cone of 5° about the line through (0, 30, 6) along x, its flanks 20° from square to the axis,
/// a lead of 2π, cut off at x = 30 and 40.
pub(crate) fn thread() -> Brep {
    let at = [0.,30.,6.];
    let (tan5,tan20) = (5f64.to_radians().tan(),20f64.to_radians().tan());
    let (from,to) = (30.,40.);
    let w = |u: f64| FRAC_PI_2-u*tan20;
    let (s0,s1) = (from-TAU/2.-FRAC_PI_2-1.,to+TAU/2.+FRAC_PI_2+1.);
    let corner = |u: f64,side: f64| {
        let x = s0+side*w(u);
        let r = 6.+x*tan5+u;
        [at[0]+x,at[1]+r*s0.cos(),at[2]+r*s0.sin()]
    };
    let section = polygon(&[corner(-2.5,-1.),corner(2.5,-1.),corner(2.5,1.),corner(-2.5,1.)]);
    let thread = tapered(&section,at,[1.,0.,0.],s1-s0,s1-s0,5f64.to_radians()).unwrap();
    let thread = kept(&thread,[at[0]+from,0.,0.],[1.,0.,0.],0.).unwrap();
    kept(&thread,[at[0]+to,0.,0.],[-1.,0.,0.],0.).unwrap()
}

/// The worm's motion seen from its gear: a turn about the worm's axis, and a thirtieth of it the
/// other way about z.
pub(crate) fn in_mesh() -> Trajectory {
    let worm = Trajectory::Twist(Screw {origin:[0.,30.,6.],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1./30.,advance:0.});
    Trajectory::Relative {source:Box::new(worm),observer:Box::new(gear)}
}

/// **The thread's walls in mesh over 0.3 rad and their folds**, built once for the file's tests.
fn walls() -> &'static (Brep,Vec<Wall>) {
    static WALLS: std::sync::OnceLock<(Brep,Vec<Wall>)> = std::sync::OnceLock::new();
    WALLS.get_or_init(|| {
        let tool = thread();
        let tol = cad_kernel::geom::tolerance(tool.size());
        let walls = cad_kernel::swept::strips::folds(&tool,&in_mesh(),[0.,0.3],tol).unwrap();
        (tool,walls)
    })
}

/// How near the wall's map is to singular at `uv`: the sine of the angle between `W_u` and `W_s`.
fn singular(w: &Sheet,uv: [f64;2]) -> f64 {
    let (_,wu,ws) = SurfaceDefinition::d1(w,uv);
    norm(cross(wu,ws))/(norm(wu)*norm(ws))
}

/// **Each fold point solves both equations to the rounding, lies on its wall, and is where the
/// wall's map is singular**: the tapered thread in mesh over 0.3 rad folds each wall of its flank
/// along the roll. At each point `g` and `F″`, each over the size of its terms, are nought within
/// `SOLVED` (1e-12); the point is the wall's own at its `(u, s)`; and there — what
/// the fold's solve never reads — `W_u` and `W_s` stand parallel, an edge of regression, within a
/// thousandth of the angle between them a twentieth of the wall's width either side of it. The
/// fold runs the whole roll, from rim to rim, and its laid curve passes through every point.
#[test]
fn a_walls_fold_is_solved_as_a_curve() {
    let (tool,walls) = walls();
    assert!(walls.iter().all(|w| w.folds.proved),"every wall's folds proved all of them");
    let folded: Vec<_> = walls.iter().filter(|w| !w.folds.folds.is_empty()).collect();
    assert_eq!(folded.len(),4,"the four walls of the thread's flank fold");
    for wall in folded {
        let (w,folds) = (&wall.sheet,&wall.folds);
        assert_eq!(folds.folds.len(),1,"one fold a wall");
        let fold = &folds.folds[0];
        let [a,b] = w.span();
        let (first,last) = (fold.points[0].us,fold.points[fold.points.len()-1].us);
        assert!(first[1] <= a+1e-9 && last[1] >= b-1e-9,"the fold runs the roll: {first:?} to {last:?}");
        let curve = fold.curve.as_ref().expect("the fold laid");
        for (p,t) in fold.points.iter().zip(fold.run()) {
            assert!(p.value.abs() <= SOLVED && p.contact.abs() <= SOLVED,"solved at {:?}: F″ {:.1e}, g {:.1e}",p.us,p.value,p.contact);
            assert!(distance(SurfaceDefinition::d1(&**w,p.us).0,p.x) <= 1e-9*tool.size(),"on its wall at {:?}",p.us);
            assert!(distance(curve.point(t),p.x) <= 1e-12*tool.size(),"its curve through it at {:?}",p.us);
            let off = [-0.05,0.05].map(|d| singular(&**w,[(p.us[0]+d).clamp(0.,1.),p.us[1]]));
            assert!(singular(&**w,p.us) <= 1e-3*off[0].min(off[1]),"singular at {:?}: {:.1e} against {off:?}",p.us,singular(&**w,p.us));
        }
    }
}

/// **The thread's flank read in series holds it** (`jets`, #1121 §1): each face of the tapered
/// thread that is a blend between trochoids (`Blend` over `Trochoid`, carried by a screw), its
/// series over boxes of three sizes holds its point and first partials, and its second partials
/// differenced (`series::encloses`); read in floats (`SurfaceDefinition::jet_at`), its series at a
/// point is its models' there.
#[test]
fn the_threads_flank_read_in_series_holds_it() {
    let tool = thread();
    let mut read = 0;
    for (i,f) in tool.faces().iter().enumerate() {
        let cad_kernel::geom::Surface::Defined(..) = f.surface else { continue };
        for w in [0.5,0.1,0.01] {
            let bx = [[0.3,0.3+w],[0.4,0.4+w]];
            crate::series::encloses(&format!("face {i}"),&|u,v| cad_kernel::jets::surface(&f.surface,u,v),&|u,v| f.surface.d1([u,v]),bx);
        }
        // (read in floats, a blend answers in floats: the point's derivatives its models' at it)
        for (u,v) in [(0.2,0.7),(0.55,0.35),(0.9,0.05)] {
            let floats = cad_kernel::jets::surface(&f.surface,Tay::var(0,u),Tay::var(1,v)).unwrap();
            let models = cad_kernel::jets::surface(&f.surface,Tay::var(0,Model::of(u)),Tay::var(1,Model::of(v))).unwrap();
            for k in 0..3 { for c in 0..20 {
                let (a,b) = (floats[k].c[c],models[k].c[c].c[0]);
                assert!((a-b).abs() <= 1e-12*(1.+b.abs()),"face {i} at {:?}: coefficient {c} of {k}, {a} against {b}",(u,v));
            } }
        }
        read += 1;
    }
    assert!(read >= 4,"the flank's blends read: {read}");
}

/// **A wall's fold field is held by its bound over every cell it bounds** (`fold::Field::modelled`,
/// the completeness of `a_walls_fold_is_solved_as_a_curve`'s search): over each wall of the thread
/// in mesh whose field has a bound, cells of a quarter, a sixteenth and a sixty-fourth of its square
/// — a row along its middle and a row along the fold where it has one — each bounded by Taylor
/// models; `H` and its gradient read in floats at the cell's corners, its edges' middles and its
/// middle lie within the models' ranges, to the floats' own rounding; and every cell of the least
/// size is bounded, and each of its four sides, so no part of a wall is left to sampling.
#[test]
fn a_walls_fold_field_is_held_by_its_bound() {
    let (_,walls) = walls();
    let path = in_mesh();
    let mut bounded = 0;
    for (k,w) in walls.iter().enumerate() {
        let cad_kernel::family::Run::Contact(across) = &w.sheet.run else { continue };
        let folding = Folding {across,outward:w.outward,path:&path,sheet:&w.sheet};
        let field = Field::new(&folding);
        if !field.bounded() { continue }
        bounded += 1;
        // H uses the derivatives of g, while read uses the curvature
        // and the motion's acceleration directly. Check their orientation
        // on either side independently of the enclosure arithmetic.
        let [a,b] = w.sheet.span();
        for u in [0.,0.25,0.5,0.75,1.] {
            for z in [0.,0.5,1.] {
                let value = folding.read([u,a+z*(b-a)]).unwrap().value;
                let (h,_) = field.at([u,z]).unwrap();
                if value.abs() > SOLVED {
                    assert!(h*value > 0.,"wall {k} at ({u}, {z}): H {h}, F″ {value}");
                }
            }
        }
        // (the rows: along the middle of the roll, and through the fold's point there)
        let fold = w.folds.folds.first().map(|f| f.points[f.points.len()/2].us);
        let mut rows = vec![[0.5,0.5]];
        if let Some(us) = fold { let [a,b] = w.sheet.span(); rows.push([0.5,(us[1]-a)/(b-a)]) }
        // (`H` and its gradient in floats at the points `ps` of `cell`, in its coordinates, within
        // the models over it — to the floats' rounding: `H`'s terms cancel to some 1e-11 of them at
        // the fold, where it reads within a few billionths of a unit of its rate)
        let held = |cell: [[f64;2];2],ps: &[[f64;2]]| -> bool {
            let Some((h,[du,dz])) = field.modelled(cell) else { return false };
            let mag = |m: &cad_kernel::util::model::Model| { let r = m.range(); r.lo().abs().max(r.hi().abs()) };
            let rate = mag(&du)+mag(&dz);
            for p in ps {
                let at = [0.5*(cell[0][0]+cell[0][1]+p[0]*(cell[0][1]-cell[0][0])),0.5*(cell[1][0]+cell[1][1]+p[1]*(cell[1][1]-cell[1][0]))];
                let (v,g) = field.at(at).unwrap();
                for (what,x,m,slack) in [("H",v,h,1e-8*rate+1e-9*mag(&h)),("∂H/∂u",g[0],du,1e-7*rate),("∂H/∂z",g[1],dz,1e-7*rate)] {
                    let r = m.range();
                    assert!(r.lo()-slack <= x && x <= r.hi()+slack,"wall {k}: {what} {x:e} at {at:?} not in {r:?} over {cell:?}");
                }
            }
            true
        };
        let across = [[-1.,-1.],[0.,-1.],[1.,-1.],[1.,0.],[1.,1.],[0.,1.],[-1.,1.],[-1.,0.],[0.,0.]];
        for (n,width) in [(4,0.25),(4,1./16.),(4,1./64.)] {
            for &[u0,z] in &rows {
                for i in 0..n {
                    let u = (u0+(i as f64-1.5)*width).clamp(0.5*width,1.-0.5*width);
                    let z = z.clamp(0.5*width,1.-0.5*width);
                    let [l,r,b,t] = [u-0.5*width,u+0.5*width,z-0.5*width,z+0.5*width];
                    if !held([[l,r],[b,t]],&across) {
                        assert!(width > 1./64.,"wall {k}: the cell {:?} bounded",[[l,r],[b,t]]);
                        continue
                    }
                    // (a cell's sides, each a cell no wider than a line, bounded as it is: what the
                    // search reads them by, `zero_set`)
                    if width < 1./16. {
                        let along = [[-1.,-1.],[-1.,0.],[-1.,1.]];
                        for side in [[[l,r],[b,b]],[[l,r],[t,t]],[[l,l],[b,t]],[[r,r],[b,t]]] {
                            let ps: Vec<[f64;2]> = along.iter().map(|p| if side[0][0] == side[0][1] { [0.,p[1]] } else { [p[1],0.] }).collect();
                            assert!(held(side,&ps),"wall {k}: the side {side:?} bounded");
                        }
                    }
                }
            }
        }
    }
    assert!(bounded >= 16,"the walls bounded: {bounded}");
}

/// **Every wall a cut names is built, over a whole turn** (`strips::named`): the tapered thread in
/// mesh over 2π — its walls folding, their rims meeting a turn on — each cut of the strip road's
/// candidates that names a wall lies on a wall built of the group it names, at its own instants:
/// every curve within reach of its strip's faces is built as a wall, whatever its burial says.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the strip road's candidates and cuts over a whole turn")]
fn every_wall_a_cut_names_is_built_over_a_whole_turn() {
    let tool = thread();
    let tol = cad_kernel::geom::tolerance(tool.size());
    let named = cad_kernel::swept::strips::named(&tool,&in_mesh(),[0.,TAU],0.01,tol).unwrap_or_else(|u| panic!("{u:?}"));
    eprintln!("whole turn: {named:?}");
    assert!(named.proved,"every wall searched with enclosures");
    assert_eq!(named.folds,6);
    assert!(named.residual.into_iter().all(|r| r <= SOLVED),"worst [g, F″]: {:?}",named.residual);
    assert_eq!(named.walls,named.by_group.iter().sum::<usize>());
    assert!(named.by_group[3] >= 7,"the missing flank's cuts must be exercised: {named:?}");
    assert!(named.unbuilt.is_empty(),"cuts name walls not built: {:?}",named.unbuilt);
}

/// Audit the actual arrangement before the independent sewing checks.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, arranging the tapered worm's contour")]
fn the_short_turn_contour_has_no_mixed_cells() {
    let tool = thread();
    let tol = cad_kernel::geom::tolerance(tool.size());
    let count = cad_kernel::swept::strips::check_contour(&tool,&in_mesh(),[0.,0.3],0.01,tol).unwrap();
    assert!(count > 0);
}

/// Audit the actual arrangement before the independent sewing checks.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, arranging the tapered worm's contour")]
fn the_whole_turn_contour_has_no_mixed_cells() {
    let tool = thread();
    let tol = cad_kernel::geom::tolerance(tool.size());
    let count = cad_kernel::swept::strips::check_contour(&tool,&in_mesh(),[0.,std::f64::consts::TAU],0.01,tol).unwrap();
    assert!(count > 0);
}

/// The turn begun later, where the start pose cuts the fan of a chain across the corner of two of
/// its edges: the cut's image turns there, and left its samples it stood 1.2e-2 off its curve and
/// the cell beside it read both ways.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, arranging the tapered worm's contour")]
fn a_cut_crossing_a_fan_where_its_chain_turns_leaves_no_mixed_cell() {
    let tool = thread();
    let tol = cad_kernel::geom::tolerance(tool.size());
    let count = cad_kernel::swept::strips::check_contour(&tool,&in_mesh(),[0.3,1.3],0.01,tol).unwrap();
    assert!(count > 0);
}

mod thread;

/// **E3's area factor is `−F″/f_t`** (#1119, `admission::area_factor`), on every kind of face a
/// tool has — a plane side, a cylinder and a cone off a prism's arc, straight and drafted, a cap, a
/// cylinder, a cone, a torus and a conic's surface off a revolution — under a turn seen from a turn
/// about a crossed axis and under a slide seen from one: against the generated surface itself, its
/// points' contact times solved beside the point and its normal by central differences. The way it
/// says is the factor's times the contact condition's rate.
#[test]
fn an_area_factor_is_the_second_rate_over_the_first() {
    use cad_kernel::build::{drafted,revolve,Profile,ProfileEdge};
    use cad_kernel::geom::Frame;
    use cad_kernel::swept::{admission::area_factor,surface::{Meridian,RevolvedSurface},tool::{Tool,ToolSurface}};
    use cad_kernel::util::space::{dot,sub};
    let z = Frame {o:[0.,0.,0.],x:[1.,0.,0.],y:[0.,1.,0.],z:[0.,0.,1.]};
    // a slot's outline: two lines, two half circles
    let slot = Profile {origin:[0.;3],normal:[0.,0.,1.],names:Vec::new(),loops:vec![vec![
        ProfileEdge::Line {a:[-1.,-1.,0.],b:[1.,-1.,0.]},
        ProfileEdge::Arc {frame:Frame {o:[1.,0.,0.],..z},r:1.,span:Some([-FRAC_PI_2,FRAC_PI_2])},
        ProfileEdge::Line {a:[1.,1.,0.],b:[-1.,1.,0.]},
        ProfileEdge::Arc {frame:Frame {o:[-1.,0.,0.],..z},r:1.,span:Some([FRAC_PI_2,3.*FRAC_PI_2])},
    ]]};
    let straight = cad_kernel::build::prism(&slot,-1.,1.).unwrap();
    let leaning = drafted(&slot,-1.,1.,8f64.to_radians()).unwrap();
    let turned = revolve(&polygon(&[[1.,0.,-1.],[2.,0.,-1.],[1.5,0.,1.],[1.,0.,1.]]),[0.;3],[0.,0.,1.],TAU).unwrap();
    let mut faces: Vec<ToolSurface> = [&straight,&leaning,&turned].iter().flat_map(|b| Tool::read(b,1.).unwrap().faces).collect();
    let bent = |name: &str,m: Meridian| ToolSurface::Revolved(RevolvedSurface::new(name.into(),m,[0.;3],[0.,0.,1.],TAU));
    faces.push(bent("torus",Meridian::round([2.,0.,0.],[1.,0.,0.],[0.,0.,1.],0.5,0.3,1.9)));
    faces.push(bent("conic",Meridian::Conic {a:[1.,0.,-1.],m:[2.2,0.,0.1],b:[1.2,0.,1.],w:0.6}));
    let turn = |origin,axis,ratio| Box::new(Trajectory::Twist(Screw {origin,axis,ratio,advance:0.}));
    let seen = Trajectory::Relative {source:turn([0.;3],[0.6,0.,0.8],1.),observer:turn([7.,1.,0.],[0.,0.8,0.6],0.4)};
    let rack = Trajectory::Relative {source:Box::new(Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:0.,advance:5.*TAU})),
        observer:turn([5.,0.,0.],[0.,0.6,0.8],1.)};
    let mut read = vec![0;faces.len()];
    for path in [&seen,&rack] {
        // the contact condition's rate and the contact's time nearest `t`, on the chart's own normal
        let g = |f: &ToolSurface,u: f64,v: f64,t: f64| { let (s,m) = (f.at(u,v).unwrap(),path.at(t).unwrap());
            dot(m.vector(cross(s.du,s.dv)),m.velocity(s.position)) };
        let time = |f: &ToolSurface,u: f64,v: f64,mut t: f64| { for _ in 0..30 {
            let h = 1e-5;
            t -= g(f,u,v,t)*2.*h/(g(f,u,v,t+h)-g(f,u,v,t-h));
        } t };
        for (f,read) in faces.iter().zip(&mut read) {
            for i in 1..6 { for j in 1..8 {
                let (u,v) = (i as f64/6.+0.01,j as f64/8.+0.013);
                let ts: Vec<f64> = (0..=120).map(|k| -1.5+k as f64/40.).collect();
                for w in ts.windows(2) {
                    if g(f,u,v,w[0])*g(f,u,v,w[1]) >= 0. { continue }
                    let t = time(f,u,v,0.5*(w[0]+w[1]));
                    let s = f.at(u,v).unwrap();
                    let n = cross(s.du,s.dv);
                    let rate = (g(f,u,v,t+1e-5)-g(f,u,v,t-1e-5))/2e-5/norm(n);
                    // (beside two times merging the image's own differences are no oracle)
                    if rate.abs() < 0.05 { continue }
                    let at = |u: f64,v: f64| path.at(time(f,u,v,t)).unwrap().point(f.at(u,v).unwrap().position);
                    // (extrapolated from a step and its half: near two times merging the image bends hard)
                    let differenced = |h: f64| {
                        let across = |a: [f64;3],b: [f64;3]| sub(a,b).map(|x| x/(2.*h));
                        let image = cross(across(at(u+h,v),at(u-h,v)),across(at(u,v+h),at(u,v-h)));
                        dot(image,path.at(t).unwrap().vector(n))/dot(n,n)
                    };
                    let want = (4.*differenced(5e-5)-differenced(1e-4))/3.;
                    let (factor,way) = area_factor(f,path,t,u,v).unwrap();
                    assert!((factor-want).abs() <= 1e-5*(1.+want.abs()),"`{}` at ({u}, {v}), {t}: {factor} against {want}, its rate {rate}",f.name());
                    assert!((way-factor*rate).abs() <= 1e-6*(1.+way.abs()),"`{}` at ({u}, {v}), {t}: its way {way} against {}",f.name(),factor*rate);
                    *read += 1;
                }
            } }
        }
    }
    assert!(read.iter().all(|&n| n > 0),"a face is touched nowhere: {read:?}");
}

/// **`F″` is one function, on every kind of surface** (#1119, `smooth::second_rate`): the second rate
/// by the roll of a fixed point's distance from the tool, where the tool touches it — against that
/// distance itself, the point carried in the tool's own frame under a twist whose rate is its own and
/// its foot on the surface solved, differenced twice. And the way a contact that stands still on the
/// tool runs there (`smooth::contact_tangent`), its angle to the velocity `−F″`'s: against the
/// contact beside the point.
#[test]
fn the_second_rate_is_the_distances_own_on_every_kind_of_surface() {
    use cad_kernel::geom::{second,Surface};
    use cad_kernel::swept::smooth::{contact_tangent,second_rate};
    use cad_kernel::trajectory::Twist;
    use cad_kernel::util::space::{add,dot,scale,sub,unit};
    type V = [f64;3];
    let mut surfaces = crate::enclosures::surfaces();
    let net = surfaces.iter().find_map(|x| if let Surface::BSpline(f,n) = &x.1 { (x.0 == "a quintic net").then(|| Surface::Offset(*f,n.clone(),0.2)) } else { None }).unwrap();
    surfaces.push(("a net's offset",net,[[0.,1.],[0.,1.]]));
    let mut rng = cad_kernel::util::rng::Rng::new(0x1119);
    let (mut worst,mut past) = (0f64,0);
    for (name,s,[u,v]) in &surfaces {
        let mut read = 0;
        for _ in 0..40 {
            let mut of = |r: [f64;2]| r[0]+(r[1]-r[0])*rng.uniform(0.1,0.9);
            let uv = [of(*u),of(*v)];
            let (x,su,sv) = s.d1(uv);
            let n = unit(cross(su,sv));
            // (off a crease of the kind, where its second partials are two)
            if norm(cross(su,sv)) < 0.05*norm(su)*norm(sv) || (*name == "a kinked net" && ((uv[0]-0.7).abs() < 0.02 || (uv[1]-0.4).abs() < 0.02)) { continue }
            let mut some = |k: f64| -> V { std::array::from_fn(|_| rng.uniform(-k,k)) };
            let (omega,domega,dv0,along) = (some(1.),some(1.),some(1.),some(1.));
            // a velocity in the tangent plane at `x`: the tool touches it there
            let vx = sub(along,scale(n,dot(along,n)));
            let w = Twist {omega,v0:sub(vx,cross(omega,x))};
            let dw = Twist {omega:domega,v0:dv0};
            // the point in the tool's frame `t` on, and its distance from the surface along `n`
            let speed = |q: V,t: f64| { let (o,v0) = (add(w.omega,scale(dw.omega,t)),add(w.v0,scale(dw.v0,t))); scale(add(v0,cross(o,q)),-1.) };
            let carried = |t: f64| { let mut q = x; let m = 8; let h = t/m as f64;
                for i in 0..m { let a = i as f64*h; let k1 = speed(q,a); let k2 = speed(add(q,scale(k1,0.5*h)),a+0.5*h);
                    let k3 = speed(add(q,scale(k2,0.5*h)),a+0.5*h); let k4 = speed(add(q,scale(k3,h)),a+h);
                    q = add(q,scale(add(add(k1,scale(k2,2.)),add(scale(k3,2.),k4)),h/6.)) } q };
            let off = |t: f64| { let q = carried(t); let mut p = uv;
                for _ in 0..60 {
                    let (y,a,b) = s.d1(p);
                    let [i,j] = { let d = sub(q,y); let (aa,ab,bb) = (dot(a,a),dot(a,b),dot(b,b)); let (da,db) = (dot(d,a),dot(d,b)); let det = aa*bb-ab*ab;
                        [(da*bb-db*ab)/det,(db*aa-da*ab)/det] };
                    p = [p[0]+i,p[1]+j];
                }
                let (y,a,b) = s.d1(p);
                dot(sub(q,y),unit(cross(a,b))) };
            let twice = |h: f64| (off(h)-2.*off(0.)+off(-h))/(h*h);
            let want = (4.*twice(1e-3)-twice(2e-3))/3.;
            let (got,terms) = second_rate(s,uv,&w,&dw).unwrap();
            // (the terms its rounding is read by do not count the surface's curving)
            let size = terms+got.abs()+want.abs();
            worst = worst.max((got-want).abs()/size);
            assert!((got-want).abs() <= 2e-5*size,"{name} at {uv:?}: {got} against {want}");
            // the contact under `w` held, a step along its tangent either way
            let t = contact_tangent([su,sv],second(s,uv),vx,omega).unwrap();
            let still = second_rate(s,uv,&w,&Twist {omega:[0.;3],v0:[0.;3]}).unwrap().0;
            let turned = dot(cross(t,vx),n)+still*norm(cross(su,sv));
            assert!(turned.abs() <= 1e-9*(norm(t)*norm(vx)+1e-12),"{name} at {uv:?}: the tangent's angle to the velocity is not `F″`'s, {turned}");
            if still < 0. { past += 1 }
            let (aa,ab,bb) = (dot(su,su),dot(su,sv),dot(sv,sv));
            let step = { let (da,db) = (dot(t,su),dot(t,sv)); let det = aa*bb-ab*ab; [(da*bb-db*ab)/det,(db*aa-da*ab)/det] };
            let g = |k: f64| { let (y,a,b) = s.d1([uv[0]+k*step[0],uv[1]+k*step[1]]); dot(unit(cross(a,b)),w.velocity(y)) };
            let h = 1e-5/(1.+step[0].abs()+step[1].abs());
            assert!(((g(h)-g(-h))/(2.*h)).abs() <= 1e-5*(norm(t)*(norm(omega)+norm(vx))+1.),"{name} at {uv:?}: `n · v` changes along its tangent");
            read += 1;
        }
        assert!(read >= 20,"{name}: read at {read} places");
    }
    eprintln!("{} kinds, {worst:.1e} of its terms off at the most, {past} past a fold",surfaces.len());
    assert!(past > 0,"no contact read past a fold");
}

/// **The two closed forms a road reads `F″` by are that function's values** (#1119): a ring's bend at
/// a contact (`Ring::bends`, a surface of revolution) and a plane face's fold (`general::second_rate`).
#[test]
fn a_rings_bend_and_a_plane_faces_fold_are_the_second_rate() {
    use cad_kernel::build::{prism,torus};
    use cad_kernel::swept::{general,rings::Ring,smooth::second_rate};
    use cad_kernel::trajectory::Twist;
    use cad_kernel::util::space::dot;
    let ring = torus([0.;3],[0.,0.,1.],3.,1.).unwrap();
    let read = Ring::read(&ring).unwrap();
    let mut rng = cad_kernel::util::rng::Rng::new(0x1120);
    let mut twist = || Twist {omega:std::array::from_fn(|_| rng.uniform(-1.,1.)),v0:std::array::from_fn(|_| rng.uniform(-2.,2.))};
    let mut contacts = 0;
    for _ in 0..20 {
        let (w,dw) = (twist(),twist());
        for k in 0..12 {
            for (x,bend) in read.bends(&w,&dw,k as f64*TAU/12.) {
                let face = &ring.faces()[0];
                let uv = face.surface.inverse(x);
                let (at,su,sv) = face.surface.d1(uv);
                assert!(distance(at,x) < 1e-9);
                // (the ring's normal is outward, the surface's its partials')
                let outward = dot(cross(su,sv),[x[0]*(1.-3./x[0].hypot(x[1])),x[1]*(1.-3./x[0].hypot(x[1])),x[2]]).signum();
                let (f,terms) = second_rate(&face.surface,uv,&w,&dw).unwrap();
                assert!((outward*f-bend).abs() <= 1e-9*(terms+bend.abs()),"at {x:?}: {bend} against {}",outward*f);
                contacts += 1;
            }
        }
    }
    assert!(contacts > 100,"{contacts} contacts read");
    let block = prism(&polygon(&[[-1.,-1.,0.],[1.,-1.,0.],[1.5,1.,0.],[-1.,1.,0.]]),0.,2.).unwrap();
    for (f,face) in block.faces().iter().enumerate() {
        let (w,dw) = (twist(),twist());
        let uv = [0.3,0.4];
        let (x,su,sv) = face.surface.d1(uv);
        let n = cross(su,sv);
        let outward = dot(n,[x[0],x[1],x[2]-1.]).signum();
        // (`F″` is asked at a contact: `v` in the plane)
        let v = w.velocity(x);
        let w = Twist {v0:std::array::from_fn(|k| w.v0[k]-dot(n,v)*n[k]/dot(n,n)),..w};
        let (want,terms) = second_rate(&face.surface,uv,&w,&dw).unwrap();
        let got = general::second_rate(&block,f,x,&w,&dw).unwrap();
        assert!((got-outward*want).abs() <= 1e-12*terms,"face {f}: {got} against {}",outward*want);
    }
}

/// **A contact folds where `F″` is nought along it** (#1119, `contacts::piece_folds`): a ring slid at
/// leans from its axis, its contact's folds the roots of `F″` along each piece — in the chords where
/// the piece's shadow along the slide turns back, and no others, and at each `F″` nought to the
/// chord's sag; none at a lean whose shadow does not turn.
#[test]
fn a_contacts_folds_are_the_roots_of_the_second_rate_along_it() {
    use cad_kernel::query::Located;
    use cad_kernel::swept::{contacts::{face_contact,piece_folds,Contact},smooth::second_rate};
    use cad_kernel::trajectory::Twist;
    use cad_kernel::util::space::{dot,lerp,scale,sub};
    let ring = cad_kernel::build::torus([0.;3],[0.,0.,1.],3.,1.).unwrap();
    let located = Located::new(&ring,1e-6);
    let still = Twist {omega:[0.;3],v0:[0.;3]};
    let mut folded = 0;
    for lean in [10f64,60.,70.,80.] {
        let way = [lean.to_radians().sin(),0.,lean.to_radians().cos()];
        let w = Twist {omega:[0.;3],v0:way};
        let Contact::Pieces(pieces) = face_contact(&ring,&located,0,&w,1e-6,64) else { panic!("{lean}°: no pieces") };
        let mut found = 0;
        for q in &pieces {
            let shadow = |p: [f64;3]| sub(p,scale(way,dot(p,way)));
            // (a point laid twice parts no chords)
            let steps: Vec<_> = q.points.windows(2).enumerate().filter(|(_,p)| distance(p[0],p[1]) > 1e-9)
                .map(|(i,p)| (i,sub(shadow(p[1]),shadow(p[0])))).collect();
            let turns: Vec<usize> = steps.windows(2).filter(|s| dot(s[0].1,s[1].1) < 0.).map(|s| s[1].0).collect();
            let folds = piece_folds(q,&ring.faces()[0].surface,&w);
            // (each fold in one of the two chords its turning point parts, and each turn a fold's)
            assert_eq!(folds.len(),turns.len(),"{lean}°: folds {folds:?}, its shadow turning at {turns:?}");
            for (&(k,x),&i) in folds.iter().zip(&turns) {
                assert!(k == i || k+1 == i,"{lean}°: a fold in chord {k}, its shadow turning at {i}");
                let uv = [0,1].map(|d| q.uv[k][d]+(q.uv[k+1][d]-q.uv[k][d])*x);
                let f = second_rate(&ring.faces()[0].surface,uv,&w,&still).unwrap().0;
                assert!(f.abs() < 1e-7,"{lean}°: `F″` {f} at a fold");
                assert!(distance(ring.faces()[0].surface.point(uv),lerp(q.points[k],q.points[k+1],x)) < 0.01);
            }
            found += folds.len();
        }
        eprintln!("{lean}°: {} pieces, {found} folds",pieces.len());
        folded += found;
        assert!(lean > 45. || found == 0,"{lean}°: {found} folds in a sheet with none");
    }
    assert!(folded > 0,"no lean folded");
}
