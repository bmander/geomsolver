//! A sweep built through the public kernel API. Check it independently
//! by the inequalities in brep-bench, without using the kernel's field.
#[path = "../../examples/support/worm.rs"]
mod worm;

use cad_kernel::{geom,props,step,step_read,swept::strips,topo::Brep};
use std::f64::consts::{FRAC_PI_2,TAU};
use std::time::Instant;
use worm::Worm;

fn fitted(w: &Worm,roll: [f64;2],spacing: f64) -> Brep {
    let tool = w.tool().unwrap();
    let tol = geom::tolerance(tool.size());
    let start = Instant::now();
    let b = cad_kernel::sweeps::fitted(&tool,&w.motion(),roll,spacing,tol).unwrap();
    eprintln!("roll {roll:?} in {:?} with {} faces",start.elapsed(),b.faces().len());
    b.check(tol).unwrap();
    assert_eq!(b.lumps().len(),1);
    assert_eq!(b.shells().len(),1);
    assert!(b.faces().iter().all(|f| matches!(f.surface,geom::Surface::BSpline(..))));
    b
}

/// Monte Carlo of the set definition. Undo the gear turn, compute the
/// radius and phase about X and test the rack section. The angular
/// samples include both end poses. The step can skip poses until the
/// currently violated inequality could change sign.
fn volume(w: &Worm,[from,to]: [f64;2],n: usize,corner: [f64;3],size: [f64;3]) -> (f64,f64) {
    let (taper,slope) = (w.taper.tan(),w.pressure.tan());
    let [x0,x1] = w.axial;
    let speed = w.ratio.abs()*(corner[0]+size[0]).hypot(corner[1]+size[1]);
    let radial_speed = speed*(1.+taper.abs());
    let inner = w.radius-w.depth+x0.min(x1)*taper;
    let phase_speed = 1.+speed/inner+(speed+radial_speed*slope)/w.rise;
    // Fixed stream for reproducible changes to the geometry.

    let mut seed=42u64;
    let mut random=|| {
        seed=seed.wrapping_add(0x9e3779b97f4a7c15);
        let mut z=seed;
        z=(z^(z>>30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z=(z^(z>>27)).wrapping_mul(0x94d049bb133111eb);
        (z^(z>>31)) as f64/18446744073709551616.
    };
    let turn=to-from;
    let mut count=0;
    let stations=(turn*4000.).ceil() as usize;
    let sample:Vec<_>=(0..=stations).map(|k|{let t=from+turn*k as f64/stations as f64;let(s,c)=(t*w.ratio).sin_cos();(s,c,t)}).collect();
    for _ in 0..n {
        let [x,y,z] = [0,1,2].map(|k| corner[k]+size[k]*random());
        let mut i=0;
        while i<=stations {
            let(s,c,t)=sample[i];
            let (a,b)=(x*c-y*s,x*s+y*c-w.offset);
            let u=(b*b+z*z).sqrt()-w.radius-a*taper;
            let gap=(a-x1).max(x0-a).max(u.abs()-w.depth);
            if gap>0. {
                i+=1+(gap/radial_speed*(stations as f64/turn)) as usize;
                continue
            }
            let xi=a/w.rise-z.atan2(b)+t;
            let g=(xi-TAU*(xi/TAU).round()).abs()+u*slope/w.rise-FRAC_PI_2;
            if g<=0. { count+=1;break }
            i+=1+(g/phase_speed*(stations as f64/turn)) as usize;
        }
    }
    let p=count as f64/n as f64;
    let v=size[0]*size[1]*size[2];
    (v*p,v*(p*(1.-p)/n as f64).sqrt())
}

fn compare(turn: f64) -> Brep {
    let b = fitted(&Worm::default(),[0.,turn],0.6);
    let v = props::volume(&b);
    let (estimate,error) = volume(&Worm::default(),[0.,turn],1_000_000,[26.,5.,-13.],[26.,38.,26.]);
    eprintln!("volume {v}, direct estimate {estimate} ± {error}");
    assert!((v-estimate).abs() <= error);
    b
}

#[test]
fn a_short_roll_closes() { compare(0.3); }

/// Whether the worm turned over the roll holds `p`, by its inequalities at `n` poses a radian:
/// nothing of the kernel's. (The tool's axis stands at `z = radius`, the inequalities' at nought.)
fn held(w: &Worm,[from,to]: [f64;2],n: f64,[x,y,z]: [f64;3]) -> bool {
    let z = z-w.radius;
    let (taper,slope,[x0,x1]) = (w.taper.tan(),w.pressure.tan(),w.axial);
    let last = (((to-from)*n).ceil() as usize).max(1);
    (0..=last).any(|k| {
        let t = from+(to-from)*k as f64/last as f64;
        let (s,c) = (t*w.ratio).sin_cos();
        let (a,b) = (x*c-y*s,x*s+y*c-w.offset);
        let u = b.hypot(z)-w.radius-a*taper;
        let xi = a/w.rise-z.atan2(b)+t;
        a >= x0 && a <= x1 && u.abs() <= w.depth && (xi-TAU*(xi/TAU).round()).abs()+u*slope/w.rise <= FRAC_PI_2
    })
}

/// **Every face of `b` stands where the worm's sweep ends, turned out of it** (#1121): at a grid of
/// its own points, the worm's inequalities hold the point five microns behind the face and not the
/// one five microns before it. (The road's judge reads each face at four points, against the
/// kernel's own membership and its own reading of the solid.)
fn faces_stand(b: &Brep,w: &Worm,roll: [f64;2],tol: f64,n: usize) {
    let (read,wrong) = faces_read(b,w,roll,tol,n);
    eprintln!("{read} points of {} faces read, {} wrong {:?}",b.faces().len(),wrong.len(),&wrong[..wrong.len().min(6)]);
    assert!(144*read > 5*n*n*b.faces().len() && wrong.is_empty());
}

/// How many points `faces_stand` reads, and each that stands wrong: its face and where.
fn faces_read(b: &Brep,w: &Worm,roll: [f64;2],tol: f64,grid: usize) -> (usize,Vec<(usize,[f64;3])>) {
    const OFF: f64 = 5e-3;
    let on = cad_kernel::Located::new(b,tol);
    // (at poses close enough to find a point held for the moment a contact passes it, where those
    // farther apart miss it)
    let held = |p: [f64;3]| held(w,roll,4000.,p) || held(w,roll,200_000.,p);
    let (mut read,mut wrong) = (0usize,Vec::new());
    for fi in 0..b.faces().len() {
        let [[u0,v0],[u1,v1]] = on.parameter_box(fi);
        for k in 0..grid*grid {
            let uv = [u0+(u1-u0)*((k%grid) as f64+0.41)/grid as f64,v0+(v1-v0)*((k/grid) as f64+0.57)/grid as f64];
            if !on.holds_parameters(fi,uv) { continue }
            // (its normal where it stands on its own sheet: `outward` seeks the point's foot again,
            // which on a wall folded back beside itself may be the other layer's)
            let f = &b.faces()[fi];
            let (p,Some(n)) = (f.surface.point(uv),f.surface.normal(uv)) else { continue };
            let n = if f.reversed { n.map(|x| -x) } else { n };
            let stands = |off: f64| {
                let [before,behind] = [off,-off].map(|h| held([0,1,2].map(|i| p[i]+h*n[i])));
                behind && !before
            };
            read += 1;
            // (nearer an edge than the step, a point a step off is past the next face: a face off by
            // the step or more is wrong at the smaller one too. On an edge it is on two faces)
            if !stands(OFF) && !stands(1e-4) && on.face_place(fi,p) != cad_kernel::Place::On { wrong.push((fi,p)) }
        }
    }
    (read,wrong)
}

/// The reading tells a wrong solid from a right one: the worm at rest stands where its inequalities
/// do, and not where they do turned a tenth of a radian.
#[test]
fn a_face_out_of_its_place_is_read() {
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let tol = geom::tolerance(tool.size());
    faces_stand(&tool,&w,[0.,0.],tol,24);
    let (read,wrong) = faces_read(&tool,&w,[0.,0.1],tol,24);
    assert!(wrong.len() > read/10,"{} of {read}",wrong.len());
}

/// **A wall's box holds it and little more** (#1121): each candidate sheet of a radian's roll boxed
/// about every point of it, no more than three times across what its points are. Its poses' ranges
/// over the roll taken together, the walls were boxed up to 2.7 m across, and the judge of the built
/// solid read its grid in the empty space about it and its faces a quarter of a millimetre off.
#[test]
fn a_walls_box_holds_it_and_little_more() {
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let (sheets,_) = strips::candidate_sheets(&tool,&w.motion(),[0.,1.],geom::tolerance(tool.size())).unwrap();
    let size = |lo: [f64;3],hi: [f64;3]| [0,1,2].map(|k| hi[k]-lo[k]).iter().fold(0f64,|m,x| m.hypot(*x));
    let mut loose = Vec::new();
    for (i,b) in sheets.iter().enumerate().skip(2) {
        let s = &b.faces()[0].surface;
        let (lo,hi) = b.bounds();
        let (mut l,mut h) = ([f64::INFINITY;3],[f64::NEG_INFINITY;3]);
        // (over its own stretch of the roll: a wall whose contact leaves its face stops there)
        let geom::Surface::Defined(_,d) = s else { continue };
        let spans = &d.of::<cad_kernel::family::Sheet>().unwrap().stations.spans;
        let (v0,v1) = (spans[0][0],spans[spans.len()-1][1]);
        for k in 0..33*129 {
            let p = s.point([(k%33) as f64/32.,v0+(v1-v0)*(k/33) as f64/128.]);
            for a in 0..3 { l[a] = l[a].min(p[a]); h[a] = h[a].max(p[a]) }
        }
        assert!((0..3).all(|a| lo[a] <= l[a]+1e-9 && hi[a] >= h[a]-1e-9),"sheet {i}: {lo:?} {hi:?} about {l:?} {h:?}");
        let (is,its) = (size(lo,hi),size(l,h));
        eprintln!("sheet {i} {}: boxed {is:.2}, stands in {its:.2}",s.kind());
        if is > 3.*its { loose.push((i,is,its)) }
    }
    assert!(loose.is_empty(),"sheets boxed past three times their size: {loose:?}");
}

/// **The strip road closes the thread turned over a roll** (#1121): every face an exact sheet and
/// every edge sewn by the meeting it lies on, one closed shell that passes its check; its volume
/// within a standard error of the sweep's set definition, and, closer than that can say, within a
/// thousandth of the fitted road's at a spacing its volume has settled to. Here from 0 to `turn`.
fn stripped(turn: f64) { stripped_reading([0.,turn],24); }

/// `stripped` over `roll`, each face read on a grid of `n` by `n`.
fn stripped_reading(roll: [f64;2],n: usize) {
    let w = Worm::default();
    let v = closed_by_strips(&w,roll,n);
    let (estimate,error) = volume(&w,roll,1_000_000,[26.,5.,-13.],[26.,38.,26.]);
    eprintln!("direct estimate {estimate} ± {error}");
    assert!((v-estimate).abs() <= error);
}

/// The strip road's solid of `w` over `roll`, held to its faces' places, each read on a grid of `n`
/// by `n`, and to the fitted road's volume: its own.
fn closed_by_strips(w: &Worm,roll: [f64;2],n: usize) -> f64 {
    let tool = w.tool().unwrap();
    let tol = geom::tolerance(tool.size());
    let b = strips::built(&tool,&w.motion(),roll,0.01,tol).unwrap_or_else(|e| panic!("{e:?}"));
    b.check(tol).unwrap();
    assert_eq!((b.lumps().len(),b.shells().len()),(1,1));
    faces_stand(&b,w,roll,tol,n);
    let v = props::volume(&b);
    let near = props::volume(&fitted(w,roll,0.15));
    eprintln!("{} faces, volume {v}, fitted {near}",b.faces().len());
    assert!((v/near-1.).abs() <= 1e-3);
    v
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over 0.3 rad and its judge")]
fn the_strip_road_closes_a_short_roll() { stripped(0.3); }

/// Past the end pose's rim a cut crosses it a hair from the corner where the start pose cuts the
/// wall: the rim read by its chords, 2.9e-4 off it, the two were not one vertex and the shell open.
#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over 0.8 rad and its judge")]
fn the_strip_road_closes_where_a_cut_crosses_a_rim_beside_a_corner() { stripped(0.8); }

/// A slighter thread, its taper 2° and its pressure 14.5° (#699): with a face's own edges read by 16
/// chords each its boundary was refused, a piece of a cut left open; by 256 it closes.
#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over 0.8 rad and its judge")]
fn the_strip_road_closes_where_a_faces_edges_are_read_by_more_chords() {
    let w = Worm {axial:[30.,35.1],depth:1.7,taper:2f64.to_radians(),pressure:14.5f64.to_radians(),..Worm::default()};
    let v = closed_by_strips(&w,[0.,0.8],24);
    // (read in a box close about it, to a part in a thousand of its volume)
    let (estimate,error) = volume(&w,[0.,0.8],16_000_000,[28.,19.,-10.],[10.,22.,20.]);
    eprintln!("direct estimate {estimate} ± {error}");
    assert!(error < 0.4 && (v-estimate).abs() <= 3.*error);
}

/// Two fans meet in a cut found only from the circle the tool's end plane ends in, on the turn its
/// edge runs over; and three slivers at a corner of the end pose are buried by less than the
/// tolerance.
#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over a radian and its judge")]
fn the_strip_road_closes_a_radian() { stripped(1.); }

/// **The strip road closes the whole turn** (#1121). A wall tangent to a vertex's path at one instant
/// meets the vertex's fan within the tolerance some way along its rail: that touch was laid as a
/// cut, and its ends cut the rails at two points a hair apart; where it ran on past the rail the two
/// curves crossed as often as their rounding does, and its stretch along the rail was a second edge
/// beside the rail's. No face filled the lenses between, and the turn was refused. Its faces are
/// read on a coarser grid than the shorter rolls': by the inequalities each point is posed over the
/// whole turn.
#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over a whole turn and its judge")]
fn the_strip_road_closes_a_whole_turn() { stripped_reading([0.,TAU],6); }

/// The fan of `read`'s chain `chain` over `roll`: its edges posed along `path`, a sheet of one face.
fn fan(read: &cad_kernel::swept::smooth::Smooth,chain: usize,path: &cad_kernel::trajectory::Trajectory,roll: [f64;2]) -> Brep {
    use cad_kernel::{family::{Rail,Rim,Run,pose_numbers,solved},topo::{Coedge,EdgeCurve,Face,Pcurve}};
    let edges = &read.chains[chain].edges;
    let pieces = edges.iter().map(|&(e,rev)| {
        let edge = &read.brep.edges()[e];
        let EdgeCurve::Curve(c) = &edge.curve else { panic!("edge {e} has no curve") };
        (c.clone(),if rev { [edge.t[1],edge.t[0]] } else { edge.t })
    }).collect();
    let run = Run::Carried(cad_kernel::chained::Chained::curve(pieces).unwrap());
    let numbers = |s: f64| -> Result<Vec<Vec<f64>>,cad_kernel::KernelError> {
        let pose = path.pose(s)?;
        Ok(vec![[&pose_numbers(pose.r,pose.p)[..],&[0.,edges.len() as f64]].concat()])
    };
    let sheet = std::sync::Arc::new(solved(&[run],&numbers,roll,1e-10*read.brep.size(),&[],8).unwrap().remove(0));
    let surface = geom::Surface::Defined(geom::Frame::WORLD,geom::DefinedSurface::of_shared(sheet.clone()));
    let [a,b] = roll;
    let mut out = Brep::editor();
    let v = [(0.,a),(1.,a),(1.,b),(0.,b)].map(|(u,s)| out.vertex(surface.point([u,s])));
    let along = |s: f64| EdgeCurve::Curve(Rim::curve(sheet.clone(),s));
    let up = |u: f64| EdgeCurve::Curve(Rail::curve(sheet.clone(),u));
    let e = [out.edge(along(a),[0.,1.],[v[0],v[1]]),out.edge(up(1.),[a,b],[v[1],v[2]]),
        out.edge(along(b),[0.,1.],[v[3],v[2]]),out.edge(up(0.),[a,b],[v[0],v[3]])];
    let sides = [([0.,a],[1.,a]),([1.,a],[1.,b]),([0.,b],[1.,b]),([0.,a],[0.,b])];
    let lp = (0..4).map(|k| Coedge {edge:e[k],reversed:k > 1,pcurve:Pcurve::Line {a:sides[k].0,b:sides[k].1}}).collect();
    out.face(Face {surface,reversed:false,loops:vec![lp],name:"a fan".into()});
    out.finish()
}

/// **A fan's cut by the wall beside it ends where the wall's fold does** (#699,
/// `swept::cuts::rail_landed`): a wall and its edge's fan touch along the whole rail they share, so
/// their equations hold at every point of it and place no end. The end is read by the flank's own
/// inequality, `g` below: the cut's point is on it at two instants, the fan's and the wall's, with no
/// rate at the wall's; where the two are one instant, `g` and its first and second rates in it are
/// nought. A step past the end was landed 0.035 of the chain back along the rail, and the cut laid
/// over again beside itself.
#[test]
fn a_fans_cut_ends_at_its_walls_fold() {
    use cad_kernel::swept::{cuts::{cuts,Partner,Tracing},member::{Solid,Swept},smooth::Smooth};
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let tol = geom::tolerance(tool.size());
    let roll = [0.,3.1];
    let read = Smooth::read(&tool,tol).unwrap();
    let path = w.motion();
    let solid = Solid::new(&tool,0.01,1.).unwrap();
    let swept = Swept::new(&solid,&path,roll);
    let g = |p: [f64;3],t: f64| -> f64 {
        let (s,c) = (t*w.ratio).sin_cos();
        let (a,b,z) = (p[0]*c-p[1]*s,p[0]*s+p[1]*c-w.offset,p[2]-w.radius);
        let xi = a/w.rise-z.atan2(b)+t;
        (xi-TAU*(xi/TAU).round()).abs()+(b.hypot(z)-w.radius-a*w.taper.tan())*w.pressure.tan()/w.rise-FRAC_PI_2
    };
    let (mut ends,mut wrong) = (0,Vec::new());
    for chain in 0..read.chains.len() {
        let sheet = fan(&read,chain,&path,roll);
        let own = |_: usize,_: usize| Some(Partner::Fan {chain});
        let ctx = Tracing::new(&read,&swept,roll,std::slice::from_ref(&sheet),tol,&own);
        let cs = cuts(&ctx,tol,1,24,&|_,_| false).unwrap();
        for c in cs {
            // (a wall beside the fan: one whose group its chain bounds)
            let Partner::Wall {group} = c.partner else { continue };
            if !read.chains[chain].groups.contains(&group) { continue }
            for i in [0,c.pts.len()-1] {
                let (p,s) = (c.pts[i],c.instants[i]);
                if (s-c.uv[i][1]).abs() > 1e-6 { continue }
                let h = 1e-3;
                let [a,m,z] = [-h,0.,h].map(|d| g(p,s+d));
                let rates = [m,(z-a)/2./h,(z-2.*m+a)/h/h];
                if rates[0].abs() > 1e-9 || rates[1].abs() > 1e-7 || rates[2].abs() > 1e-6 { wrong.push((chain,s,rates)) }
                ends += 1;
            }
        }
    }
    assert!(ends >= 2,"the ends on a rail shared with a wall: {ends}");
    assert!(wrong.is_empty(),"(chain, instant, [g, g′, g″]) of the cuts ended off their wall's fold: {wrong:?}");
}

/// Half a turn, short of it: a fan's cut leaves the wall it is met by between two of its points,
/// and its image there ended at the first, a loose end inside the wall, a step short of the rail it
/// crosses. The wall's part past the cut was one cell with the part before it, and the shell open.
#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over 3.1 rad and its judge")]
fn the_strip_road_closes_where_a_cut_leaves_its_partner() { stripped_reading([0.,3.1],10); }

/// A radian from 0.3: a sliver of a wall between its fold and a fan's cut is buried by 1e-10, and
/// read on the boundary at the few of its points nearest the corner the two share.
#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over a radian from 0.3 and its judge")]
fn the_strip_road_closes_where_a_sliver_is_barely_buried() { stripped_reading([0.3,1.3],24); }

#[test]
fn a_radian_closes() { compare(1.); }

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, full sweep and STEP round trip")]
fn a_whole_turn_closes_and_round_trips() {
    let b = compare(TAU);
    let tol = geom::tolerance(b.size());
    let file = step::write(&b,"Tapered worm sweep",tol,step::Fit::Exact).unwrap();
    let solids = step_read::read(&file).unwrap();
    assert_eq!(solids.len(),1);
    let read = &solids[0].brep;
    read.check(tol).unwrap();
    assert!((props::volume(read)/props::volume(&b)-1.).abs() < 1e-8);
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, thread parameter changes")]
fn tapered_sweeps_follow_the_tool_and_the_observer() {
    let cases = [
        Worm {taper:2f64.to_radians(),rise:0.85,depth:1.8,ratio:1./40.,..Worm::default()},
        Worm {taper:8f64.to_radians(),rise:1.4,pressure:25f64.to_radians(),ratio:1./20.,..Worm::default()},
        Worm {axial:[25.,38.],radius:7.,offset:28.,pressure:15f64.to_radians(),ratio:-1./32.,..Worm::default()},
    ];
    for case in cases {
        let tool = case.tool().unwrap();
        let whole = fitted(&case,[TAU,0.],0.6);
        let part = fitted(&case,[0.,1.],0.6);
        let (v,w) = (props::volume(&part),props::volume(&whole));
        let (mean,error) = volume(&case,[0.,TAU],500_000,[10.,0.,-16.],[46.,51.,32.]);
        eprintln!("variant volumes {v}, {w}, direct estimate {mean} ± {error}");
        assert!(props::volume(&tool) < v && v < w);
        assert!((w-mean).abs() < 3.*error);
    }
}

#[test]
fn unrelated_geometry_and_invalid_resolution_are_refused() {
    let case = Worm::default();
    let ball = cad_kernel::build::sphere([0.;3],[0.,1.,0.],1.).unwrap();
    assert!(strips::fitted_thread(&ball,&case.motion(),[0.,1.],0.5,1e-8).is_err());
    let tool = case.tool().unwrap();
    for spacing in [0.,-1.,f64::NAN,f64::INFINITY] {
        assert!(strips::fitted_thread(&tool,&case.motion(),[0.,1.],spacing,1e-8).is_err());
    }
}

/// Sweep the range with different permutations of the twelve levels
/// on each axis. In particular, a thin crest may be disconnected
/// from the rest of the solid on the first section grid.
fn across_dimensions(build: impl Fn(&Worm)->Brep) {
    let level = |j: usize| (j%12) as f64/11.;
    for i in 0..12 {
        let w = Worm {
            axial:[28.+4.*level(5*i),38.+4.*level(7*i+1)],
            taper:(1.+8.*level(i)).to_radians(),
            pressure:(14.+12.*level(5*i)).to_radians(),
            rise:0.9+0.6*level(7*i+3),
            depth:1.6+1.05*level(5*i+2),
            ratio:(if i%3 == 0 { -1. } else { 1. })/(18.+32.*level(7*i)),
            radius:5.5+1.5*level(i),
            offset:26.+8.*level(11*i+1),
        };
        let b = build(&w);
        let v = props::volume(&b);
        let (mean,error) = volume(&w,[0.,TAU],500_000,[8.,-12.,-18.],[55.,66.,36.]);
        eprintln!("sample {i}, volume {v}, direct estimate {mean} ± {error}");
        assert!((v-mean).abs() < 3.*error,"sample {i}");
    }
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, twelve complete turns")]
fn full_turns_across_thread_dimensions() {
    across_dimensions(|w| fitted(w,[0.,TAU],0.6));
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, twelve checked turns and independent sampling")]
fn automatic_selection_across_thread_dimensions() {
    across_dimensions(|w| {
        let tool = w.tool().unwrap();
        let b = cad_kernel::sweeps::closed(&tool,&w.motion(),[0.,TAU],0.01,0.6).unwrap();
        b.check(geom::tolerance(b.size())).unwrap();
        b
    });
}

#[test]
fn spiral_respects_the_validation_budget() {
    use cad_kernel::{Unbuilt,swept::closed::closed_within,util::meter::{Budget,Stage}};
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let budget = Budget::UNLIMITED.with(Stage::Judge,0);
    assert!(matches!(closed_within(&tool,&w.motion(),[0.,TAU],0.01,0.6,budget),
        Err(Unbuilt::Budget {stage: Stage::Judge,..})));
}

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, automatic full turn and independent sampling")]
fn the_graph_selects_a_checked_thread_sweep() {
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let solid = cad_kernel::sweeps::sweep(&tool,&w.motion(),[TAU,0.],0.6).unwrap();
    let b = solid.built().unwrap();
    assert!(b.faces().len() <= 50,"the reversed graph sweep used the grid fit");
    b.check(geom::tolerance(b.size())).unwrap();
    let (estimate,error) = volume(&w,[0.,TAU],1_000_000,[26.,5.,-13.],[26.,38.,26.]);
    assert!((props::volume(&b)-estimate).abs() <= error);
}

/// **A point on a wall folded back beside itself has its foot there** (#1121): on each candidate
/// sheet of the thread's roll, a point's foot is the point, within five millionths where two layers
/// all but meet. Sought from the four grid points nearest it, all on the other layer, the foot was
/// up to 4.3e-3 off over 0.4 rad and 5.5e-2 over a whole turn, its normal turned about.
fn feet_stand(turn: f64,n: usize) {
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let (sheets,_) = strips::candidate_sheets(&tool,&w.motion(),[0.,turn],geom::tolerance(tool.size())).unwrap();
    let mut read = 0;
    for (i,b) in sheets.iter().enumerate() {
        let s = &b.faces()[0].surface;
        let geom::Surface::Defined(_,d) = s else { continue };
        let Some(wall) = d.of::<cad_kernel::family::Sheet>() else { continue };
        let spans = &wall.stations.spans;
        let (v0,v1) = (spans[0][0],spans[spans.len()-1][1]);
        for k in 0..n*n {
            let uv = [((k%n) as f64+0.41)/n as f64,v0+(v1-v0)*((k/n) as f64+0.57)/n as f64];
            let p = s.point(uv);
            let foot = s.inverse(p);
            let off = cad_kernel::util::space::distance(s.point(foot),p);
            assert!(off <= 5e-6,"roll {turn}, sheet {i} at {uv:?}: its foot at {foot:?}, {off:e} off");
            read += 1;
        }
    }
    assert!(read >= 20*n*n,"{read}");
}

#[test]
fn a_point_on_a_folded_walls_layer_has_its_foot_there() { feet_stand(0.4,20); }

#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the candidate walls of a whole turn")]
fn a_point_on_a_folded_walls_layer_has_its_foot_there_over_a_turn() { feet_stand(TAU,60); }

/// **The thread is read right beside its folds** (#1121): over 0.8 rad, each face's way out at a
/// point of it is its own normal there, and a point five microns inside the solid is in it. By the
/// other layer's foot three or four of these normals were turned about, as the last foot found lay,
/// and the point was called out while the walls' boxes were as loose as they were.
#[test]
#[cfg_attr(not(feature="slow"),ignore="slow tier, the strip road over 0.8 rad")]
fn a_point_beside_a_threads_fold_is_read_on_its_own_layer() {
    const N: usize = 40;
    let w = Worm::default();
    let tool = w.tool().unwrap();
    let tol = geom::tolerance(tool.size());
    let b = strips::built(&tool,&w.motion(),[0.,0.8],0.01,tol).unwrap();
    let on = cad_kernel::Located::new(&b,tol);
    let p = [37.80305688239427,36.07660929684185,-2.772889049612448];
    assert!(held(&w,[0.,0.8],4000.,p));
    assert_eq!(on.solid_place(p),cad_kernel::Place::In);
    let (mut read,mut turned) = (0usize,Vec::new());
    for (fi,f) in b.faces().iter().enumerate() {
        let [[u0,v0],[u1,v1]] = on.parameter_box(fi);
        for k in 0..N*N {
            let uv = [u0+(u1-u0)*((k%N) as f64+0.41)/N as f64,v0+(v1-v0)*((k/N) as f64+0.57)/N as f64];
            if !on.holds_parameters(fi,uv) { continue }
            let (p,Some(n)) = (f.surface.point(uv),f.surface.normal(uv)) else { continue };
            let along: f64 = on.outward(fi,p).map_or(0.,|out| (0..3).map(|i| out[i]*n[i]).sum());
            read += 1;
            if (along < 0.) != f.reversed || along == 0. { turned.push((fi,p,along)) }
        }
    }
    assert!(read > 70_000 && turned.is_empty(),"{} of {read}: {:?}",turned.len(),&turned[..turned.len().min(6)]);
}
