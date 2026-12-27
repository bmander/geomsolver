//! A station's contact curve and the sheet of them (`brep::swept::trace`), on the torus rolled
//! about a skew axis through a post: the admitted small fixture, whose sections are circles a
//! test can sample exactly, so the tracer is checked without a kernel and in seconds.
use fixtures::{tools::{post,skew_post,torus},motions::{Observer,cradle_roll}};
use gcs_core::brep::swept::trace::{Band,Extent,Rows,Sample,Station,Tracer,TraceError,Withheld,STEP_TIME};
use gcs_core::solid::SweepContacts;
use std::f64::consts::{PI,TAU};

type V = [f64;3];

fn sweep() -> SweepContacts {
    let source = format!("{}{}construction removal := solid({{ p | some t in (-75deg, 75deg): p in tool at(under: spin, seen_from: observer) t }})\n{}",
        torus(2.),cradle_roll(0.25,Observer::Skew),skew_post(4.));
    let e = fixtures::read(&source);
    SweepContacts::read(&e.sketch,fixtures::solid(&e,"removal")).unwrap()
}

/// The post the removal cuts: radius 0.4 about the vertical line x = 4, z in [0.5, 2].
fn in_post(p: &V) -> bool { (p[0]-4.).hypot(p[1]) < 0.4 && p[2] > 0.5 && p[2] < 2. }

/// The torus's section by the meridian half-plane at `angle` about its own axis (the vertical
/// line x = 3): a circle of radius 0.5 about (3, 0, 2) plus 1 along the half-plane, walked from
/// its outermost point by arc length.
fn station(angle: f64) -> Station<'static> {
    let side = [angle.cos(),angle.sin(),0.];
    let centre = [3.+side[0],side[1],2.];
    Station {length:PI,window:[0.,PI],sample:Box::new(move |s: f64| {
        let phi = s/0.5;
        let normal: V = std::array::from_fn(|k| phi.cos()*side[k]+if k == 2 { phi.sin() } else { 0. });
        Ok(Sample {position:std::array::from_fn(|k| centre[k]+0.5*normal[k]),normal})
    }),starts:Vec::new()}
}

#[test]
fn a_traced_contact_curve_is_one_root_carried_out_of_the_blank() {
    let sweep = sweep();
    let inside = |points: &[V]| Ok(points.iter().map(in_post).collect());
    let tracer = Tracer {chart:sweep.chart().unwrap(),scale:1.,inside:&inside,unit:1.,debug:false};
    let (mut traced,mut missed) = (0,0);
    for k in 0..48 {
        let station = station(TAU*(k as f64+0.5)/48.);
        let t = match tracer.trace(&station,0.5,Extent::Blank) {
            Ok(t) => t,
            Err(TraceError::Missed) => { missed += 1; continue }
            Err(e) => panic!("station {k}: {e}"),
        };
        traced += 1;
        let curve = &t.curve;
        assert!(t.anchor < curve.len() && in_post(&curve[t.anchor].found.position),"the anchor is in the blank");
        assert!(!in_post(&curve[0].found.position) && !in_post(&curve.last().unwrap().found.position),
            "both ends leave the blank");
        for w in curve.windows(2) {
            assert!(w[1].tau > w[0].tau,"unfolded length increases along the curve");
            if w[0].found.branch == w[1].found.branch {
                assert!((w[1].found.time-w[0].found.time).abs() < STEP_TIME,"one root, no leap: {w:?}");
            }
        }
        // Every point is a root of its own sample's contact equation, as the tracer found it.
        for p in curve.iter().step_by(7) {
            let roots = tracer.contacts((station.sample)(p.s).unwrap(),tracer.wide()).unwrap();
            assert!(roots.iter().any(|f| f.branch == p.found.branch && (f.time-p.found.time).abs() < 1e-9
                && gcs_core::space::distance(f.position,p.found.position) < 1e-9),"{p:?} against {roots:?}");
        }
        // Resampled at its own lengths, the curve gives its own points back.
        let at: Vec<f64> = curve.iter().map(|p| p.tau).collect();
        for (p,f) in curve.iter().zip(tracer.along(&station,curve,&at).unwrap()) {
            assert!(gcs_core::space::distance(p.found.position,f.position) < 1e-6,"{p:?} against {f:?}");
        }
    }
    eprintln!("{traced} stations traced, {missed} miss the post");
    assert!(traced > 0 && missed > 0,"some stations reach the post and some do not");
}

#[test]
fn a_sheet_of_contact_curves_is_one_chart() {
    let sweep = sweep();
    let inside = |points: &[V]| Ok(points.iter().map(in_post).collect());
    let tracer = Tracer {chart:sweep.chart().unwrap(),scale:1.,inside:&inside,unit:1.,debug:false};
    // The band the stations reach, coarsely: those whose curve anchors in the post.
    let hits: Vec<f64> = (0..96).map(|k| TAU*(k as f64+0.5)/96.)
        .filter(|&a| tracer.trace(&station(a),0.5,Extent::Blank).is_ok()).collect();
    let band = Band {stations:[hits[0],*hits.last().unwrap()],radius:1.,limit:std::f64::consts::TAU};
    for placement in [Rows::Walk,Rows::Length] {
        let sheet = tracer.sheet(&|a| Ok(station(a)),band,0.5,(band.stations[1]-band.stations[0])*0.15,placement).unwrap();
        eprintln!("{placement:?} rows: sheet {}x{}, {} withheld",sheet.rows,sheet.columns,sheet.withheld.len());
        assert_eq!(sheet.points.len(),sheet.rows*sheet.columns);
        assert!(!sheet.withheld.is_empty());
        assert!(sheet.chart_fault(&inside).unwrap().is_none());
        // The margin too is one chart: no column's time leaps between rows, in the blank or out.
        for c in 0..sheet.columns { for r in 1..sheet.rows {
            assert!((sheet.times[r*sheet.columns+c]-sheet.times[(r-1)*sheet.columns+c]).abs() < STEP_TIME);
        } }
        assert_eq!(sheet.withheld.len() % (sheet.rows-1),0);
        // Length rows are even in space down every column.
        if placement == Rows::Length { for c in 0..sheet.columns {
            let steps: Vec<f64> = (1..sheet.rows).map(|r| distance(sheet.points[r*sheet.columns+c],sheet.points[(r-1)*sheet.columns+c])).collect();
            let (least,most) = steps.iter().fold((f64::INFINITY,0_f64),|(l,m),s| (l.min(*s),m.max(*s)));
            assert!(most < 1.5*least,"column {c}: steps {least} to {most}");
        } }
    }
}

fn distance(a: V,b: V) -> f64 { (0..3).map(|k| (a[k]-b[k]).powi(2)).sum::<f64>().sqrt() }

/// A sample with no direction has no contact time: a degenerate reading, which a scan passes
/// over, never a failure of the construction.
#[test]
fn a_sample_without_a_normal_is_degenerate() {
    let sweep = sweep();
    let inside = |points: &[V]| Ok(points.iter().map(in_post).collect());
    let tracer = Tracer {chart:sweep.chart().unwrap(),scale:1.,inside:&inside,unit:1.,debug:false};
    let e = tracer.contacts(Sample {position:[4.,0.,2.],normal:[0.;3]},tracer.wide()).unwrap_err();
    assert!(matches!(e,TraceError::Degenerate(_)),"{e:?}");
    assert_eq!(e.to_string(),"degenerate normal");
}

/// The torus rolled through the post, laid out once and read on its first grid and a refined one:
/// the sides' withheld contacts are where their sites say, a refined grid's new nodes are exactly
/// the contacts the coarser grid withheld there, and every node of the coarser grid is kept.
#[test]
fn a_refined_sheet_reads_its_new_nodes_where_the_coarse_one_withheld_them() {
    let sweep = sweep();
    let inside = |points: &[V]| Ok(points.iter().map(in_post).collect());
    let tracer = Tracer {chart:sweep.chart().unwrap(),scale:1.,inside:&inside,unit:1.,debug:false};
    let hits: Vec<f64> = (0..96).map(|k| TAU*(k as f64+0.5)/96.)
        .filter(|&a| tracer.trace(&station(a),0.5,Extent::Blank).is_ok()).collect();
    let band = Band {stations:[hits[0],*hits.last().unwrap()],radius:1.,limit:std::f64::consts::TAU};
    let at = |a: f64| Ok(station(a));
    let layout = tracer.layout(&at,band,0.5,(band.stations[1]-band.stations[0])*0.15,Rows::Walk).unwrap();
    let centres = layout.sheet(&layout.grid,Withheld::Centres).unwrap();
    let coarse = layout.sheet(&layout.grid,Withheld::Sides).unwrap();
    let (rows,columns) = (coarse.rows,coarse.columns);
    // The centres are the centres-only sheet's, in its order.
    let at_centres: Vec<V> = coarse.sites.iter().zip(&coarse.withheld).filter(|(s,_)| s[0]%2 == 1 && s[1]%2 == 1).map(|(_,p)| *p).collect();
    assert_eq!(at_centres,centres.withheld);
    assert!(centres.sites.iter().all(|s| s[0]%2 == 1 && s[1]%2 == 1));
    assert_eq!(coarse.points,centres.points);
    let count = |odd_row: bool,odd_column: bool| coarse.sites.iter().filter(|s| (s[0]%2 == 1) == odd_row && (s[1]%2 == 1) == odd_column).count();
    assert_eq!(count(true,false),(rows-1)*columns);
    assert!(count(false,true) > 0 && count(false,true) % rows == 0 && count(true,true) % (rows-1) == 0);
    // A node station's side contact lies on its column between the nodes it is withheld between.
    for (site,p) in coarse.sites.iter().zip(&coarse.withheld).filter(|(s,_)| s[0]%2 == 1 && s[1]%2 == 0) {
        let (r,c) = (site[0]/2,site[1]/2);
        let (a,b) = (coarse.points[r*columns+c],coarse.points[(r+1)*columns+c]);
        assert!(distance(*p,a) <= distance(a,b)+1e-9 && distance(*p,b) <= distance(a,b)+1e-9);
        assert!(coarse.spacing(*site) <= distance(a,b)+1e-12);
    }
    // Refine one row interval and one column interval.
    let (r,c) = (rows/2,columns/2);
    let mut marks = (vec![false;rows-1],vec![false;columns-1]);
    marks.0[r] = true; marks.1[c] = true;
    let grid = layout.grid.refined(&marks.0,&marks.1);
    let fine = layout.sheet(&grid,Withheld::Sides).unwrap();
    assert_eq!((fine.rows,fine.columns),(rows+1,columns+1));
    let withheld_at = |site: [usize;2]| coarse.sites.iter().position(|s| *s == site).map(|i| coarse.withheld[i]);
    // The new row: the coarse sheet's side contacts down every column (and its centres between).
    for k in 0..=columns {
        let new = fine.points[(r+1)*fine.columns+if k <= c { k } else { k+1 }];
        if let Some(p) = withheld_at([2*r+1,2*k]) { assert_eq!(p,new); }
    }
    // The new column: the coarse sheet's mid station, at the rows its side contacts were at.
    for k in 0..rows {
        let new = fine.points[(if k <= r { k } else { k+1 })*fine.columns+c+1];
        if let Some(p) = withheld_at([2*k,2*c+1]) { assert_eq!(p,new); }
    }
    // Every coarse node is still a node.
    for i in 0..rows { for j in 0..columns {
        let (fi,fj) = (if i <= r { i } else { i+1 },if j <= c { j } else { j+1 });
        assert_eq!(coarse.points[i*columns+j],fine.points[fi*fine.columns+fj]);
    } }
    assert!(fine.chart_fault(&inside).unwrap().is_none());
}

/// How far a point stands from everything the ring of `torus(2.)` passes through, rolled over ±75
/// degrees about the skew axes at `ratio` (`cradle_roll`), negative within it: by the ring carried back
/// over the roll in closed form, apart from every construction.
fn clear_of_the_ring(ratio: f64) -> impl Fn(&V) -> f64+Sync {
    let poses: Vec<[f64;4]> = (0..=1000).map(|k| {
        let t = (-75.+150.*k as f64/1000.).to_radians();
        [t.cos(),t.sin(),(-ratio*t).cos(),(-ratio*t).sin()]
    }).collect();
    move |p| poses.iter().map(|&[c,s,ca,sa]| {
        let (y,z) = (p[1]-0.5,p[2]-0.5);
        let (y,z) = (y*c-z*s+0.5,y*s+z*c+0.5);
        let (x,y) = ((p[0]-2.)*ca-y*sa+2.,(p[0]-2.)*sa+y*ca);
        ((x-3.).hypot(y)-1.).hypot(z-2.)-0.5
    }).fold(f64::INFINITY,f64::min)
}

/// What the rolled ring leaves of a post about x = `x` (`clear_of_the_ring`): points of it, each of an
/// equal share, and how many it was read at.
fn left(x: f64,r: f64,[lo,top]: [f64;2],ratio: f64) -> (Vec<V>,usize) {
    let clear = clear_of_the_ring(ratio);
    // (cells of one volume each: even in the radius squared, the angle and the height)
    let (n,m,l) = (16,24,(60.*(top-lo)) as usize);
    let at = |i: usize,of: usize| (i as f64+0.5)/of as f64;
    let kept = (0..n*m*l).map(|k| {
        let (r,w) = (r*at(k%n,n).sqrt(),TAU*at(k/n%m,m));
        [x+r*w.cos(),r*w.sin(),lo+(top-lo)*at(k/n/m,l)]
    }).filter(|p| clear(p) >= 0.).collect();
    (kept,n*m*l)
}

/// The volume the post is exported at once the rolled ring is cut from it, or why it is refused.
fn cut(x: f64,r: f64,span: [f64;2],ratio: f64) -> Result<f64,String> { cut_to(x,r,span,ratio,None) }

/// `cut` held to `tolerance` of its surfaces, none the gross bars.
fn cut_to(x: f64,r: f64,span: [f64;2],ratio: f64,tolerance: Option<gcs_core::solid::export::Tolerance>) -> Result<f64,String> {
    made(x,r,span,ratio,tolerance).map(|b| gcs_core::brep::props::volume(&b))
}

/// The solid `cut_to` is the volume of.
fn made(x: f64,r: f64,[lo,top]: [f64;2],ratio: f64,tolerance: Option<gcs_core::solid::export::Tolerance>)
    -> Result<gcs_core::brep::topo::Brep,String> {
    let source = format!("{}{}construction removal := solid({{ p | some t in (-75deg, 75deg): p in tool at(under: spin, seen_from: observer) t }})\n{}",
        torus(2.),cradle_roll(ratio,Observer::Skew),post(x,r,lo,top));
    let e = fixtures::read(&source);
    let say = gcs_core::brep::sweep::Say {stage:&|_| {},mark:&|_| {}};
    gcs_core::brep::export::exact(&e.sketch,fixtures::solid(&e,"part"),None,tolerance,&say)
        .map(|x| x.solid).map_err(|r| r.message)
}

/// Where a post's solid is not what the ring leaves of it, at points crowded to its wall and its ends,
/// where slivers stand; none where it is.
fn unlike_the_ring(solid: gcs_core::brep::topo::Brep,x: f64,r: f64,span: [f64;2],ratio: f64) -> Option<String> {
    use gcs_core::brep::query::{Located,Place};
    let (at,clear) = (Located::owned(solid,1e-7),clear_of_the_ring(ratio));
    let (n,m,l) = (8usize,64usize,60usize);
    let mid = |i: usize,of: usize| (i as f64+0.5)/of as f64;
    let off: Vec<V> = (0..n*m*l).map(|k| {
        let (q,w,u) = (r*(1.-mid(k%n,n).powi(3)),TAU*mid(k/n%m,m),2.*mid(k/n/m,l)-1.);
        [x+q*w.cos(),q*w.sin(),span[0]+(span[1]-span[0])*(0.5+0.5*u.signum()*(1.-(1.-u.abs()).powi(2)))]
    }).filter(|p| { let d = clear(p); d.abs() > 1e-4 && (at.solid_place(*p) == Place::In) != (d > 0.) }).collect();
    (!off.is_empty()).then(|| format!("x {x}: {} points on the wrong side, {:?} the first",off.len(),off[0]))
}

/// Whether a post past a second patch is refused for that patch: no sheet is laid over it, its sheet
/// ends in the blank, or what it parts is smaller than a split may leave.
fn for_its_patch(why: &str) -> bool {
    ["two patches","sheet of the sweep's several patches ends in the blank","the split left a cell of"].iter().any(|w| why.contains(w))
}

/// **An envelope passing the blank twice is cut by a sheet over each patch** (#699). The torus rolled
/// past a post of radius 0.15 about x = 4.3 cuts it through; where the post runs on past 2.5 it leaves a
/// second piece above the cut, under the contacts of a patch a third of a turn round the tube from the
/// groove's. The sheet laid over the groove alone parts nothing there, and the body was exported
/// without that piece, then refused. Each of these is two pieces, point by point what the ring leaves,
/// in a file held to 10 µm.
#[test]
fn a_second_patch_of_contacts_has_a_sheet_of_its_own() {
    use gcs_core::brep::props;
    let file = Some(gcs_core::solid::export::Tolerance::FABRICATION);
    let posts = [(4.3,0.15,[0.5,2.9],0.25),(4.3,0.15,[0.5,3.5],0.25),(4.19,0.18,[0.5,3.5],0.11),(4.12,0.25,[0.5,3.2],0.19),
        (4.2,0.2,[0.5,2.6],0.05),(4.15,0.15,[0.5,2.6],0.125)];
    let wrong: Vec<String> = gcs_core::par::map(&posts,|&(x,r,span,ratio)| {
        let solid = match made(x,r,span,ratio,file) { Ok(b) => b,Err(why) => return Some(format!("x {x}: {why}")) };
        solid.check(1e-6).unwrap();
        let (kept,of) = left(x,r,span,ratio);
        let (built,held) = (props::volume(&solid),PI*r*r*(span[1]-span[0])*kept.len() as f64/of as f64);
        if (built-held).abs() >= 5e-3*held { return Some(format!("x {x}: {built} against {held}")) }
        let pieces = solid.connected_shells().len();
        if pieces != 2 { return Some(format!("x {x}: {pieces} pieces")) }
        unlike_the_ring(solid,x,r,span,ratio)
    }).into_iter().flatten().collect();
    assert!(wrong.is_empty(),"{wrong:#?}");
}

/// **A second patch is never left out** (#699): built with its piece or refused for it. The post ending
/// at 2 holds the groove's contacts only, and is cut to what the sweep leaves of it.
///
/// Two more second patches, thin strips across which a contact's time runs through the whole roll: the
/// grid's cells there are in contact within the roll at no corner, and the posts were exported 7% and
/// 1.5% short, held to any tolerance.
#[test]
fn a_second_patch_of_contacts_is_never_left_out() {
    for (x,r,span,ratio,second) in [(4.3,0.15,[0.5,2.],0.25,false),(4.3,0.15,[0.5,2.5],0.25,true),
        (4.19,0.18,[0.5,2.65],0.11,true),(4.12,0.25,[0.5,2.55],0.19,true)] {
        let (kept,of) = left(x,r,span,ratio);
        assert_eq!(kept.iter().any(|p| p[2] > 2.2),second,"what is left above the cut");
        match cut(x,r,span,ratio) {
            Ok(built) => {
                let held = PI*r*r*(span[1]-span[0])*kept.len() as f64/of as f64;
                assert!((built-held).abs() < 5e-3*held,"{built} against {held}");
            }
            Err(why) => assert!(second && for_its_patch(&why),"{why}"),
        }
    }
}

/// **A second patch is found however fast its contacts run through the roll** (#699 E). Each of these
/// posts ends a little past where the envelope comes back, `past` higher than the last height the ring
/// sweeps whole. A place of the ring there is in contact at a time that runs through the whole roll
/// within a hair of it, and its neighbours on the grid at no time near the blank: read a place at a
/// time, the patch was found at none, and the posts were exported without the piece above it, in files
/// held to 10 µm, the first four with one 0.07 deep. Each is built as the ring leaves it, or refused for
/// the patch. The same posts ending under the patch are cut to the closed form.
#[test]
fn a_patch_whose_contacts_run_through_the_roll_is_found() {
    let file = Some(gcs_core::solid::export::Tolerance::FABRICATION);
    let posts = [(4.1423,0.1417,0.5316,0.0563,2.5227),(4.0938,0.2008,0.5967,0.0714,2.507),
        (4.0859,0.2148,0.4161,0.0696,2.4998),(4.1657,0.1319,0.8704,0.0565,2.5073),(4.1816,0.1313,0.986,0.1257,2.4802)];
    let wrong: Vec<String> = gcs_core::par::map(&posts,|&(x,r,lo,ratio,from)| {
        let mut wrong = Vec::new();
        for past in [0.004,0.02,0.1] {
            let span = [lo,from+past];
            match made(x,r,span,ratio,file) {
                Ok(solid) => wrong.extend(unlike_the_ring(solid,x,r,span,ratio).map(|w| format!("{past} past: {w}"))),
                Err(why) if !for_its_patch(&why) => wrong.push(format!("x {x}, {past} past: {why}")),
                Err(_) => {}
            }
        }
        assert!(!left(x,r,[from+0.05,from+0.1],ratio).0.is_empty(),"x {x}: nothing is left above the patch");
        let span = [lo,from-0.01];
        let (kept,of) = left(x,r,span,ratio);
        let held = PI*r*r*(span[1]-span[0])*kept.len() as f64/of as f64;
        match cut_to(x,r,span,ratio,file) {
            Ok(built) if (built-held).abs() < 5e-3*held => {}
            other => wrong.push(format!("x {x}, under the patch: {other:?} against {held}")),
        }
        wrong
    }).into_iter().flatten().collect();
    assert!(wrong.is_empty(),"{wrong:#?}");
}

/// **A plain post is not exported short** (#699 E): a wire ring rolled past two posts a person would
/// draw, 0.3 across at 4.15 and 0.4 across at 4.2, from 0.5 up to 2.6. What stands above a second
/// patch there is 1.2% of the first and 4.5% of the second, 0.06 and 0.14 deep, and was left out of a
/// file held to 10 µm that passed every check of it (the first by 0.43.0, both by 0.42.2). Refused, or
/// built to what the ring leaves of it in closed form.
#[test]
fn a_plain_post_past_a_second_patch_is_not_exported_short() {
    let file = Some(gcs_core::solid::export::Tolerance::FABRICATION);
    for (x,r) in [(4.15,0.15),(4.2,0.2)] {
        let span = [0.5,2.6];
        let (kept,of) = left(x,r,span,0.05);
        let held = PI*r*r*(span[1]-span[0])*kept.len() as f64/of as f64;
        match cut_to(x,r,span,0.05,file) {
            Ok(built) => assert!((built-held).abs() < 5e-3*held,"x {x}: exported at {built} against {held}"),
            Err(why) => assert!(for_its_patch(&why),"x {x}: {why}"),
        }
    }
}

/// **A second patch is found in a cell the first crosses too** (#699 E): slivers of each of these posts
/// stand past contacts that share a cell of the grid with the first patch's, or lie beside it. A cell
/// with a contact in it is therefore halved like any other, only less far, and the grid's places are
/// asked for their own contacts too: without the one, the first six posts were built short, and without
/// the other the last was, by 20 µm. In four of them those contacts are the first patch's own, run on
/// past an edge of the sheet that dips into the blank: laid wider (`trace::WIDER`) the sheet holds them,
/// and the post is what the ring leaves of it, at points crowded to its wall and its ends, where the
/// slivers stand.
#[test]
fn a_patch_sharing_a_cell_with_the_first_is_refused_or_held() {
    let file = Some(gcs_core::solid::export::Tolerance::FABRICATION);
    let posts = [(4.322304,0.209696,[0.347963,2.125795],0.122789,false),(4.660664,0.380199,[0.584606,1.797729],0.06828,false),
        (4.596595,0.337107,[0.229486,1.984586],0.345828,true),(4.398337,0.318137,[0.900206,1.637740],0.132808,true),
        (4.343417,0.354673,[0.318663,1.630465],0.124815,true),(4.614833,0.196712,[0.37210,2.132314],0.199845,true),
        (4.1642,0.3015,[0.9820,2.2775],0.3573,false)];
    let wrong: Vec<String> = gcs_core::par::map(&posts,|&(x,r,span,ratio,one)| {
        let solid = match made(x,r,span,ratio,file) {
            Err(why) if !one && for_its_patch(&why) => return None,
            Ok(b) => b,
            Err(why) => return Some(format!("x {x}: {why}")),
        };
        unlike_the_ring(solid,x,r,span,ratio)
    }).into_iter().flatten().collect();
    assert!(wrong.is_empty(),"{wrong:#?}");
}

/// How the first `count` posts of a fixed random family under the rolled ring come out: built and right,
/// refused, and built wrong, each of these said. Right is within 0.4% of the post's own volume of what
/// the ring leaves of it (`left`).
fn family(count: usize) -> (usize,usize,Vec<String>) {
    let mut draw = gcs_core::rng::Rng::new(699);
    let posts: Vec<_> = (0..count).map(|_| {
        let r = draw.uniform(0.03,0.3);
        let x = draw.uniform(3.7,4.6);
        (x,r,[draw.uniform(0.2,1.2),draw.uniform(1.8,2.7)],draw.uniform(0.1,0.45))
    }).collect();
    let outcomes = gcs_core::par::map(&posts,|&(x,r,span,ratio)| cut(x,r,span,ratio).ok().map(|built| {
        let (whole,(kept,of)) = (PI*r*r*(span[1]-span[0]),left(x,r,span,ratio));
        let held = whole*kept.len() as f64/of as f64;
        ((built-held).abs() >= 4e-3*whole).then(|| format!("x {x} r {r} z {span:?} ratio {ratio}: {built} against {held}"))
    }));
    let refused = outcomes.iter().filter(|o| o.is_none()).count();
    let wrong: Vec<String> = outcomes.into_iter().flatten().flatten().collect();
    (count-refused-wrong.len(),refused,wrong)
}

/// **Every post the ring is cut from is cut to what the ring leaves of it, or refused** (#699): a fixed
/// random family of them, each held to the closed form.
#[test]
fn a_family_of_posts_is_cut_right_or_refused() {
    let (built,refused,wrong) = family(60);
    eprintln!("{built} built, {refused} refused");
    assert!(wrong.is_empty(),"{wrong:#?}");
    assert!(built >= 25,"{built} built");
}

/// The same of a family seven times as large, 15 of which were built wrong where no contact beside the
/// sheet was looked for, and 3 where the corners' contacts were not followed past the roll.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute: 420 posts cut and read in closed form")]
fn a_large_family_of_posts_is_cut_right_or_refused() {
    let (built,refused,wrong) = family(420);
    eprintln!("{built} built, {refused} refused, {} wrong: {wrong:#?}",wrong.len());
    assert!(wrong.is_empty(),"{wrong:#?}");
}

/// Whether the post is cut to what the ring leaves of it.
fn is_cut(x: f64,r: f64,span: [f64;2]) {
    let (kept,of) = left(x,r,span,0.25);
    let held = PI*r*r*(span[1]-span[0])*kept.len() as f64/of as f64;
    let built = cut(x,r,span,0.25).unwrap();
    assert!((built-held).abs() < 5e-3*held,"{built} against {held}");
}

/// **A band of contacts across the start of the cutter's section is one band** (#699). The ring's
/// section is one face, and this post is reached at both ends of its walk: counted by the faces
/// missed, the walk was the whole section less a sliver, and no station's curve ran so far.
#[test]
fn a_band_across_the_sections_start_is_walked_the_short_way() { is_cut(4.38,0.1,[0.5,1.95]) }

/// **A post thinner than the grid's step is still reached** (#699): it stood between the stations' and
/// places' contacts, and the ring was said not to reach it.
#[test]
fn a_post_between_the_grids_contacts_is_reached() { is_cut(4.35,0.06,[0.5,1.8]) }

/// **A patch that leaves the sheet tangent is another patch** (#699): 4 µm off the groove's sheet and
/// turned 8 degrees from it, where that sheet is within 0.02 µm of its own contacts. By the gross
/// fit's bar, half this post across, it was on it, and the post was built half a percent short.
#[test]
fn a_patch_leaving_the_sheet_tangent_is_refused() {
    let why = cut(4.4,0.1,[0.5,2.2],0.25).unwrap_err();
    assert!(why.contains("two patches"),"{why}");
}

/// **A sheet that touches the blank between two passes through it is refused** (#699 E). The post's side
/// stands where the ring reaches farthest, x = 4.5: the sheet cuts it below, touches it there at one
/// point and cuts it again above. The split followed the first pass alone, the piece above went with
/// what is removed, and the post was built 3.5% short. The contacts above the touch are found apart from
/// the sheet; what a split leaves its sheet in is refused all the same, whatever found nothing before it
/// (the kernel's `brep::a_sheet_left_inside_a_cell_of_its_split_is_refused`).
#[test]
fn a_sheet_touching_the_blank_between_two_passes_is_refused() {
    let why = cut(4.39,0.11,[0.5,2.35],0.25).unwrap_err();
    assert!(why.contains("two patches"),"{why}");
}

/// Posts of radius 0.1 about x = `x`, up to `top`, rolled past by the ring with a hole of radius `q` bored
/// through its tube along its axis at x = `at`: each cut, and point by point what the holed ring leaves at
/// 1501 poses of its roll.
fn past_a_hole(posts: &[[f64;5]]) {
    use gcs_core::brep::{export,props,query::{Located,Place}};
    let (r,lo) = (0.1,0.5);
    for &[at,q,x,ratio,top] in posts {
        let ring = torus(2.).replace("construction tool :=","construction whole :=");
        let corners = [(at,1.),(at+q,1.),(at+q,3.),(at,3.)];
        let mut bar = "in std.front {\n".to_string();
        for (k,(x,z)) in corners.iter().enumerate() { bar += &format!("private b{k} := point\nfix(({x}, {z})) b{k}\n"); }
        for k in 0..4 { bar += &format!("private f{k} := line(b{k}, b{})\n",(k+1)%4); }
        bar += "}\nconstruction bar := solid(std.solids.Revolution(face(f0, f1, f2, f3), about: f3))\n\
            use std.solids (cut)\nconstruction tool := solid(whole)\nbar cut tool\n";
        let source = format!("{ring}{bar}{}construction removal := solid({{ p | some t in (-75deg, 75deg): p in tool at(under: spin, seen_from: observer) t }})\n{}",
            cradle_roll(ratio,Observer::Skew),post(x,r,lo,top).replace("use std.solids (cut)\n",""));
        let e = fixtures::read(&source);
        let clock = std::time::Instant::now();
        let say = gcs_core::brep::sweep::Say {stage:&|_| {},mark:&|_| {}};
        let solid = export::exact(&e.sketch,fixtures::solid(&e,"part"),None,Some(gcs_core::solid::export::Tolerance::FABRICATION),&say)
            .unwrap_or_else(|w| panic!("{at} {q} {x} {ratio}: {w}")).solid;
        // how far a point is out of the holed ring where it comes nearest, negative within it
        let clear = |p: &V| (0..=1500).map(|k| {
            let t = (-75.+0.1*k as f64).to_radians();
            let ((s,c),(sa,ca)) = (t.sin_cos(),(-ratio*t).sin_cos());
            let (y,z) = (p[1]-0.5,p[2]-0.5);
            let (y,z) = (y*c-z*s+0.5,y*s+z*c+0.5);
            let (x,y) = ((p[0]-2.)*ca-y*sa+2.,(p[0]-2.)*sa+y*ca);
            (((x-3.).hypot(y)-1.).hypot(z-2.)-0.5).max(q-(x-at).hypot(y))
        }).fold(f64::INFINITY,f64::min);
        let located = Located::new(&solid,1e-7);
        let (n,m,l) = (6,12,60);
        let mid = |i: usize,of: usize| (i as f64+0.5)/of as f64;
        let mut kept = 0;
        for k in 0..n*m*l {
            let (s,w) = (r*mid(k%n,n).sqrt(),TAU*mid(k/n%m,m));
            let p = [x+s*w.cos(),s*w.sin(),lo+(top-lo)*mid(k/n/m,l)];
            let d = clear(&p);
            if d >= 0. { kept += 1 }
            if d.abs() > 1e-3 { assert_eq!(located.solid_place(p) == Place::In,d > 0.,"{at} {q} {x} {ratio}: {p:?}, {d} from the ring"); }
        }
        let (built,held) = (props::volume(&solid),PI*r*r*(top-lo)*kept as f64/(n*m*l) as f64);
        assert!((built-held).abs() < 0.01*held,"{at} {q} {x} {ratio}: {built} built, {held} held");
    }
}

/// **A contact the cutter buries bounds nothing** (#699). The hole's wall and rim have contacts in the
/// post off the groove's sheet, thousands of them, each within what the ring cuts at other instants
/// (`Cutter::buried`). Taken for a patch of their own they had the cut refused.
#[test]
fn contacts_of_a_hole_the_ring_sweeps_over_are_buried() { past_a_hole(&[[4.2,0.15,4.3,0.25,1.75]]) }

/// The same up to 2.1, the hole at the tube's middle and to either side of it; and a hole beside the band
/// the groove is cut from, which a step out of the blank runs into (`Tracer::columns`).
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: the contacts of a hole's wall through a post")]
fn contacts_of_every_hole_the_ring_sweeps_over_are_buried() {
    past_a_hole(&[[4.2,0.15,4.3,0.25,2.1],[4.4,0.1,4.3,0.25,2.1],[4.,0.3,4.,0.25,2.1],[4.,0.3,4.,0.05,2.1]])
}

/// An arch 2 `r` through about x = `x`: two legs from `y0` to `y1` either way along y, up from 0.5 to
/// 1.9, and the bridge over them from `under`.
fn arch(x: f64,r: f64,[y0,y1]: [f64;2],under: f64) -> String {
    let at = [(-y1,0.5),(-y0,0.5),(-y0,under),(y0,under),(y0,0.5),(y1,0.5),(y1,1.9),(-y1,1.9)];
    let mut s = "use std.solids (cut)\nin std.side {\n".to_string();
    for (k,(y,z)) in at.iter().enumerate() { s += &format!("  private c{k} := point\n  fix(({y}, {z})) c{k}\n"); }
    for k in 0..8 { s += &format!("  private e{k} := line(c{k}, c{})\n",(k+1)%8); }
    s + &format!("}}\npart := solid(std.solids.Prism(face(e0, e1, e2, e3, e4, e5, e6, e7), from: {}mm, to: {}mm))\nremoval cut part\n",x-r,x+r)
}

/// **A sweep that parts its blank leaves both pieces** (#699): an arch whose bridge the rolled ring
/// takes is its two legs, one solid of two lumps in the B-rep, the STEP file and the STL, its volume
/// theirs together, against the ring's own distance.
#[test]
fn a_sweep_that_parts_its_blank_leaves_every_piece() {
    use gcs_core::brep::{export,props,query::{Located,Place}};
    for (x,r,legs,under,ratio) in [(4.,0.15,[0.3,0.5],1.75,0.25),(4.,0.1,[0.2,0.4],1.7,0.1),(4.,0.15,[0.2,0.4],1.4,0.25)] {
        let source = format!("{}{}construction removal := solid({{ p | some t in (-75deg, 75deg): p in tool at(under: spin, seen_from: observer) t }})\n{}",
            torus(2.),cradle_roll(ratio,Observer::Skew),arch(x,r,legs,under));
        let e = fixtures::read(&source);
        let (part,tol) = (fixtures::solid(&e,"part"),Some(gcs_core::solid::export::Tolerance::FABRICATION));
        let say = gcs_core::brep::sweep::Say {stage:&|_| {},mark:&|_| {}};
        let exact = export::exact(&e.sketch,part,None,tol,&say).unwrap_or_else(|w| panic!("{x} {r} {legs:?}: {w}"));
        exact.solid.check(1e-6).unwrap();
        let step = export::step(&exact,"part",tol,&say).unwrap();
        assert_eq!(step.matches("MANIFOLD_SOLID_BREP").count(),2);
        export::stl(&e.sketch,part,&exact,tol,&say).unwrap();
        let (clear,at) = (clear_of_the_ring(ratio),Located::new(&exact.solid,1e-7));
        let (n,m,l) = (8,100,140);
        let mid = |i: usize,of: usize| (i as f64+0.5)/of as f64;
        let (mut kept,mut of) = (0,0);
        for k in 0..n*m*l {
            let p = [x-r+2.*r*mid(k%n,n),legs[1]*(2.*mid(k/n%m,m)-1.),0.5+1.4*mid(k/n/m,l)];
            if p[1].abs() < legs[0] && p[2] < under { continue }
            of += 1;
            let d = clear(&p);
            if d >= 0. { kept += 1 }
            // (as the poses carry the ring, a part in a million of a millimetre short of the roll)
            if d.abs() > 1e-3 { assert_eq!(at.solid_place(p) == Place::In,d > 0.,"{p:?}, {d} from the ring"); }
        }
        let blank = 2.*r*(2.*(legs[1]-legs[0])*1.4+2.*legs[0]*(1.9-under));
        let (built,held) = (props::volume(&exact.solid),blank*kept as f64/of as f64);
        assert!((built-held).abs() < 0.01*held,"{built} built, {held} held");
    }
}

/// **Cells are one body's lumps only where they are proved apart**: two blocks a micron from each
/// other are, and two on one face, on one edge or at one corner are refused.
#[test]
fn cells_that_meet_are_not_taken_for_lumps() {
    use gcs_core::brep::{build::block,props,sweep::sector::lumps};
    let two = |by: V| lumps(vec![block([0.;3],[1.;3]).unwrap(),block(by,by.map(|x| x+1.)).unwrap()]);
    for by in [[1.001,0.,0.],[1.000001,1.000001,0.],[0.,-3.,0.]] {
        let b = two(by).unwrap();
        assert_eq!(b.faces().len(),12);
        assert!((props::volume(&b)-2.).abs() < 1e-12);
    }
    for by in [[1.,0.,0.],[1.,1.,0.],[1.,1.,1.],[1.,0.5,0.5]] {
        assert!(two(by).unwrap_err().contains("does not unite them"),"{by:?}");
    }
}
