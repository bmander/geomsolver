//! A rolled round whose contact lies on a spline wall, united with a solid cut by that wall
//! (#1154 item 5a): the wall is one surface however the other operand writes it.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::geom::{tolerance,BSpline};
use cad_kernel::nurbs::Net;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::sync::Arc;

/// The wall's curve: a cubic of two spans that swings either side of its chord.
fn wall() -> BSpline {
    BSpline::new(3,vec![0.,0.,0.,0.,0.5,1.,1.,1.,1.],
        vec![[0.,0.,0.],[5.,1.5,0.],[10.,-1.,0.],[15.,1.,0.],[20.,0.,0.]]).unwrap()
}

fn named(mut s: Brep) -> Brep { s.rename_faces(|i,n| *n = format!("face {i}").into()); s }

fn upright(loop_: Vec<ProfileEdge>,hi: f64) -> Brep {
    named(prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![loop_],names:vec![]},0.,hi).unwrap())
}

/// The rail: the band between the wall and its copy 3 above it, 5 high, its rim on the wall rounded 1.
fn rail() -> Brep {
    let a = wall();
    let b = BSpline::new(3,a.knots.clone(),a.poles.iter().rev().map(|p| [p[0],p[1]+3.,0.]).collect()).unwrap();
    let rail = upright(vec![ProfileEdge::Spline(Arc::new(a)),ProfileEdge::Line {a:[20.,0.,0.],b:[20.,3.,0.]},
        ProfileEdge::Spline(Arc::new(b)),ProfileEdge::Line {a:[0.,3.,0.],b:[0.,0.,0.]}],5.);
    let p = wall().point(0.37);
    let round = cad_kernel::fillet::roll(&rail,[p[0],p[1],5.],1.,tolerance(rail.size())).unwrap();
    combined(&rail,&round.piece,Op::Cut,0.).unwrap()
}

/// The hull under the wall, 4.5 high, so the round's contact at 4 lies on its face: drawn on the
/// wall's curve as it is, or with a knot put in at 0.3.
fn hull(knot: bool) -> Brep {
    let a = if knot { wall().with_knot(0.3) } else { wall() };
    upright(vec![ProfileEdge::Spline(Arc::new(a)),ProfileEdge::Line {a:[20.,0.,0.],b:[20.,-8.,0.]},
        ProfileEdge::Line {a:[20.,-8.,0.],b:[0.,-8.,0.]},ProfileEdge::Line {a:[0.,-8.,0.],b:[0.,0.,0.]}],4.5)
}

/// The hull cut from a block by a sheet: the wall's curve run on 5 past its ends, swept straight
/// up as a net of one span.
fn hull_by_sheet() -> Brep {
    let a = wall().run_on(5.);
    let net = Net::of(3,1,a.knots.clone(),vec![0.,0.,1.,1.],
        a.poles.iter().map(|p| vec![[p[0],p[1],-1.],[p[0],p[1],6.]]).collect(),None);
    let block = cad_kernel::block([-2.,-8.,0.],[22.,6.,4.5]).unwrap();
    let cells = cad_kernel::split(&block,&cad_kernel::sheet(net).unwrap(),tolerance(block.size())).unwrap();
    named(cells.into_iter().find(|c| c.bounds().0[1] < -7.).unwrap())
}

#[test]
fn a_round_on_a_spline_wall_unites_with_a_solid_cut_by_that_wall() {
    let rail = rail();
    // the rail is the band less the round's (1 − π/4) section along the rim
    let band = 60.*5.;
    let taken = band-volume(&rail);
    assert!(taken > (1.-std::f64::consts::FRAC_PI_4)*20. && taken < (1.-std::f64::consts::FRAC_PI_4)*21.,
        "the round takes {taken}");
    for (what,hull) in [("the wall's extrusion",hull(false)),("its curve with a knot put in",hull(true)),
        ("a sheet swept up the wall",hull_by_sheet())] {
        let u = combined(&rail,&hull,Op::Union,0.).unwrap_or_else(|e| panic!("{what}: {e}"));
        let (got,want) = (volume(&u),volume(&rail)+volume(&hull));
        assert!((got-want).abs() <= 1e-9*want,"{what}: the union's volume {got}, the two's {want}");
    }
}

/// The wall's curve moved `by` across it, swept up from `lo` to `hi` as a net of one span, its knots
/// `off` further on than they are.
fn swept(by: f64,off: f64,lo: f64,hi: f64) -> Net {
    let a = wall().run_on(5.);
    Net::of(3,1,a.knots.iter().map(|k| k+off).collect::<Vec<_>>(),vec![0.,0.,1.,1.],
        a.poles.iter().map(|p| vec![[p[0],p[1]+by,lo],[p[0],p[1]+by,hi]]).collect(),None)
}

/// The part of a block below the wall or above it, each cut by a sheet of its own length.
fn side(above: bool,by: f64,off: f64,[lo,hi]: [f64;2]) -> Brep {
    let block = cad_kernel::block([0.,-8.,lo],[20.,8.,hi]).unwrap();
    let cells = cad_kernel::split(&block,&cad_kernel::sheet(swept(by,off,lo-1.,hi+1.)).unwrap(),tolerance(block.size())).unwrap();
    named(cells.into_iter().find(|c| if above { c.bounds().1[1] > 7. } else { c.bounds().0[1] < -7. }).unwrap())
}

/// **Two lengths of one swept wall are one wall** (#1936), a spline's flank on its shaft and in the
/// shorter hub: the two parts share nothing, and unite to their volumes, however they stand and
/// where a rounding parts the knots of the two, as it does of one profile solved twice.
#[test]
fn a_wall_swept_to_two_lengths_is_one_wall() {
    use cad_kernel::geom::Rigid;
    let (s,c) = 0.7f64.sin_cos();
    let leant = Rigid {r:[[c,-s*s,s*c],[s,c*s,-c*c],[0.,c,s]],t:[3.,-7.,11.]};
    for (m,off) in [(Rigid::identity(),0.),(leant,0.),(leant,3e-15)] {
        let (shaft,hub) = (side(false,0.,0.,[-12.,12.]).moved(&m),side(true,0.,off,[-6.,5.]).moved(&m));
        let shared = combined(&shaft,&hub,Op::Common,0.).unwrap();
        assert!(shared.faces().is_empty(),"{}",volume(&shared));
        let (got,want) = (volume(&combined(&shaft,&hub,Op::Union,0.).unwrap()),volume(&shaft)+volume(&hub));
        assert!((got-want).abs() <= 1e-9*want,"{got}, the two's {want}");
        // a wall a hair off it is another: what they share is as thick as that
        let sunk = side(true,-1e-4,off,[-6.,5.]).moved(&m);
        let film = volume(&combined(&shaft,&sunk,Op::Common,0.).unwrap());
        assert!((film-1e-4*20.*11.).abs() < 1e-8,"{film}");
    }
}

/// **A wall of several lengths is met wherever one of them is** (#1979): a sheet parted along its sweep
/// into three lengths, the block's top past the first two and its bottom past the last, parts the block
/// as the sheet in one does, whichever length comes first. The top was asked of the first length alone,
/// which it misses, and the last was left whole.
#[test]
fn a_sheet_parted_along_its_sweep_parts_a_block_as_it_does_whole() {
    let block = cad_kernel::block([0.,-8.,0.],[20.,8.,5.]).unwrap();
    let tol = tolerance(block.size());
    let volumes = |net: &Net,us: &[f64],vs: &[f64]| -> Vec<f64> {
        let sheet = cad_kernel::build::grid_sheet(net,us,vs,&vec!["wall".to_string();us.len()-1],[false;2]).unwrap();
        let mut v: Vec<f64> = cad_kernel::split(&block,&sheet,tol).unwrap().iter().map(volume).collect();
        v.sort_by(f64::total_cmp);
        v
    };
    for (lo,hi) in [(-20.,15.),(15.,-20.)] {
        let net = swept(0.3,0.,lo,hi);
        let [[a,b],_] = net.domain();
        let whole = volumes(&net,&[a,b],&[0.,1.]);
        assert_eq!(whole.len(),2);
        let at = |z: f64| (z-lo)/(hi-lo);
        for (p,q) in [(1.,2.),(-3.,2.),(2.,7.)] {
            let (p,q) = if lo < hi { (at(p),at(q)) } else { (at(q),at(p)) };
            let parted = volumes(&net,&[a,b],&[0.,p,q,1.]);
            assert_eq!(parted.len(),2);
            for (x,y) in parted.iter().zip(&whole) { assert!((x-y).abs() <= 1e-9*y,"{parted:?} against {whole:?}"); }
        }
    }
}
