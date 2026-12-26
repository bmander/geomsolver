//! A curve read against a sheet joined from nets whose parameters run at very different rates, read
//! piece by piece where the whole is more than a search may read (#1154 item 5).
use cad_kernel::geom::{Curve,Frame,Surface};
use cad_kernel::nurbs::{interpolate,Net};
use cad_kernel::query::{curve_surface,Meets};
use std::sync::Arc;

/// A side from x = −30 to 0 at y = `y`, its points packed toward x = 0 (each step `shrink` the one
/// before), as a cubic over [0, 1].
fn side(y: f64,shrink: f64,n: usize) -> cad_kernel::nurbs::BSpline {
    let mut steps: Vec<f64> = (0..n).map(|i| shrink.powi(i as i32)).collect();
    let total: f64 = steps.iter().sum();
    for s in &mut steps { *s *= 30./total }
    let mut x = vec![-30.];
    for s in &steps { x.push(x[x.len()-1]+s) }
    let pts: Vec<[f64;3]> = x.iter().map(|&x| [x,y,0.]).collect();
    let t: Vec<f64> = (0..=n).map(|i| i as f64/n as f64).collect();
    interpolate(&pts,&t,3).unwrap()
}

/// A hairpin wall in plan: a side along y = 3 from x = −30 to 0 over u in [0, 1], round the nose of
/// radius 3 about the origin over [1, 1 + nose], back along y = −3 over [1 + nose, 2 + nose]: three
/// cubics joined only by position, ruled from z = −6 to 6, its top leaning `lean` along x.
fn hairpin(nose: f64,shrink: f64,lean: f64) -> Surface {
    let a = side(3.,shrink,60);
    let b = side(-3.,shrink,60);
    let m = 24;
    let arc: Vec<[f64;3]> = (0..=m).map(|i| { let q = std::f64::consts::FRAC_PI_2*(1.-2.*i as f64/m as f64); [3.*q.cos(),3.*q.sin(),0.] }).collect();
    let arc = interpolate(&arc,&(0..=m).map(|i| i as f64/m as f64).collect::<Vec<_>>(),3).unwrap();
    let mut poles = a.poles.clone();
    poles.extend(arc.poles[1..].iter().copied());
    poles.extend(b.poles.iter().rev().skip(1).copied());
    let mut knots = a.knots[..a.knots.len()-1].to_vec();
    knots.extend(arc.knots[4..arc.knots.len()-4].iter().map(|k| 1.+nose*k));
    knots.extend([1.+nose;3]);
    knots.extend(b.knots.iter().rev().skip(4).map(|k| 2.+nose-k));
    let net = Net::of(3,1,knots,vec![0.,0.,1.,1.],poles.iter().map(|p| vec![[p[0],p[1],-6.],[p[0]+lean,p[1],6.]]).collect(),None);
    Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net))
}

#[test]
fn a_curve_against_a_sheet_joined_from_nets_of_unlike_rates_is_read_piece_by_piece() {
    // a loop beside the top side at 0.15 to 0.95 from it, crossing it at x = −5.25, round inside the
    // nose 0.15 from it and back beside the other side, crossing it at x = −5.25 again
    let n = 600;
    let pts: Vec<[f64;3]> = (0..=n).map(|i| {
        let s = i as f64/n as f64;
        if s < 0.4 { let x = -28.+27.*s/0.4; [x,3.+0.8*(-x/28.)-0.15,0.5+0.02*x] }
        else if s < 0.6 { let q = std::f64::consts::PI*((s-0.4)/0.2-0.5); [-1.+2.85*q.cos(),-2.85*q.sin(),0.48] }
        else { let x = -1.-27.*(s-0.6)/0.4; [x,-(3.+0.8*(-x/28.)-0.15),0.5+0.02*x] }
    }).collect();
    let t: Vec<f64> = (0..=n).map(|i| 1572.*i as f64/n as f64).collect();
    let rim = Curve::BSpline(Arc::new(interpolate(&pts,&t,3).unwrap()));
    // (where the straight stretches cross y = ±3: x = −5.25, a fraction (x + 28)/27 along the first
    // and (−1 − x)/27 along the last)
    let want = [1572.*0.4*22.75/27.,1572.*(0.6+0.4*4.25/27.)];
    // the nose's parameters a thousandth and a hundred-thousandth of each side's: the hull of the
    // spans a stretch beside the nose reaches is a side's whole span and the nose's, the nose's
    // spans 1e-5 to 1e-7 of it, which the search over the hull halved past any search's boxes
    for nose in [1e-3,1e-5] {
        let found = match curve_surface(&rim,[0.,1572.],&hairpin(nose,0.9,0.),1e-7) {
            Meets::At(found) => found,
            m => panic!("nose {nose}: {m:?}"),
        };
        assert!(found.len() == 2 && found.iter().zip(want).all(|(&(t,touch),w)| !touch && (t-w).abs() <= 1e-6),
            "nose {nose}: {found:?}, not {want:?}");
    }
}

#[test]
fn a_curve_from_a_sheet_keeps_each_crossing_however_they_are_spaced() {
    // a rim starting on a wall and crossing it where the sine of 0.37 x is nought, at even steps:
    // the end's run was read against every crossing, and the quarters between the end and the
    // fourth and eighth fell on crossings, so those two were taken for the end's run and lost
    let wall = |x: f64| 0.3*(x/3.).sin();
    let n = 400;
    let xs: Vec<f64> = (0..=n).map(|i| 100.*i as f64/n as f64).collect();
    let t: Vec<f64> = xs.iter().map(|x| x/100.).collect();
    let row = interpolate(&xs.iter().map(|&x| [x,wall(x),0.]).collect::<Vec<_>>(),&t,3).unwrap();
    let net = Net::of(3,1,row.knots.clone(),vec![0.,0.,1.,1.],row.poles.iter().map(|p| vec![*p,[p[0],p[1],1.]]).collect(),None);
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net));
    let rim = interpolate(&xs.iter().map(|&x| [x,wall(x)+0.05*(0.37*x).sin(),0.5]).collect::<Vec<_>>(),&t,3).unwrap();
    let Meets::At(found) = curve_surface(&Curve::BSpline(Arc::new(rim)),[0.,1.],&sheet,1e-7) else { panic!("not met at points") };
    let want: Vec<f64> = (0..12).map(|k| k as f64*std::f64::consts::PI/0.37/100.).collect();
    assert!(found.len() == want.len() && found.iter().zip(&want).all(|(&(t,touch),&w)| !touch && (t-w).abs() <= 1e-6),
        "{found:?}, not {want:?}");
}

/// **A line is read against a sheet two of whose knots are a rounding apart** (#1104: a worm's
/// wall, two bands of it joined over knots averaged apart): the span between them has no number
/// between its ends, and halved toward the line it was halved for ever. Crossed on that span and
/// clear of it, each met once where the sheet stands (on a knot, this one or any other, a net's
/// crossing may be read as a touch).
#[test]
fn a_line_is_read_against_a_sheet_with_two_knots_a_rounding_apart() {
    let below = 0.75f64.next_down();
    let xs: Vec<f64> = (0..=12).map(|i| i as f64/12.).collect();
    let knots = vec![0.,0.,0.,0.,0.125,0.25,0.375,0.5,0.625,below,0.75,0.875,1.,1.,1.,1.];
    let poles = xs[..12].iter().map(|&x| vec![[12.*x,(3.*x).sin(),0.],[12.*x,(3.*x).sin(),1.]]).collect();
    let net = Net::of(3,1,knots,vec![0.,0.,1.,1.],poles,None);
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net));
    for u in [0.3,0.375,0.75,0.8] {
        let p = sheet.point([u,0.4]);
        let line = Curve::Line {p:[p[0],p[1]-5.,p[2]],d:[0.,1.,0.]};
        let found = match curve_surface(&line,[0.,10.],&sheet,1e-7) { Meets::At(found) => found,m => panic!("at {u}: {m:?}") };
        assert!(found.len() == 1 && (!found[0].1 || u == 0.375 || u == 0.75) && (found[0].0-5.).abs() <= 1e-7,"at {u}: {found:?}");
    }
}
