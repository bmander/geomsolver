use cad_kernel::{exchange,rounded,volume};

/// #1861. The authored rim curves are cubic approximations of the two circular walls'
/// intersections with the planar ends. A single rounded edge must honor the caller's tolerance
/// when the trim and the roll meet, so the same cut does not enter the arrangement twice.
#[test]
fn a_round_honors_tolerance_at_authored_revolution_rims() {
    const TOL: f64 = 1e-6;
    const INNER: f64 = 3.;
    const OUTER: f64 = 5.;
    const HEIGHT: f64 = 4.;
    const ROUND: f64 = 0.05;
    let solids = exchange::read(include_str!("shared_edge_rounds/sector.step")).unwrap();
    let [part] = &solids[..] else { panic!("one solid, got {}",solids.len()) };
    let body = &part.brep;
    body.check(TOL).unwrap();
    assert_eq!((body.faces().len(),body.edges().len()),(6,12));
    let before = HEIGHT*10f64.to_radians()*(OUTER*OUTER-INNER*INNER)/2.;
    assert!((volume(body)-before).abs() < 1e-6,"incorrect unrounded sector volume");

    // In plan the ball lies inside both the inner wall and the radial side y = 0.
    // Integrate the strip between the circular walls of the fillet and the original solid.
    let centre_x = ((INNER+ROUND).powi(2)-ROUND*ROUND).sqrt();
    let contact_y = -ROUND*INNER/(INNER+ROUND);
    let primitive = |r: f64,y: f64| 0.5*(y*(r*r-y*y).sqrt()+r*r*(y/r).asin());
    let removed = HEIGHT*(-contact_y*centre_x-primitive(ROUND,ROUND)
        +primitive(ROUND,contact_y+ROUND)+primitive(INNER,contact_y));
    let edge = part.edges.iter().position(|&id| id == 175).expect("the inner wall's axial edge");
    let fillet = rounded(body,&[edge],ROUND,TOL).expect("the fillet on STEP edge #175");
    fillet.check(TOL).unwrap();
    assert!((volume(&fillet)-(before-removed)).abs() < 1e-6,
        "fillet volume {}, expected {}",volume(&fillet),before-removed);
}
