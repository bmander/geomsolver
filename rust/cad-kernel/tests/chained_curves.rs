//! **A chain of curves is one curve** (`chained::Chained`): edges met end to end, each over its own
//! span and either way along it, read as one curve over `[0, n]` — what a sharp chain's fan
//! carries.  Its point is each piece's own, continuous where they meet; its rates are the piece's
//! scaled by its span; it breaks at every joint; and a point's foot is found on the piece it lies on.
use cad_kernel::chained::Chained;
use cad_kernel::geom::{Curve,Frame,V};
use std::f64::consts::FRAC_PI_2;

fn sub(a: V,b: V) -> V { [a[0]-b[0],a[1]-b[1],a[2]-b[2]] }
fn norm(a: V) -> f64 { (a[0]*a[0]+a[1]*a[1]+a[2]*a[2]).sqrt() }

/// A quarter circle run backwards, then a line from where it ends, then the line run back half way.
fn chain() -> (Curve,Vec<(Curve,[f64;2])>) {
    let circle = Curve::Circle(Frame::about([2.,1.,0.5],[0.2,0.1,1.]),1.5);
    let end = circle.point(0.);
    let line = Curve::Line {p:end,d:[0.6,0.,0.8]};
    let pieces = vec![(circle,[FRAC_PI_2,0.]),(line.clone(),[0.,2.]),(line,[2.,1.])];
    (Chained::curve(pieces.clone()).expect("a chain"),pieces)
}

#[test]
fn a_chain_reads_each_piece_over_its_span() {
    let (c,pieces) = chain();
    for (k,(piece,[t0,t1])) in pieces.iter().enumerate() {
        for i in 0..=8 {
            let f = i as f64/8.;
            let x = k as f64+f.min(1.-1e-12);
            let t = t0+(x-k as f64)*(t1-t0);
            assert!(norm(sub(c.point(x),piece.point(t))) < 1e-12,"piece {k} at {f}");
            // the rate the piece's scaled by its span, and a difference of the chain's points
            let (_,d) = c.d1(x);
            let want = piece.d1(t).1.map(|v| v*(t1-t0));
            assert!(norm(sub(d,want)) < 1e-12,"piece {k}'s rate at {f}");
            if f > 0.01 && f < 0.99 {
                let h = 1e-6;
                let fd = sub(c.point(x+h),c.point(x-h)).map(|v| v/(2.*h));
                assert!(norm(sub(fd,d)) < 1e-6,"piece {k}'s rate against its points at {f}");
            }
        }
    }
    // continuous where the pieces meet, and broken there
    for k in 1..pieces.len() {
        let x = k as f64;
        assert!(norm(sub(c.point(x-1e-12),c.point(x))) < 1e-9,"the joint at {k}");
    }
    let breaks = c.breaks([0.,3.]);
    assert!([1.,2.].iter().all(|b| breaks.iter().any(|x| (x-b).abs() < 1e-12)),"breaks {breaks:?}");
}

#[test]
fn a_point_on_a_chain_is_found_on_its_piece() {
    let (c,_) = chain();
    for i in 1..30 {
        let x = 3.*i as f64/30.+1e-3;
        let p = c.point(x);
        let back = c.inverse(p);
        assert!(norm(sub(c.point(back),p)) < 1e-9,"the foot of the point at {x} read at {back}");
    }
}
