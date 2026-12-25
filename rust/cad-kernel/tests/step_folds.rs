//! **An edge on a face that comes to a fold of its sheet is written with its pcurves**
//! (`step::folded`, #1019): at a fold a foot is not fixed by its point, and past it the net runs on
//! back over the face, so a reader that seeks an edge's feet there from its curve in space may take
//! the other leaf's. The crossed tumbling tori's forward member had six such faces, most of their
//! edges written bare: OCCT read its 16.61100 mm³ as 16.62678 and called it valid.
use cad_kernel::geom::Surface;
use cad_kernel::step::{write,Fit};
use cad_kernel::sweeps::ring;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{cross,norm};
use std::collections::BTreeMap;

/// The least sine between the sheet's rates along a face's edges.
fn least(b: &Brep,fi: usize) -> f64 {
    let f = &b.faces()[fi];
    f.loops.iter().flatten().flat_map(|c| {
        let e = &b.edges()[c.edge.index()];
        (0..=64).map(move |j| {
            let uv = c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*j as f64/64.,e,&f.surface,b.vertices());
            let (_,su,sv) = f.surface.d1(uv);
            norm(cross(su,sv))/(norm(su)*norm(sv))
        })
    }).fold(f64::INFINITY,f64::min)
}

#[test]
fn an_edge_on_a_folded_sheet_is_told_in_the_parameters_of_both_its_faces() {
    let (tool,path,roll,tol) = crate::common::bench::crossed(1.);
    let b = ring(&tool,&path,roll,0.22/250.,tol).unwrap();
    let text = write(&b,"forward",tol,Fit::Exact).unwrap();
    let file: BTreeMap<&str,&str> = text.lines().filter_map(|l| l.split_once(" = ")).collect();
    let named = |s: &'static str| file.values().filter(move |v| v.starts_with(s));
    let ids = |v: &str| -> Vec<String> { v.split(['(',')',',',';']).filter(|w| w.starts_with('#')).map(String::from).collect() };

    // every edge told in one of its faces is told in the other
    let told = named("SURFACE_CURVE(").inspect(|v| assert_eq!(ids(v).len(),3,"told in one face alone: {v}")).count();

    // and so is each edge of a folded face, the shell's faces in the solid's order
    let folded: Vec<usize> = (0..b.faces().len())
        .filter(|&fi| matches!(b.faces()[fi].surface,Surface::BSpline(..)) && least(&b,fi) < 1e-3).collect();
    assert!(folded.len() >= 4,"{folded:?}");
    let shell = ids(named("CLOSED_SHELL(").next().unwrap());
    assert_eq!(shell.len(),b.faces().len());
    let at = |id: &String| file[id.as_str()];
    let mut seen = 0;
    for &fi in &folded {
        let face = ids(at(&shell[fi]));
        for bound in &face[..face.len()-1] {
            for oriented in ids(at(&ids(at(bound))[0])) {
                let edge = &ids(at(&oriented))[0];
                let curve = at(&ids(at(edge))[2]);
                assert!(curve.starts_with("SURFACE_CURVE("),"face {fi}'s edge {edge} is written as its curve alone");
                seen += 1;
            }
        }
    }
    assert_eq!(seen,folded.iter().flat_map(|&fi| &b.faces()[fi].loops).map(|l| l.len()).sum::<usize>());
    assert!(told > 0);
}
