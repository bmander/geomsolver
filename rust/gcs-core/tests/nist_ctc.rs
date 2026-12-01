//! **NIST's five Combined Test Cases read, and held to what their files say they measure.**
//! The CTC are the test parts of NIST's MBE PMI Validation and Conformance Testing project
//! (https://www.nist.gov/ctl/smart-connected-systems-division/smart-connected-manufacturing-systems-group/mbe-pmi-0),
//! each one solid, exported to STEP by the project's CAD systems. Some exports state the
//! geometric validation properties of the CAx-IF's practice — the solid's volume, its surface
//! area and its centroid, as the writer measured what it wrote — and every CTC has at least one
//! such file: the nine in `tests/nist_ctc/`, byte for byte as `NIST-PMI-STEP-Files.zip` gives them
//! (their SHA-256 below; public domain, 17 U.S.C. 105). No file states a moment of inertia: the
//! practice has none.
//!
//! **What counts as agreeing.** A stated value is the writer's integration of its own model, never
//! exact: CTC 1's two files state volumes 1.4e-4 apart, and on CTC 2's `rc` file this reader and
//! OCCT agree with each other closer than either does with the writer. So each value is held to
//! what the file itself determines of it, measured on the reading (`held`). An edge of length `L`
//! has a measured tolerance `tol` (how far its curve stands off its faces) and the file states an
//! uncertainty `u`; `δ = max(tol, u)`, and `r` is how far the edge reaches from the centre `c` of
//! the solid's box, about which every flux is taken. Two things leave a measure open:
//!
//! * **The tubes.** The faces are the file's exact surfaces and only their trim is uncertain, by
//!   `δ` across each edge, so two solids the file describes differ only inside the tubes of radius
//!   `δ` about the edges: in volume by `Σ π δ² L` at most, and in centroid by that volume moved as
//!   far as `r + |G − c|`, over the volume. This is what the writer's measure and the reader's may
//!   differ by.
//! * **The strips.** Each face's trim stands within `tol` of its edge's curve, so the boundary the
//!   reader integrates is open at most along a strip `2·tol` wide down each edge, and a flux misses
//!   at most the strip's area times its field there: `r/3` for the volume's `(X − c)/3`; `r` for
//!   `props::moments`' volume, the flux of `(x − c)·eₓ`, and `r²/2` for each of its first moments'
//!   fields, so `√3 Σ tol L r² + |G − c|·Σ 2 tol L r` over the volume for the centroid.
//!
//! **The area** is held to the sum of the faces' own bars, `step_corpus::face_bar` (`Σ δ·L` over
//! each face's uses, the readers' quadrature `REL` and `ABS`), as the corpus gate holds it. The
//! printed digits (13 to 15 significant) round far below every bar.
//!
//! On the files: CTC 3's AP242 file is stated to 9e-13 of the volume read, its area to every digit
//! printed; the widest, CTC 2's `rc` (edges standing 0.04 mm off its faces, `u` 0.12 mm), is
//! read 2.6e-5 off its stated volume, a bar of 6.5e-4, and 8.8e-3 mm off its centroid, of 0.66 mm.
//!
//! `the_stated_properties_are_read` is fast and reads only the properties; each CTC's reading is
//! a test of its own, `ctc_01` … `ctc_05` (CTC 2's, about 15 s, in the slow tier).
use crate::step_corpus::{face_bar,hex,length,sha256};
use gcs_core::brep::geom::Rigid;
use gcs_core::brep::props::{area,moments,volume};
use gcs_core::brep::step_read::read;
use gcs_core::brep::step_read::validation::properties;
use gcs_core::brep::topo::{Brep,EdgeCurve};

/// A file, the CTC it exports, its SHA-256, and the entity its solid's properties are stated of
/// (the solid's shape aspect where the file names one apart from the product's shape, whose
/// properties some writers sum over its construction surfaces too: CTC 2's `rc`, CTC 5's `rd`).
struct Case { ctc: u8,file: &'static str,sha256: &'static str,of: u32 }

const CASES: [Case; 9] = [
    Case {ctc:1,file:"nist_ctc_01_asme1_ap242-e1.stp",sha256:"85a5752da05f53c456ca3a9e038c90358e1d5a3141d1f0d6e5f0970f2356e821",of:4269},
    Case {ctc:1,file:"nist_ctc_01_asme1_ap203.stp",sha256:"a3058f47323c7e0e24249eeaa19939867e66b243058805f67cd1b93c41f6c806",of:149},
    Case {ctc:2,file:"nist_ctc_02_asme1_ap242-e2.stp",sha256:"99a0a2079ddeb64d05c2432cbe931fa17c89da60d8b0bcb0b11bd0ed94fa2e68",of:1530},
    Case {ctc:2,file:"nist_ctc_02_asme1_rc.stp",sha256:"e6df6d0ed68fd8a91bd3f8360c7047f2af3d61068b89050d84423fe8ddb93bcf",of:20770},
    Case {ctc:3,file:"nist_ctc_03_asme1_ap242-e2.stp",sha256:"196b665776e759282f80fc8fb27d7bceb995df77cf78b7ce48347535a4d6cb5f",of:1058},
    Case {ctc:3,file:"nist_ctc_03_asme1_ap203.stp",sha256:"294444aadbe1b427013250cd07ece07d9e6b6c718ebd570622deccf5702178de",of:155},
    Case {ctc:4,file:"nist_ctc_04_asme1_ap242-e1.stp",sha256:"20b43b54ce25d4ed17cff794084c406e831c687f5b62471d3371eef33669e355",of:17374},
    Case {ctc:5,file:"nist_ctc_05_asme1_ap203.stp",sha256:"9df8bf141d5e5b50856021b7c209dea93393dd5406bf0e85ccc70bb15f7d70a2",of:92},
    Case {ctc:5,file:"nist_ctc_05_asme1_rd.stp",sha256:"5140b8f41fa1d0a069ea978e28c92a597f47220d0a11e667b79ff5f7c7243b86",of:6619},
];

/// What a file states of its solid, in millimetres.
#[derive(Debug)]
struct Stated { volume: f64,area: f64,centroid: [f64; 3] }

fn text(case: &Case) -> String {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/nist_ctc").join(case.file);
    let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}",path.display()));
    assert_eq!(hex(&sha256(&bytes)),case.sha256,"{}: not the bytes NIST gives",case.file);
    String::from_utf8(bytes).unwrap_or_else(|e| panic!("{}: {e}",case.file))
}

/// The volume, area and centroid `text` states of `case.of`, each once (a writer may state them in
/// one property or in three).
fn stated(case: &Case,text: &str) -> Stated {
    let mut props = properties(text).unwrap_or_else(|r| panic!("{}: {r}",case.file));
    props.retain(|p| p.of == case.of);
    let one = |what: &str,xs: Vec<[f64; 3]>| -> [f64; 3] {
        assert!(!xs.is_empty(),"{}: states no {what} of #{}",case.file,case.of);
        assert!(xs.iter().all(|x| *x == xs[0]),"{}: states the {what} of #{} otherwise twice: {xs:?}",case.file,case.of);
        xs[0]
    };
    Stated {
        volume: one("volume",props.iter().filter_map(|p| p.volume).map(|x| [x,0.,0.]).collect())[0],
        area: one("area",props.iter().filter_map(|p| p.area).map(|x| [x,0.,0.]).collect())[0],
        centroid: one("centroid",props.iter().filter_map(|p| p.centroid).collect()),
    }
}

/// **Every file's stated volume, area and centroid are read, in millimetres**: three files to the
/// digit — CTC 3's AP203 file and CTC 5's `rd`, which state them in inches (20.256115383153 in³),
/// and CTC 2's `rc`, whose solid's area is not its product's (2.486265124614E6 mm², a construction
/// surface's 4,417 mm² counted too) — and every file within a part in a hundred of its CTC's size,
/// which a unit read wrong would be far past.
#[test]
fn the_stated_properties_are_read() {
    let (in3,in2) = (25.4f64.powi(3),25.4f64.powi(2));
    let near = |x: f64,y: f64| (x-y).abs() <= 1e-13*y.abs();
    for case in &CASES {
        let s = stated(case,&text(case));
        let want = match case.file {
            "nist_ctc_03_asme1_ap203.stp" => Some((20.256115383153*in3,550.217938758523*in2,-4.65368776911138*25.4)),
            "nist_ctc_05_asme1_rd.stp" => Some((7.746912251592E2*in3,1.334929190494E3*in2,-1.748948720802E-4*25.4)),
            "nist_ctc_02_asme1_rc.stp" => Some((4.710152747498E7,2.481847636045E6,-8.769661434340E-4)),
            _ => None,
        };
        if let Some((v,a,x)) = want {
            assert!(near(s.volume,v) && near(s.area,a) && near(s.centroid[0],x),"{}: read {s:?}, stated {v} mm³, {a} mm², x {x} mm",case.file);
        }
        // every CTC solid is some tens of millions of cubic millimetres, or a third of a million
        let (v,a) = match case.ctc { 1 => (1.46e7,8.08e5),2 => (4.71e7,2.48e6),3 => (3.32e5,3.55e5),4 => (1.75e7,1.02e6),_ => (1.27e7,8.61e5) };
        assert!((s.volume/v-1.).abs() < 1e-2 && (s.area/a-1.).abs() < 1e-2,"{}: read {s:?}",case.file);
    }
}

/// What a reading of a CTC file comes to, and what its file determines of each measure.
struct Held { volume: f64,area: f64,centroid: [f64; 3],bar_volume: f64,bar_area: f64,bar_centroid: f64 }

/// `case`'s file read (one solid), its measures taken about the centre `c` of its box, and the
/// bars its file determines of them (this file's head says why each is what it is). An edge `e`
/// of length `L` and measured tolerance `tol` reaches `r` from `c` at most (of 33 points along it,
/// and `δ` beyond); `δ = max(tol, u)`.
fn held(case: &Case,text: &str) -> Held {
    let given = read(text).unwrap_or_else(|r| panic!("{}: refused: {r}",case.file));
    assert_eq!(given.len(),1,"{}: one solid",case.file);
    let (g,b) = (&given[0],&given[0].brep);
    let u = g.context.uncertainty.unwrap_or(0.);
    let c = middle(b);
    let lengths: Vec<f64> = (0..b.edges.len()).map(|e| length(b,e)).collect();
    let reach: Vec<f64> = b.edges.iter().map(|e| if matches!(e.curve,EdgeCurve::Degenerate) { 0. } else {
        (0..=32).map(|k| dist(e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/32.,&b.vertices),c)).fold(0.,f64::max)+e.tol.max(u)
    }).collect();
    let sum = |f: &dyn Fn(f64,f64,f64) -> f64| -> f64 {
        (0..b.edges.len()).map(|e| f(b.edges[e].tol,lengths[e],reach[e])).sum()
    };
    let (mut a,mut bar_area) = (0.,0.);
    for f in &b.faces {
        let fa = area(b,f);
        let slack: f64 = f.loops.iter().flatten().map(|c| b.edges[c.edge as usize].tol.max(u)*lengths[c.edge as usize]).sum();
        a += fa;
        bar_area += face_bar(slack,fa);
    }
    let pi = std::f64::consts::PI;
    // the volume: the flux of `(X − c)/3`; the tubes, and the strips, `|X − c|/3 ≤ r/3` on them
    let v = volume(&b.moved(&Rigid {r:Rigid::identity().r,t:c.map(|x| -x)}));
    let bar_volume = sum(&|t,l,_| pi*t.max(u).powi(2)*l)+sum(&|t,l,r| 2.*t*l*r/3.);
    // the centroid `c + h·m₁/m₀` (`props::moments`, `h` any length): `m₀` the flux of `(x − c)·eₓ`,
    // at most `r` on a strip, and each first moment's field at most `r²/2`
    let h = 1e3;
    let m = moments(b,c,h,[true,true,true,true,false,false,false,false,false,false]);
    let centroid: [f64; 3] = std::array::from_fn(|k| c[k]+h*m[k+1]/m[0]);
    let off = dist(centroid,c);
    let bar_centroid = (sum(&|t,l,r| pi*t.max(u).powi(2)*l*(r+off))+3f64.sqrt()*sum(&|t,l,r| t*l*r*r)
        +off*sum(&|t,l,r| 2.*t*l*r))/m[0].abs();
    Held {volume:v,area:a,centroid,bar_volume,bar_area,bar_centroid}
}

/// The centre of the box of `b`'s vertices and its edges at eight points each.
fn middle(b: &Brep) -> [f64; 3] {
    let (mut lo,mut hi) = ([f64::INFINITY; 3],[f64::NEG_INFINITY; 3]);
    let mut add = |p: [f64; 3]| for k in 0..3 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); };
    for v in &b.vertices { add(v.p) }
    for e in b.edges.iter().filter(|e| !matches!(e.curve,EdgeCurve::Degenerate)) {
        for k in 0..=8 { add(e.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/8.,&b.vertices)) }
    }
    std::array::from_fn(|k| 0.5*(lo[k]+hi[k]))
}

fn dist(a: [f64; 3],b: [f64; 3]) -> f64 { ((a[0]-b[0]).powi(2)+(a[1]-b[1]).powi(2)+(a[2]-b[2]).powi(2)).sqrt() }

/// Each of CTC `n`'s files read and its volume, area and centroid within what the file
/// determines of what it states; every file's line printed, and every one past a bar said.
fn ctc(n: u8) {
    let mut wrong = Vec::new();
    for case in CASES.iter().filter(|c| c.ctc == n) {
        let text = text(case);
        let s = stated(case,&text);
        let h = held(case,&text);
        let (dv,da,dg) = ((h.volume-s.volume).abs(),(h.area-s.area).abs(),dist(h.centroid,s.centroid));
        let line = format!("{}: volume {:.10e} mm³ stated {:.10e}, off {:.1e} of a bar {:.1e}; area {:.10e} mm² stated {:.10e}, \
            off {:.1e} of {:.1e}; centroid {:?} mm stated {:?}, off {dg:.1e} mm of {:.1e}",case.file,h.volume,s.volume,
            dv/s.volume,h.bar_volume/s.volume,h.area,s.area,da/s.area,h.bar_area/s.area,h.centroid,s.centroid,h.bar_centroid);
        println!("{line}");
        if !(dv <= h.bar_volume && da <= h.bar_area && dg <= h.bar_centroid) { wrong.push(line) }
    }
    assert!(wrong.is_empty(),"CTC {n}: read past what its files determine:\n{}",wrong.join("\n"));
}

#[test]
fn ctc_01() { ctc(1) }

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 15 s: CTC 2's two files read, 1,500 faces")]
fn ctc_02() { ctc(2) }

#[test]
fn ctc_03() { ctc(3) }

#[test]
fn ctc_04() { ctc(4) }

#[test]
fn ctc_05() { ctc(5) }
