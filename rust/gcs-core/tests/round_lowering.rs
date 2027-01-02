//! **Rounds and chamfers built exactly** (#194, #183's L7): a region over a body's faces that an
//! entry of the lowering table recognises — by its terms, never by the word that wrote them — is
//! built as its pieces (`solid::lowering`): a prism of its section along a straight edge between
//! planes, a ball's cell where three square faces meet. Each is held to its own field before it
//! stands; a body taking them is built and exported by this kernel, and its volume is the closed
//! form's to 1e-9. A region no entry builds is refused by name and stays the field's.
use gcs_core::brep::{export, props, sweep::Say};
use gcs_core::program::Elaborated;
use gcs_core::solid::lowering::{self, Piece};
use gcs_core::solid::MaterialField;
use std::f64::consts::PI;

use crate::common::{close, ent, text::solved};
use crate::common::rounds::{beside_cylinder, exported, exported_volume, kinds, refused, root_ring, square_run};
use crate::common::rounds::meridian::{knob_neck, knob_rounded};

/// A block 40 × 24 × 12 drawn on the front plane (x, z), its near face at y = 0, standing 12 deep.
const BLOCK: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round, chamfer)\nin std.front {\n\
    b0 := point\nb1 := point\nb2 := point\nb3 := point\n\
    fix((0, 0)) b0\nfix((40, 0)) b1\nfix((40, 24)) b2\nfix((0, 24)) b3\n\
    (south := line(b0, b1)) -> (east := line(b1, b2)) -> (north := line(b2, b3)) -> \
    (west := line(b3, b0)) -> close\n\
    outline := face(south, east, north, west)\n}\n\
    block := solid(std.solids.Prism(outline, from: -12mm, to: 0))\n";

/// The regions of a drawing an entry lowers, and those it lowers to nothing.
fn lowered(e: &Elaborated) -> (usize, usize) {
    let (mut built, mut empty) = (0, 0);
    for i in 0..e.sketch.solids.len() {
        match lowering::lowered(&e.sketch, i) {
            Some(Ok(p)) if p.is_empty() => empty += 1,
            Some(Ok(_)) => built += 1,
            Some(Err(why)) => panic!("`{}`: {why}", e.sketch.solids[i].name),
            None => {}
        }
    }
    (built, empty)
}

/// **A round's field does not jump** (#880): beside where a slab's rounded corner runs into its
/// side, the nearest point its ball's centre may stand at is on the corner's surface and the side's
/// plane at once, which are there one plane but for their last digits.  A step solved on the two
/// went 9 mm off, and the field read 0.9 apart at points a millionth apart.
#[test]
fn a_round_reads_on_across_where_a_corner_meets_its_side() {
    let e = solved("unit mm\nuse std\nuse std.rounds (round)\nuse std.solids\n\
        lean := plane(v: hint(dir: std.y)) hint(origin: (0, 0, 0))\n\
        lean.origin coincident std.origin\nlean.v parallel(sense: same) std.y\n\
        std.x angle(-5.5deg, about: std.y) lean.u\nlean.u perpendicular lean.v\n\
        in lean {\n\
        a := fix((0, 0)) point\nb := fix((10, 1)) point\nc := fix((10, 9)) point\nd := fix((0, 8)) point\n\
        plan := (s := line(a, b)) -> round(r: 1.4mm) (f := line(b, c)) -> round(r: 1.4mm) \
        (p := line(c, d)) -> round(r: 1.4mm) (k := line(d, a)) -> round(r: 1.4mm) close\n}\n\
        slab := solid(std.solids.Prism(plan, from: 0mm, to: 3mm))\nslab.far round(r: 0.4mm) slab\n");
    let (sn, cs) = 5.5f64.to_radians().sin_cos();
    // along the side from the corner at `b`, and square into the slab: 1.4 / tan(θ / 2) is where
    // its round ends
    let l = 101f64.sqrt();
    let (side, into) = ([-10.0 / l, -1.0 / l], [-1.0 / l, 10.0 / l]);
    let ends = 1.4 / (0.5 * (-1.0 / l).acos()).tan();
    let (mut read, mut jumps) = (0, Vec::new());
    for k in (0..e.sketch.solids.len()).filter(|&k| e.sketch.solids[k].name.ends_with(".taken")) {
        let f = MaterialField::read(&e.sketch, k, 1e-10).unwrap();
        for (i, j) in (1..12).flat_map(|i| (1..12).map(move |j| (i, j))) {
            let (n, z) = (0.035 * i as f64, 3.0 - 0.035 * j as f64);
            for t in [ends - 1e-4, ends, ends + 1e-4] {
                let [x, y] = [0, 1].map(|c| [10.0, 1.0][c] + t * side[c] + n * into[c]);
                let p = [x * cs - z * sn, y, x * sn + z * cs];
                let (v, w) = (f.value(p), f.value([p[0] + 1e-6, p[1], p[2]]));
                read += 1;
                if (v - w).abs() > 1e-5 {
                    jumps.push((e.sketch.solids[k].name.clone(), p, v, w));
                }
            }
        }
    }
    assert!(read > 1000, "{read} places");
    assert!(jumps.is_empty(), "{} of {read}: {:?}", jumps.len(), jumps[0]);
}

/// `block.sv`: its near rim's four runs mitred at the corners (each a prism whose face is a
/// cylinder), its far rim's four flats; every fill at a convex edge holds nowhere, and the near
/// face and the far face, which do not meet, make nothing (#625). The volume is the block less the four runs' sections along the
/// rim, less what two runs crossing at each corner take twice (`∫ s(z)² dz`, `(5/3 − π/2) r³`), and
/// the same for the flats (`d³/3` each corner).
#[test]
fn the_blocks_rims_are_built_exactly() {
    let e = solved(include_str!("../../examples/rounds/block.sv"));
    assert_eq!(lowered(&e), (8, 8));
    let b = exported(&e, "block");
    let (r, d, rim) = (2.0, 1.0, 2.0 * (40.0 + 24.0));
    let near = (1.0 - PI / 4.0) * r * r * rim - 4.0 * (5.0 / 3.0 - PI / 2.0) * r * r * r;
    let far = d * d / 2.0 * rim - 4.0 * d * d * d / 3.0;
    close(props::volume(&b), 40.0 * 24.0 * 12.0 - near - far);
    assert_eq!(kinds(&b), [("cylinder", 4), ("plane", 10)].into());
}

/// `bevel.sv` (brep-bench's chamfer/box-top-asymmetric): a box's top rim chamfered 1 across the
/// top and 2 down the sides by a word written in the file over `std.rounds.Flat`, its legs
/// unequal. Four flats, each a prism of its section's triangle, neighbours mitred on the line from
/// the box's corner at z = 4 to the top's: ten planes, the closed forms' volume and area.
#[test]
fn a_box_top_chamfered_unequally_is_built_exactly() {
    let e = solved(include_str!("../../examples/rounds/bevel.sv"));
    assert_eq!(lowered(&e).0, 4);
    let b = exported(&e, "box");
    assert_eq!(kinds(&b), [("plane", 10)].into());
    close(props::volume(&b), 3428.0 / 3.0);
    close(b.faces().iter().map(|f| props::area(&b, f)).sum(), 584.0 + 56.0 * 5f64.sqrt());
    // the top stands at z = 6, its corners 1 in from the box's
    let (lo, hi) = b.bounds();
    assert!(gcs_core::space::distance(lo, [0.0; 3]) <= 1e-9 && gcs_core::space::distance(hi, [20.0, 10.0, 6.0]) <= 1e-9,
        "{lo:?} {hi:?}");
    for q in [[1.0, 1.0, 6.0], [19.0, 9.0, 6.0], [20.0, 10.0, 4.0], [0.0, 0.0, 4.0]] {
        assert!(b.vertices().iter().any(|v| gcs_core::space::distance(v.p, q) <= 1e-9), "no vertex at {q:?}");
    }
    // its suggested edit, the legs swapped: 2 across and 1 down, 20·10·5 + ∫₀¹ (20 − 4s)(10 − 4s) ds
    let swapped = include_str!("../../examples/rounds/bevel.sv")
        .replace("across := 1mm", "across := 2mm").replace("down := 2mm", "down := 1mm");
    let b = exported(&solved(&swapped), "box");
    assert_eq!(kinds(&b), [("plane", 10)].into());
    close(props::volume(&b), 1000.0 + 200.0 - 60.0 + 16.0 / 3.0);
}

/// **Recognised by the set, not the word**: `by_hand.sv`'s own `Rolled`, written in the file, is
/// the same set as `std.rounds.Run`, so the same entry builds it.
#[test]
fn a_round_written_by_hand_is_built_by_the_same_entry() {
    let e = solved(include_str!("../../examples/rounds/by_hand.sv"));
    assert_eq!(lowered(&e), (1, 0));
    let b = exported(&e, "block");
    close(props::volume(&b), 40.0 * 24.0 * 12.0 - (1.0 - PI / 4.0) * 9.0 * 40.0);
}

/// X2's block rounded all over: twelve runs, each cut short at the cell of the ball standing at
/// either end and joined to it there — Steiner's formula, a cylinder face per edge and a sphere's
/// patch per corner.
#[test]
fn a_block_rounded_all_over_is_steiners_exactly() {
    let e = solved(&format!("{BLOCK}round(r: 2mm) block\n"));
    let b = exported(&e, "block");
    let r = 2.0;
    let (a, w, h) = (40.0 - 2.0 * r, 24.0 - 2.0 * r, 12.0 - 2.0 * r);
    let want = a * w * h + 2.0 * r * (a * w + w * h + a * h) + PI * r * r * (a + w + h) + 4.0 * PI * r * r * r / 3.0;
    close(props::volume(&b), want);
    assert_eq!(kinds(&b), [("cylinder", 12), ("plane", 6), ("sphere", 8)].into());
}

/// X3's block chamfered all over: three flats crossing at each corner, `2d²(l + w + h) − 6d³`.
#[test]
fn a_block_chamfered_all_over_exactly() {
    let e = solved(&format!("{BLOCK}chamfer(d: 1mm) block\n"));
    let b = exported(&e, "block");
    close(props::volume(&b), 40.0 * 24.0 * 12.0 - (2.0 * 76.0 - 6.0));
    assert_eq!(kinds(&b), [("plane", 18)].into());
}

/// `pocket.sv`: a pocket rounded inside — every edge among its faces concave, filled after the
/// cut that makes it (the stratum), its corners each a ball's cell filled too.
#[test]
fn a_pocket_rounded_inside_is_filled_exactly() {
    let e = solved(include_str!("../../examples/rounds/pocket.sv"));
    let b = exported(&e, "dish");
    let pr = 1.5;
    let run = (1.0 - PI / 4.0) * pr * pr;
    let fill = 4.0 * run * (6.0 - pr) + run * (2.0 * (30.0 - 2.0 * pr) + 2.0 * (20.0 - 2.0 * pr))
        + 4.0 * (pr * pr * pr - PI * pr * pr * pr / 6.0);
    close(props::volume(&b), 60.0 * 40.0 * 10.0 - 30.0 * 20.0 * 6.0 + fill);
}

/// A flat with unequal legs (`std.rounds.Flat` named directly): `la` along the near face from the
/// south face's surface, `lb` along the south face from the near face's.
#[test]
fn a_flat_with_unequal_legs() {
    let src = BLOCK.replace("use std.rounds (round, chamfer)", "use std.rounds");
    let e = solved(&format!("{src}flat := std.rounds.Flat(block.near, block.south, la: 1mm, lb: 3mm)\n\
        taken := solid(flat)\ntaken cut block\n"));
    let b = exported(&e, "block");
    close(props::volume(&b), 40.0 * 24.0 * 12.0 - 0.5 * 1.0 * 3.0 * 40.0);
    let field = MaterialField::read(&e.sketch, ent(&e, "block").i(), 1e-10).unwrap();
    // the near face (y = 0) loses 1 up from the south face (z = 0), the south face 3 in from the near
    assert!(field.side([20.0, 0.5, 0.4]) > 0.0 && field.side([20.0, 2.5, 0.4]) < 0.0);
}

/// **The gate's reading, wider**: each lowered region's pieces and its field read point by point
/// agree everywhere about a corner of the rounded block — its runs, its ball's cell, and beyond.
#[test]
fn a_corners_pieces_are_its_field() {
    let e = solved(&format!("{BLOCK}round(r: 2mm) block\n"));
    let sk = &e.sketch;
    let corner = (0..sk.solids.len()).find(|&i| {
        matches!(lowering::lowered(sk, i), Some(Ok(p)) if p.iter().any(|q| matches!(q, Piece::Corner(_))))
    }).expect("a corner lowered");
    let pieces = lowering::lowered(sk, corner).unwrap().unwrap();
    assert_eq!(pieces.len(), 4, "{pieces:?}");
    let Some(Piece::Corner(c)) = pieces.last() else { panic!() };
    let b = lowering::assemble(pieces.iter()).brep(1.0).unwrap();
    let loc = gcs_core::brep::query::Located::owned(b, 1e-9);
    let field = MaterialField::read(sk, corner, 1e-10).unwrap();
    let mut k = 0x2545f4914f6cdd1du64;
    let mut next = || { k ^= k << 13; k ^= k >> 7; k ^= k << 17; (k >> 11) as f64 / (1u64 << 53) as f64 };
    let mut read = 0;
    for _ in 0..3000 {
        // within 6 of the corner's vertex, either side of every face
        let p: [f64; 3] = std::array::from_fn(|j| c.vertex[j] + 12.0 * next() - 6.0);
        let place = loc.solid_place(p);
        let f = field.side(p);
        if place == gcs_core::brep::query::Place::On || f.abs() < 1e-6 {
            continue;
        }
        assert_eq!(place == gcs_core::brep::query::Place::In, f < 0.0, "at {p:?}: {f}");
        read += 1;
    }
    assert!(read > 2500, "{read}");
}

/// `boss.sv`: a boss's root, where its wall meets the plate — a concave circle, filled by the
/// section turned once about the boss's axis (a torus's face); Pappus.
#[test]
fn a_bosss_root_is_a_ring_exactly() {
    let e = solved(include_str!("../../examples/rounds/boss.sv"));
    let b = exported(&e, "pad");
    let (big, r) = (8.0, 3.0);
    let moment = r * r * (big + r / 2.0) - PI * r * r / 4.0 * (big + r - 4.0 * r / (3.0 * PI));
    close(props::volume(&b), 60.0 * 40.0 * 10.0 + PI * big * big * 20.0 + 2.0 * PI * moment);
    assert_eq!(kinds(&b), [("cylinder", 1), ("plane", 7), ("torus", 1)].into());
}

/// `dome.sv` (brep-bench's fillet/cylinder-rim-to-dome): a cylinder's rim rounded to its own
/// radius, so the ball's centres are the axis alone — what the cylinder's offset closes onto, which
/// the field holds them to (`conditions::closed_onto`) — and the ring's section turned is a
/// hemisphere touching the top at its pole. The cylinder to half its height under the dome:
/// `π5²·5 + (2/3)π5³`, `π5² + 2π·5·5 + 2π5²`.
#[test]
fn a_rim_rounded_to_its_cylinders_radius_is_a_dome() {
    let e = solved(include_str!("../../examples/rounds/dome.sv"));
    let b = exported(&e, "drum");
    close(props::volume(&b), 625.0 * PI / 3.0);
    close(b.faces().iter().map(|f| props::area(&b, f)).sum::<f64>(), 125.0 * PI);
    assert_eq!(kinds(&b), [("cylinder", 1), ("plane", 1), ("sphere", 1)].into());
    // inside the ball near its pole is material; beyond it, under the old top, none
    let field = MaterialField::read(&e.sketch, ent(&e, "drum").i(), 1e-10).unwrap();
    assert!(field.side([0.0, 0.0, 9.9]) < 0.0 && field.side([3.0, 0.0, 9.5]) > 0.0);
}

/// A post of radius 5 standing 14 high, cut by a lid whose plane through (0, 0, 10) is tilted 20°
/// about the y axis, and the rim where its side meets the lid's far face finished by `word` (a
/// word of `std.rounds` the document imports as `import`).
fn tilted_post(import: &str, word: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds ({import})\n\
        in std.top {{\n  o := point\n  fix((0, 0)) o\n  rim := circle(center: o) hint(r: 5)\n  radius(5mm) rim\n}}\n\
        post := solid(std.solids.Prism(face(rim), from: 0mm, to: 14mm))\n\
        across := axis hint(dir: (0, 1, 0))\nacross parallel std.y\n\
        u := axis hint(dir: (0.94, 0, -0.34))\nu perpendicular across\nu angle(20deg, about: std.y) std.x\n\
        slant := plane(u: u, v: across)\nfix(origin == (0mm, 0mm, 10mm)) slant\n\
        in slant {{\n  a := point\n  b := point\n  c := point\n  d := point\n\
        fix((-20, -20)) a\n  fix((20, -20)) b\n  fix((20, 20)) c\n  fix((-20, 20)) d\n\
        (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close\n}}\n\
        lid := solid(std.solids.Prism(face(ab, bc, cd, da), from: 0mm, to: 30mm))\n\
        drum := solid(post)\nlid cut drum\ndrum.lid {word} drum.post\n")
}

/// The dome under a top tilted 20° off square (a plane through (0, 0, 10) about the y axis): the
/// rim is an ellipse, which no ring carries, so the ball is rolled (`brep::fillet::roll`) — and,
/// as wide as the post, stands still on its axis 5 under the top along the top's normal,
/// `z = 10 − 5 / cos 20°`, touching the top off its pole. The post to that height under the dome.
#[test]
fn a_rim_tilted_off_square_rounded_to_its_cylinders_radius_is_a_dome() {
    let e = solved(&tilted_post("round", "round(r: 5mm)"));
    let b = exported(&e, "drum");
    let z = 10.0 - 5.0 / 20f64.to_radians().cos();
    close(props::volume(&b), PI * 25.0 * z + 2.0 / 3.0 * PI * 125.0);
    close(b.faces().iter().map(|f| props::area(&b, f)).sum::<f64>(), PI * 25.0 + 2.0 * PI * 5.0 * z + 2.0 * PI * 25.0);
    assert_eq!(kinds(&b), [("cylinder", 1), ("plane", 1), ("sphere", 1)].into());
}

/// `point.sv` (brep-bench's chamfer/cylinder-rim-to-point): a cylinder's rim chamfered to its own
/// radius on both faces, so the leg across the top is the axis — what the side's offset closes onto
/// — and the top shrinks to its centre: the ring's section is a triangle with a corner on the axis,
/// turned into a cone. The cylinder to half its height under the cone: `500π/3`,
/// `75π + 25√2π`.
#[test]
fn a_rim_chamfered_to_its_cylinders_radius_is_a_cone() {
    let e = solved(include_str!("../../examples/rounds/point.sv"));
    let b = exported(&e, "drum");
    close(props::volume(&b), 500.0 * PI / 3.0);
    close(b.faces().iter().map(|f| props::area(&b, f)).sum::<f64>(), 75.0 * PI + 25.0 * 2f64.sqrt() * PI);
    assert_eq!(kinds(&b), [("cone", 1), ("cylinder", 1), ("plane", 1)].into());
    // under the cone near its apex is material; beside it, under the old top, none
    let field = MaterialField::read(&e.sketch, ent(&e, "drum").i(), 1e-10).unwrap();
    assert!(field.side([0.0, 0.0, 9.9]) < 0.0 && field.side([3.0, 0.0, 9.5]) > 0.0);
}

/// The same chamfer under a top tilted 20° off square: the rim is an ellipse, which no ring
/// carries, so the flat is cut along the run (`brep::fillet::flat_along`) — and, the leg across the
/// top as wide as the post, every section of it ends where the axis crosses the top: the flat
/// closes onto that point (`fillet::Leg::At`), fitted with its column there standing still, and
/// the whole top is taken. The solid is `∫(10 − (ρ + x sin α) / cos α) dA` over the disc,
/// `250π (1 − 1 / (3 cos α))`.
#[test]
fn a_rim_tilted_off_square_chamfered_to_its_cylinders_radius_closes_onto_the_axis() {
    let e = solved(&tilted_post("chamfer", "chamfer(d: 5mm)"));
    let b = exported(&e, "drum");
    close(props::volume(&b), 250.0 * PI * (1.0 - 1.0 / (3.0 * 20f64.to_radians().cos())));
    assert_eq!(b.faces().len(), 3);
}

/// **A run-out** (#110): a run cut off by a face its edge ends on at a slant. The block's east side
/// leans in (its top 10 short of its foot) and its west side leans out (5 past), and only its near
/// face's south edge is rounded. The run is carried on past each end of its edge and cut off there
/// by the face it ends on, however it stands (#195). At the east end the face reaches into the
/// run's prism: the length kept at height `z` above the edge is short of 40 by `(10/24)·z`. At the
/// west end it leans away, and the run carries on past the edge's end, `(5/24)·z` at height `z`.
/// So the run takes its section's area along 40, less `(10/24 − 5/24)·z̄` of it, `z̄ = r(10 −
/// 3π)/(12 − 3π)` its centroid's height.
#[test]
fn a_run_cut_off_at_a_slant_by_the_face_it_ends_on() {
    let src = BLOCK.replace("fix((40, 24)) b2", "fix((30, 24)) b2").replace("fix((0, 24)) b3", "fix((-5, 24)) b3");
    let e = solved(&format!("{src}block.near round(r: 2mm) block.south\n"));
    assert_eq!(lowered(&e), (1, 1));
    let b = exported(&e, "block");
    let (area, zbar) = spandrel(2.0);
    let want = (40.0 + 35.0) / 2.0 * 24.0 * 12.0 - area * 40.0 + (10.0 - 5.0) / 24.0 * zbar * area;
    close(props::volume(&b), want);
    // running out flush into the west face, it leaves no sliver of the near face there
    assert_eq!(kinds(&b), [("cylinder", 1), ("plane", 6)].into());
    // the app builds a solid about its own origin (`cad::recipe_about`): the planes the run is kept
    // behind move with the rest (a cut's volume cannot tell, its prism past a face cutting air)
    let recipe = gcs_core::solid::cad::recipe(&e.sketch, ent(&e, "block").i()).unwrap();
    let by = [5.0, 7.0, 11.0];
    let planes = |r: &gcs_core::brep::recipe::Recipe| -> Vec<[f64; 3]> {
        r.nodes.iter().filter_map(|n| match &n.node { gcs_core::brep::recipe::Node::Lowered(l) => Some(l), _ => None })
            .flat_map(|l| &l.pieces).flat_map(|p| &p.within).map(|&(at, _)| at).collect()
    };
    let about = gcs_core::solid::cad::recipe_about(&e.sketch, ent(&e, "block").i(), by).unwrap();
    let (before, after) = (planes(&recipe), planes(&about));
    assert_eq!(before.len(), 2);
    assert!(before.iter().zip(&after).all(|(p, q)| (0..3).all(|k| (p[k] - by[k] - q[k]).abs() < 1e-12)));
}

/// The leaning block's whole near rim: each of the four runs cut off at a slant where it meets the
/// next side, and the runs unioned at the corners (mitres). Held to the field by the gate; its
/// volume between the block's and the block's less every run's whole prism.
#[test]
fn a_leaning_rim_runs_out_at_every_corner() {
    let src = BLOCK.replace("fix((40, 24)) b2", "fix((30, 24)) b2");
    let e = solved(&format!("{src}block.near round(r: 2mm) block\n"));
    assert_eq!(lowered(&e), (4, 4));
    let b = exported(&e, "block");
    let (r, rim) = (2.0, 40.0 + 26.0 + 30.0 + 24.0);
    let whole = (40.0 + 30.0) / 2.0 * 24.0 * 12.0;
    let v = props::volume(&b);
    assert!(v < whole && v > whole - square_run(r) * rim, "{v}");
    assert_eq!(kinds(&b), [("cylinder", 4), ("plane", 6)].into());
}

/// **Corners not square** (#218's 3): the leaning block rounded all over. Where its leaning side
/// meets the top and the bottom, three faces meet at a slant; the ball touching all three stands
/// `r` from each (a 3×3 solve), and its cell — the trihedron cut by the three sections through it
/// square to the edges — less the ball is the corner's piece, each run cut short at its section
/// there. The body is the shrunk prism grown by the ball (Steiner): `V + S r + r² Σ L(π − θ)/2 +
/// 4πr³/3` over the prism of the trapezoid inset by `r`, `h − 2r` deep.
#[test]
fn a_leaning_block_rounded_all_over_is_steiners_exactly() {
    let src = BLOCK.replace("fix((40, 24)) b2", "fix((30, 24)) b2");
    let e = solved(&format!("{src}round(r: 2mm) block\n"));
    let b = exported(&e, "block");
    let r = 2.0;
    // the east side `24x + 10z = 960` moved in by `r` (its normal 26 long), the others square
    let east = |z: f64| (960.0 - 26.0 * r - 10.0 * z) / 24.0;
    let (lo, hi) = (r, 24.0 - r);
    let (bottom, top) = (east(lo) - r, east(hi) - r);
    let area = (bottom + top) / 2.0 * (hi - lo);
    let slant = ((bottom - top).powi(2) + (hi - lo).powi(2)).sqrt();
    let (perimeter, h) = (bottom + top + (hi - lo) + slant, 12.0 - 2.0 * r);
    close(props::volume(&b), steiner(area, perimeter, h, r));
    assert_eq!(kinds(&b), [("cylinder", 12), ("plane", 6), ("sphere", 8)].into());
}

/// Of two discs of radii `a` and `b`, centres `d` apart, the lens they share.
pub(crate) fn lens(a: f64, b: f64, d: f64) -> f64 {
    let half = |a: f64, b: f64| ((d * d + a * a - b * b) / (2.0 * d * a)).acos();
    a * a * half(a, b) + b * b * half(b, a)
        - 0.5 * ((-d + a + b) * (d + a - b) * (d - a + b) * (d + a + b)).sqrt()
}

/// Of two discs of radii `a` and `b`, centres `d` apart, the fill a ball of radius `r` outside
/// both leaves at one of the cusps where their circles cross: the triangle of the three centres
/// less each disc's sector in it, the half lens in it counted once.
fn cusp_fill(a: f64, b: f64, d: f64, r: f64) -> f64 {
    let (sa, sb) = (a + r, b + r);
    let alpha = ((d * d + sa * sa - sb * sb) / (2.0 * d * sa)).acos();
    let beta = ((d * d + sb * sb - sa * sa) / (2.0 * d * sb)).acos();
    let gamma = PI - alpha - beta;
    let triangle = 0.5 * d * sa * alpha.sin();
    triangle - 0.5 * (a * a * alpha + b * b * beta + r * r * gamma) + lens(a, b, d) / 2.0
}

/// **A round between two curved faces** (#218's 5), `twin.sv`: two parallel rods overlapping,
/// made one, the two straight seams where their walls meet filled. In the section both walls are
/// circles, and the ball stands where the two circles grown by `r` meet: each seam's fill a prism
/// of two arcs and the ball's.
#[test]
fn a_seam_between_two_rods_is_filled_exactly() {
    let e = solved(include_str!("../../examples/rounds/twin.sv"));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "bar");
    let (big, small, d, r) = (10.0, 8.0, 14.0, 2.0);
    let section = PI * (big * big + small * small) - lens(big, small, d) + 2.0 * cusp_fill(big, small, d, r);
    close(props::volume(&b), section * 40.0);
    // (the union leaves the caps in pieces)
    assert_eq!(kinds(&b).keys().copied().collect::<Vec<_>>(), ["cylinder", "plane"]);
}

/// The same rods as two bores through a block, overlapping: the cusps where the bores' walls meet
/// are convex, so the same word rounds them away — the ball within the material, outside both
/// bores.
#[test]
fn a_cusp_between_two_bores_is_rounded_away() {
    let e = solved("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round)\nin std.front {\n\
        a := point\nb := point\nc := point\nd := point\n\
        fix((-20, -20)) a\nfix((30, -20)) b\nfix((30, 20)) c\nfix((-20, 20)) d\n\
        (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close\n\
        c1 := point\nc2 := point\nfix((0, 0)) c1\nfix((14, 0)) c2\n\
        big := circle(center: c1) hint(r: 10)\nsmall := circle(center: c2) hint(r: 8)\n\
        radius(10mm) big\nradius(8mm) small\n}\n\
        block := solid(std.solids.Prism(face(ab, bc, cd, da), from: 0mm, to: 40mm))\n\
        left := solid(std.solids.Prism(face(big), from: 0mm, to: 40mm))\nright := solid(std.solids.Prism(face(small), from: 0mm, to: 40mm))\n\
        left cut block\nright cut block\nblock.right.small round(r: 2mm) block.left.big\n");
    let b = exported(&e, "block");
    // at each cusp the material outside both bores that the ball cannot reach: the same figure
    // as the twin bar's fill
    let (big, small, d, r) = (10.0, 8.0, 14.0, 2.0);
    let bores = PI * (big * big + small * small) - lens(big, small, d);
    close(props::volume(&b), (50.0 * 40.0 - bores - 2.0 * cusp_fill(big, small, d, r)) * 40.0);
}

/// **A flat between two curved faces** (#218's 5): the twin bar's seams chamfered. With equal legs
/// the flat's sum of distances from the two walls is one from their axes, `|q − c₁| + |q − c₂| =
/// 10 + 8 + 1`: an ellipse whose foci are the rods' centres (`corners::between_circles`), a prism
/// over a rational quadratic. Each cusp's fill is bounded by the big rod's arc from the cusp to the
/// flat's end on it, the ellipse's arc and the small rod's back to the cusp: its area by Green's
/// theorem over the three, each in closed form.
#[test]
fn a_chamfer_between_two_rods_is_an_ellipse() {
    let src = include_str!("../../examples/rounds/twin.sv").replace("use std.rounds (round)", "use std.rounds (chamfer)")
        .replace("bar.right.small round(r: r) bar.left.big", "bar.right.small chamfer(d: 1mm) bar.left.big");
    let e = solved(&src);
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "bar");
    let (big, small, d, leg) = (10.0_f64, 8.0_f64, 14.0_f64, 1.0_f64);
    // where a circle about the origin of radius `ra` crosses one about (d, 0) of radius `rb`,
    // above the axis
    let crossing = |ra: f64, rb: f64| { let x = (ra * ra - rb * rb + d * d) / (2.0 * d); [x, (ra * ra - x * x).sqrt()] };
    let (cusp, p0, p2) = (crossing(big, small), crossing(big, small + leg), crossing(big + leg, small));
    // `½∮(x dz − z dx)` along an arc about (cx, 0) from angle θ₁ to θ₂, and along the ellipse
    // `(d/2 + a cos t, b sin t)` from t₁ to t₂
    let circle = |cx: f64, r: f64, t1: f64, t2: f64| 0.5 * r * (cx * (t2.sin() - t1.sin()) + r * (t2 - t1));
    let a = (big + small + leg) / 2.0;
    let bb = (a * a - d * d / 4.0).sqrt();
    let ellipse = |t1: f64, t2: f64| 0.5 * (d / 2.0 * bb * (t2.sin() - t1.sin()) + a * bb * (t2 - t1));
    let angle = |p: [f64; 2], cx: f64| p[1].atan2(p[0] - cx);
    let param = |p: [f64; 2]| (p[1] / bb).atan2((p[0] - d / 2.0) / a);
    let fill = (circle(0.0, big, angle(cusp, 0.0), angle(p0, 0.0)) + ellipse(param(p0), param(p2))
        + circle(d, small, angle(p2, d), angle(cusp, d))).abs();
    let section = PI * (big * big + small * small) - lens(big, small, d) + 2.0 * fill;
    close(props::volume(&b), section * 40.0);
}

/// The same flat in a region's meridian: a lens, two balls of radius 10 about (0, 0, ±6), its rim
/// chamfered by `std.rounds.Chamfered` with equal legs. The flat is `|q − c₁| + |q − c₂| ≤ 19`, a
/// spheroid with the balls' centres its foci (semi-axes 9.5 and √54.25), a conic in the meridian:
/// the lens is the spheroid out to where it meets each ball (`z₀ = 19/24`), the balls beyond.
#[test]
fn a_lenss_rim_chamfered_is_a_spheroid() {
    let e = solved("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\nuse std.rounds\nc1 := point hint((0, 0, -6))\nfix((0, 0, -6)) c1\n\
        c2 := point hint((0, 0, 6))\nfix((0, 0, 6)) c2\n\
        a := std.sets.Ball(c1, r: 10mm)\nb := std.sets.Ball(c2, r: 10mm)\n\
        both := { p |\n  p in a\n  p in b\n  p in std.rounds.Chamfered(a, b, la: 1mm, lb: 1mm)\n}\n\
        lens := solid(both)\n");
    let b = exported(&e, "lens");
    let z0: f64 = 19.0 / 24.0;
    let spheroid = 54.25 * (z0 - z0.powi(3) / (3.0 * 90.25));
    let ball = |z: f64| 100.0 * z - (z + 6.0).powi(3) / 3.0;
    close(props::volume(&b), 2.0 * PI * (spheroid + ball(4.0) - ball(z0)));
}

/// **A ring beside a torus** (#218's 5): a torus (tube 4 about a circle of 10) half sunk in a slab,
/// filled where it leaves the slab's top. In each meridian the torus is its tube's circle, so each
/// edge's fill is turned exactly — a torus face — not rolled: the section beside a cylinder lying
/// on a plane (`beside_cylinder`), turned about the axis at the outer edge and mirrored at the inner
/// one, their centroids `10 ± ρ̄`, so both together are the section turned at 10 twice (Pappus).
#[test]
fn a_torus_on_a_slab_is_filled_by_rings() {
    let e = solved("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round)\nin std.top {\n\
        a := point\nb := point\nc := point\nd := point\n\
        fix((-20, -20)) a\nfix((20, -20)) b\nfix((20, 20)) c\nfix((-20, 20)) d\n\
        (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close\n}\n\
        in std.front {\n  o := point\n  fix((10, 0)) o\n  k := circle(center: o) hint(r: 4)\n  radius(4mm) k\n\
        \x20 lo := point\n  hi := point\n  fix((0, -5)) lo\n  fix((0, 5)) hi\n  spine := line(lo, hi)\n}\n\
        slab := solid(std.solids.Prism(face(ab, bc, cd, da), from: -20mm, to: 0mm))\n\
        tube := solid(std.solids.Revolution(face(k), about: spine))\n\
        body := solid(slab)\ntube union body\nbody.tube round(r: 1mm) body.slab\n");
    let (built, _) = lowered(&e);
    assert!(built >= 1);
    let b = exported(&e, "body");
    assert!(kinds(&b).get("torus").is_some_and(|&n| n >= 3), "{:?}", kinds(&b));
    let want = 40.0 * 40.0 * 20.0 + PI * 16.0 * 2.0 * PI * 10.0 / 2.0 + 2.0 * 2.0 * PI * 10.0 * beside_cylinder(4.0, 1.0);
    close(props::volume(&b), want);
}

/// **What no rational curve holds stays the field's**: the twin bar's seams cut by a flat of
/// unequal legs. Between two circles its sum of distances is then a Cartesian oval — a quartic of
/// genus one, which no rational curve parametrises — so the export is refused, naming why, and the
/// field still reads it.
#[test]
fn a_flat_no_rational_curve_holds_is_refused_by_name() {
    let src = include_str!("../../examples/rounds/twin.sv").replace("use std.rounds (round)", "use std.rounds")
        .replace("bar.right.small round(r: r) bar.left.big", "A bevel(la, lb) B := {\n\
            \x20 repeat a in A {\n    others := { b | b in B.faces; b != a }\n    repeat b in others {\n\
            \x20       fill := std.rounds.FlatFill(a, b, la: la, lb: lb)\n        filled := solid(fill)\n        filled union A.body\n\
            \x20   }\n  }\n}\nbar.right.small bevel(la: 1mm, lb: 2mm) bar.left.big");
    let e = solved(&src);
    let body = ent(&e, "bar").i();
    let refusal = refused(&e, "bar");
    assert!(refusal.contains("a Cartesian oval, which no rational curve holds"), "{refusal}");
    let field = MaterialField::read(&e.sketch, body, 1e-10).unwrap();
    // (the front plane's normal, toward the viewer, is −y: the bar stands at y in (−40, 0))
    assert!(field.side([0.0, -20.0, 0.0]) < 0.0 && field.side([7.0, -20.0, 20.0]) > 0.0);
}

/// **A chamfer beside a curved face** (#218's 6): `rail.sv`'s fills chamfered instead. In the
/// section the rod is a circle about `c` on the plate's top, and the flat — `d_rod + d_top = d` —
/// is the conic `(ρ − 6) + ρ sin θ = d` about `c`, from the top `d` out along it to the rod `d` up:
/// `ρ(θ) = (6 + d)/(1 + sin θ)` for `0 ≤ θ ≤ asin(d/6)`, its area beside the rod `∫ (ρ² − 36)/2 dθ`
/// in closed form (`t = tan(θ/2)`, `∫ dθ/(1 + sin θ)² = −2/u + 2/u² − 4/(3u³)` with `u = 1 + t`).
/// Built as a prism over a rational quadratic, an extrusion face.
#[test]
fn a_chamfer_beside_a_rod_is_a_conic_prism() {
    let src = include_str!("../../examples/rounds/rail.sv").replace("use std.rounds (round)", "use std.rounds (round, chamfer)")
        .replace("rail.rod round(r: r) rail.plate", "rail.rod chamfer(d: 2mm) rail.plate");
    let e = solved(&src);
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "rail");
    let (r, d): (f64, f64) = (6.0, 2.0);
    let end = (d / r).asin();
    let anti = |theta: f64| {
        let u = 1.0 + (theta / 2.0).tan();
        -2.0 / u + 2.0 / (u * u) - 4.0 / (3.0 * u * u * u)
    };
    let area = 0.5 * (r + d) * (r + d) * (anti(end) - anti(0.0)) - 0.5 * r * r * end;
    close(props::volume(&b), 60.0 * 10.0 * 40.0 + PI * r * r / 2.0 * 40.0 + 2.0 * 40.0 * area);
    assert_eq!(kinds(&b).get("extrusion"), Some(&2), "{:?}", kinds(&b));
}

/// Over the section a round of radius `r` takes beside a square corner, `∫ f(u, h) du`: `u` the
/// depth in from one face, `h` the section's height there (`f` the integrand per `du`, its height
/// in it). `u = r(1 − cos t)` makes it smooth for Simpson, to roundoff at a few thousand steps.
fn over_round(r: f64, f: impl Fn(f64, f64) -> f64) -> f64 {
    crate::brep::simpson(0.0, PI / 2.0, 4000, |t: f64| f(r * (1.0 - t.cos()), r - r * t.sin()) * r * t.sin())
}

/// Steiner's formula for a prism of `area`, `perimeter` and depth `h`, convex, grown by a ball of
/// radius `r`: `A h + (2A + p h) r + π r² (h + p/2) + 4πr³/3`.
fn steiner(area: f64, perimeter: f64, h: f64, r: f64) -> f64 {
    area * h + (2.0 * area + perimeter * h) * r + PI * r * r * (h + perimeter / 2.0) + 4.0 * PI * r * r * r / 3.0
}

/// `dshaft.sv` with `round(r: r) shaft` in place of its round all over.
fn dshaft(round: &str) -> Elaborated {
    let src = include_str!("../../examples/rounds/dshaft.sv");
    assert!(src.contains("round(r: r) shaft\n"));
    solved(&src.replace("round(r: r) shaft\n", &format!("{round}\n")))
}

/// **A run cut off by a curved face** (#218's 2, #110), `post.sv`: the plate's top edge along its
/// near side runs into the post standing there, whose axis the edge passes through. Each run is
/// carried on into the post and kept outside its wall: at depth `u` in from the side, the run's
/// section stands `30 − √(64 − u²)` long, so it takes `∫ h(u) (30 − √(64 − u²)) du` over the round's
/// section (`h` its height at `u`; `u = r(1 − cos t)` makes it smooth for Simpson).
#[test]
fn a_run_cut_off_by_a_post_it_runs_into() {
    let e = solved(include_str!("../../examples/rounds/post.sv"));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "stand");
    let (r, big) = (2.0, 8.0);
    let run = over_round(r, |u, h| h * (30.0 - (big * big - u * u).sqrt()));
    let want = 60.0 * 40.0 * 10.0 + PI * big * big * 30.0 - PI * big * big / 2.0 * 10.0 - 2.0 * run;
    close(props::volume(&b), want);
    // the app builds a solid about its own origin (`cad::recipe_about`): the post's wall the runs are
    // cut off by moves with the rest
    let recipe = gcs_core::solid::cad::recipe(&e.sketch, ent(&e, "stand").i()).unwrap();
    let by = [5.0, 7.0, 11.0];
    let walls = |r: &gcs_core::brep::recipe::Recipe| -> Vec<[f64; 3]> {
        r.nodes.iter().filter_map(|n| match &n.node { gcs_core::brep::recipe::Node::Lowered(l) => Some(l), _ => None })
            .flat_map(|l| &l.pieces).flat_map(|p| &p.kept).map(|(face, _)| face.frame().o).collect()
    };
    let about = gcs_core::solid::cad::recipe_about(&e.sketch, ent(&e, "stand").i(), by).unwrap();
    let (before, after) = (walls(&recipe), walls(&about));
    assert_eq!(before.len(), 2);
    assert!(before.iter().zip(&after).all(|(p, q)| (0..3).all(|k| (p[k] - by[k] - q[k]).abs() < 1e-12)));
}

/// **A crease a slot cuts across** (#881), `bracket.sv`: the round where a foot meets a plate,
/// the edge cut in three by two slots through the foot, each reaching into the plate's base. The
/// runs either side of a slot end on its two square sides, facing each other: within the ends of
/// every run at once is within none, so the field read nothing and refused the build. A point is
/// read against the run nearest it (`conditions::ends`): each run filled up to the slot's walls,
/// the closed form's volume — the bracket less the slots (7 deep in the plate, 6 in the foot)
/// and the round's section `(1 − π/4) r²` along the three runs, `6.3 + 20.6 + 6.3`.
#[test]
fn a_round_a_slot_cuts_ends_on_the_slots_sides() {
    let src = include_str!("../../examples/rounds/bracket.sv");
    let e = solved(src);
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "bracket.body");
    let (half, r) = (PI * 1.7 * 1.7 / 2.0, 3.0);
    let slot = (half + 3.4) * 7.0 + (16.0 * 3.4 + half) * 6.0;
    let round = (1.0 - PI / 4.0) * r * r * (6.3 + 20.6 + 6.3);
    close(props::volume(&b), 6.0 * 40.0 * 60.0 + 22.0 * 40.0 * 6.0 - 2.0 * slot + round);
    // the field fills the round beside each run, and leaves each slot open above the foot
    let field = MaterialField::read(&e.sketch, ent(&e, "bracket.body").i(), 1e-10).unwrap();
    for y in [-17.9, 0.0, 17.9] {
        assert!(field.side([7.0, y, 6.2]) < 0.0, "no round at y = {y}");
    }
    for y in [-12.0, 12.0] {
        assert!(field.side([7.0, y, 6.2]) > 0.0, "the slot at y = {y} filled");
    }
    // starting at 7.5 the slots reach 0.2 into the plate, and each run ends on a slot's round end
    // instead, carried on into it and kept outside it: the runs all end alike, read as before; and a
    // round of 3 reaches past the middle of that round end, where the slot goes on 3.4 wide, and hung
    // over it by 1.6 mm² in all, so it is refused (#1915)
    let src = src.replace("start := 5mm", "start := 7.5mm");
    let e = solved(&src.replace("r := 3mm", "r := 1.5mm"));
    assert_eq!(lowered(&e).0, 1);
    exported(&e, "bracket.body");
    let why = crate::common::rounds::refused(&solved(&src), "bracket.body");
    assert!(why.contains("than `foot.body.near` can hold: `foot.body.near` ends at its edge with"), "{why}");
}

/// `bracket.sv` with `cut` spliced in before its round, its slots left out.
fn bracket_cut_by(cut: &str) -> String {
    let src = include_str!("../../examples/rounds/bracket.sv");
    let slots = src.find("  // a slot along the foot").unwrap();
    let round = src.find("  body.foot round").unwrap();
    format!("{}{cut}{}", &src[..slots], &src[round..])
}

/// A refusal deep in an export (#881) is said at the document's statement that made the solid it
/// names: a round's piece, at its round (`program::refusal_site`), not by its path through
/// `std.rounds`' words (`b.#26.u0.#….filled`).  A short slot across the crease, along it, ends
/// each run on one of its round ends, which its section reaches past — into the slot between
/// them, where neither run's end is the other's — which no construction builds yet.
#[test]
fn a_refused_rounds_piece_is_said_at_its_round() {
    let src = bracket_cut_by("  slot := Block(x0: 5.5mm, x1: 6.5mm, y0: -1mm, y1: 1mm, z0: -1mm, z1: 7mm)\n  \
        slot.body cut body\n  \
        near := Post(x: 6mm, y: -1mm, d: 1mm, z0: -1mm, z1: 7mm)\n  near.body cut body\n  \
        far := Post(x: 6mm, y: 1mm, d: 1mm, z0: -1mm, z1: 7mm)\n  far.body cut body\n");
    let e = solved(&src);
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let why = export::exact(&e.sketch, ent(&e, "bracket.body").i(), None, None, &say).err().expect("refused").message;
    assert!(why.contains("a run its curved end does not cut off"), "{why}");
    let (span, _) = gcs_core::program::refusal_site(&e.sketch, &e.map, &e.program, &why).expect("placed");
    let (line, _) = gcs_core::syntax::line_col(e.program.text(), span.lo);
    assert_eq!(src.lines().nth(line as usize - 1).map(str::trim), Some("body.foot round(r: r) body.plate"));
    // a message naming no solid is placed nowhere
    assert!(gcs_core::program::refusal_site(&e.sketch, &e.map, &e.program, "nothing named").is_none());
}

/// **A run a curved face cuts across, its section passing it by** (#904 A8): a pin 1 across
/// through the crease of `bracket.sv` (no slots) cuts the edge in two, and only the section's
/// lines within half a unit of the plate's face meet the pin.  Each run ends on the pin alone,
/// so the two are one run over the whole edge, kept outside the pin's surface — what the field
/// reads, each point within the ends of the run nearest it: the bracket and the round's section
/// along its 40, less the pin through the body (whole in the foot, half above it) and the chord
/// `2√(¼ − u²)` it takes of the round at depth `u` from the plate's face over the section's height
/// `h(u) = 3 − √(6u − u²)` there (`u = ½ sin² φ` makes it smooth for Simpson).
#[test]
fn a_run_a_pin_cuts_across_is_one_run_kept_outside_it() {
    let e = solved(&bracket_cut_by("  pin := Post(x: 6mm, y: 0mm, d: 1mm, z0: -1mm, z1: 7mm)\n  pin.body cut body\n"));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "bracket.body");
    let r = 3.0;
    let taken = crate::brep::simpson(0.0, PI / 2.0, 4000, |phi: f64| {
        let (s, c) = (phi.sin(), phi.cos());
        let u = 0.5 * s * s;
        let chord = 2.0 * c * (0.5 * (0.5 + u)).sqrt();
        let h = r - s * (0.5 * (6.0 - u)).sqrt();
        chord * h * s * c
    });
    let pin = PI * 0.25 * (6.0 + 0.5);
    close(props::volume(&b), 6.0 * 40.0 * 60.0 + 22.0 * 40.0 * 6.0 + (1.0 - PI / 4.0) * r * r * 40.0 - pin - taken);
}

/// **A round between cylinders on skew axes** (#904 A8): a boss about a line square to a case's
/// axis and 15.63 off it, wider than the case reaches past it, so its end stands out of the case
/// in a sliver, and a bore through the boss breaking out of the case's skin in front of that end.
/// The round is a ball rolled along the saddle where the two cylinders meet, and a run along each
/// straight edge where the boss's end meets the case — two, the bore cutting across between them
/// and only some of the section's lines meeting it, so one run kept outside the bore.  Built, and
/// held to the field by the gate; each of its parts adds to the body.
#[test]
fn a_round_between_cylinders_on_skew_axes_is_built() {
    let doc = |round: &str| format!("unit mm\nuse std\nuse std.sets\nuse std.solids (cut, union)\n\
        use std.rounds (round)\n\
        o := point\nfix((0mm, 0mm, 0mm)) o\nyb := point\nfix((0mm, 10mm, 0mm)) yb\n\
        construction axis_y := line(o, yb)\n\
        foot := point\nfix((0mm, 0mm, -15.63mm)) foot\ntip := point\nfix((-10mm, 0mm, -15.63mm)) tip\n\
        construction pin := line(foot, tip)\n\
        case_set := {{ q | q in std.sets.Cylinder(axis_y, r: 41mm)\n    \
            o distance(in: (-40mm, 40mm), along: axis_y) q }}\n\
        construction case_outer := solid(case_set)\n\
        boss_set := {{ q | q in std.sets.Cylinder(pin, r: 28mm)\n    \
            foot distance(in: (6mm, 60mm), along: pin) q }}\n\
        construction boss := solid(boss_set)\n\
        bore_set := {{ q | q in std.sets.Cylinder(pin, r: 25.5mm)\n    \
            foot distance(in: (5mm, 57mm), along: pin) q }}\n\
        construction bore := solid(bore_set)\n\
        part := solid(case_outer)\nboss union part\nbore cut part\n{round}\n");
    let volume = |round: &str| props::volume(&exported(&solved(&doc(round)), "part"));
    let all = volume("part.boss round(r: 4mm) part.case_outer");
    let saddle = volume("rest := { f | f in part.boss.faces; f != part.boss.boss_set }\n\
        rest round(r: 4mm) part.case_outer");
    let bare = volume("");
    assert!(bare < saddle && saddle < all, "{bare} {saddle} {all}");
}

/// The same within a curved face: a D-shaped shaft (a round of 10 about its axis with a flat 6
/// from it), the flat's top edge rounded. The run ends on the round at both ends, from inside:
/// carried on out of the shaft past its wall and kept within it. At depth `u` in from the flat its
/// section is the chord `2√(100 − (6 − u)²)` long.
#[test]
fn a_run_cut_off_at_both_ends_by_the_round_it_lies_within() {
    let e = dshaft("shaft.near round(r: r) shaft.flat");
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "shaft");
    let (r, big, c): (f64, f64, f64) = (2.0, 10.0, 6.0);
    let run = over_round(r, |u, h| h * 2.0 * (big * big - (c - u) * (c - u)).sqrt());
    close(props::volume(&b), (PI * big * big - segment(big, c).0) * 20.0 - run);
}

/// **A ring's stretch cut off by a plane at its end** (#218's 2): the D-shaped shaft's top rim
/// rounded — round its round, from one end of the flat to the other. The flat is no plane through
/// the axis, so the stretch is carried on round past each end and kept within the flat. A point
/// of the section `ρ = 10 − u` from the axis is kept over the turn where `ρ cos θ <= 6`, `2π −
/// 2 acos(6/ρ)` of it: the section turned through that much at each radius.
#[test]
fn a_rings_stretch_cut_off_by_a_flat_at_its_ends() {
    let e = dshaft("shaft.near round(r: r) shaft.rim");
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "shaft");
    let (r, big, c): (f64, f64, f64) = (2.0, 10.0, 6.0);
    let ring = over_round(r, |u, h| h * (big - u) * (2.0 * PI - 2.0 * (c / (big - u)).acos()));
    close(props::volume(&b), (PI * big * big - segment(big, c).0) * 20.0 - ring);
}

/// **Corners where a curved face meets two planes** (#218's 4), `dshaft.sv`: the D-shaped shaft
/// rounded all over. At each of its four corners its flat, its round and a cap meet; the ball touching all three
/// stands where Newton's steps put it, and its cell is the cell over the three surfaces — a patch of
/// the round among them — the flat's runs, the rims' rings and the seams' runs each cut short at
/// its section there. The D is convex, so the body is the D shrunk by `r`, `h − 2r` deep, grown by
/// the ball (Steiner, as for a polygon): `A h + (2A + p h) r + π r² (h + p/2) + 4πr³/3`.
#[test]
fn a_d_shaft_rounded_all_over_is_steiners_exactly() {
    let e = solved(include_str!("../../examples/rounds/dshaft.sv"));
    let b = exported(&e, "shaft");
    let r: f64 = 2.0;
    let (big, c) = (10.0 - r, 6.0 - r);
    let area = PI * big * big - segment(big, c).0;
    let perimeter = big * (2.0 * PI - 2.0 * (c / big).acos()) + 2.0 * (big * big - c * c).sqrt();
    close(props::volume(&b), steiner(area, perimeter, 20.0 - 2.0 * r, r));
}

/// **A ring's stretch cut off by a curved face** (#218's 2): the twin bar's big rod's rim at one
/// end rounded — round the rod from one cusp to the other, ending on the small rod's wall at both.
/// Carried on round into the small rod and kept outside it: a point of the section `ρ = 10 − u` from
/// the big rod's axis is kept over the turn outside the small rod's disc, all but `2 acos((ρ² + 14²
/// − 8²)/(28ρ))` of it.
#[test]
fn a_rings_stretch_cut_off_by_a_cylinder_at_its_ends() {
    let src = include_str!("../../examples/rounds/twin.sv")
        .replace("bar.right.small round(r: r) bar.left.big", "bar.left.near round(r: 1mm) bar.left.big");
    let e = solved(&src);
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "bar");
    let (r, big, small, d): (f64, f64, f64, f64) = (1.0, 10.0, 8.0, 14.0);
    let ring = over_round(r, |u, h| {
        let rho = big - u;
        h * rho * (2.0 * PI - 2.0 * ((rho * rho + d * d - small * small) / (2.0 * rho * d)).acos())
    });
    close(props::volume(&b), (PI * (big * big + small * small) - lens(big, small, d)) * 40.0 - ring);
}

/// And within a ball: a quarter of a ball of 10 (its half disc turned a quarter turn), the edge
/// where its two flats meet rounded. The edge runs through the centre from pole to pole, ending on
/// the sphere at both: the run carried on out of the ball and kept within it. At `(a, b)` from the
/// edge its section is the chord `2√(100 − a² − b²)` long; over the section's height at `a` that
/// is `[b√(A² − b²) + A² asin(b/A)]` from 0, `A² = 100 − a²`.
#[test]
fn a_run_cut_off_by_the_ball_it_lies_within() {
    let e = solved("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round)\nin std.front {\n\
        a0 := point\na1 := point\nfix((0, -10)) a0\nfix((0, 10)) a1\nspindle := line(a0, a1)\n\
        c0 := point\nfix((0, 0)) c0\nshell := arc(center: c0, start: a0, end: a1) hint(r: 10)\n\
        shut := line(a1, a0)\n}\n\
        wedge := solid(std.solids.Revolution(face(shell, shut), about: spindle, to: 90deg))\n\
        wedge.start round(r: 2mm) wedge.end\n");
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "wedge");
    let (r, big): (f64, f64) = (2.0, 10.0);
    let run = over_round(r, |a, h| {
        let aa = big * big - a * a;
        h * (aa - h * h).sqrt() + aa * (h / aa.sqrt()).asin()
    });
    close(props::volume(&b), PI * big * big * big / 3.0 - run);
    assert_eq!(kinds(&b).get("sphere"), Some(&1), "{:?}", kinds(&b));
}

/// `knob.sv` chamfered instead (#218's 6, about an axis): the root's flat between the disc's top
/// and the rod is a cone (its triangle turned, Pappus), and the neck's between the rod and the
/// ball the conic `(x − 4) + (|q − c| − 8) = d` of the meridian turned — in polar about the
/// ball's centre `ρ = (12 + d)/(1 + cos φ)` out to where it meets the rod and the ball, from the
/// ball (`ρ = 8`) or the rod (`ρ = 4 / cos φ`), whichever stands farther; turned, Pappus over
/// `∫∫ x ρ dρ dφ`.
#[test]
fn a_knobs_neck_chamfered_is_a_conic_turned() {
    let src = include_str!("../../examples/rounds/knob.sv").replace("use std.rounds (round)", "use std.rounds (chamfer)")
        .replace("knob.rod round(r: 2mm) knob.disc", "knob.rod chamfer(d: 2mm) knob.disc")
        .replace("knob.rod round(r: 1.5mm) knob.ball", "knob.rod chamfer(d: 1.5mm) knob.ball");
    let e = solved(&src);
    let b = exported(&e, "knob");
    let (rod, big, d) = (4.0, 8.0, 1.5);
    let unrounded = knob_rounded([0.0, 44.0], big, rod, 1.5)
        - root_ring(rod, 2.0) - knob_neck([0.0, 44.0], big, rod, 1.5);
    let root = 2.0 * PI * (rod + 2.0 / 3.0) * 2.0;
    let hi = |phi: f64| (big + rod + d) / (1.0 + phi.cos());
    let moment = |phi: f64, lo: f64| (hi(phi).powi(3) - lo.powi(3)) / 3.0 * phi.cos();
    // below the ball's equator: from the conic meeting the rod, through the edge, to its meeting the
    // ball
    let (from, edge, to) = (-(rod / (big + d)).acos(), -(rod / big).acos(), -((rod + d) / big).acos());
    let neck = crate::brep::simpson(from, edge, 4000, |phi| moment(phi, rod / phi.cos()))
        + crate::brep::simpson(edge, to, 4000, |phi| moment(phi, big));
    close(props::volume(&b), unrounded + root + 2.0 * PI * neck);
    assert_eq!(kinds(&b).get("cone"), Some(&1), "{:?}", kinds(&b));
}

/// **A wide rim's narrow strip** (the bored flange): a ring 8 to `R` from its axis and 6 high,
/// its outer top rim chamfered or rounded by half a millimetre. Cutting the section turned leaves
/// the top a strip half a millimetre wide `R` round, narrower than a 24-chord polygon of its
/// circle cuts inside it from `R = 32` on (`boolean::inside`, which once read the strip as the
/// hole beside it and left an edge used once). Pappus: what each takes is its section turned
/// about its centroid, `d/3` in from the rim for the flat and `z̄` for the ball's.
#[test]
fn a_wide_turned_rim_is_chamfered_and_rounded_exactly() {
    for big in [32.0, 64.0] {
        for (word, cut) in [("chamfer(d: 0.5mm)", 2.0 * PI * (big - 0.5 / 3.0) * 0.125),
                            ("round(r: 0.5mm)", 2.0 * PI * (big - spandrel(0.5).1) * spandrel(0.5).0)] {
            let e = solved(&format!("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round, chamfer)\nin std.front {{\n\
                a0 := point\na1 := point\nfix((0, 0)) a0\nfix((0, 20)) a1\nspindle := line(a0, a1)\n\
                p0 := point\np1 := point\np2 := point\np3 := point\n\
                fix((8, 0)) p0\nfix(({big}, 0)) p1\nfix(({big}, 6)) p2\nfix((8, 6)) p3\n\
                (bottom := line(p0, p1)) -> (rim := line(p1, p2)) -> (top := line(p2, p3)) -> \
                (bore := line(p3, p0)) -> close\n}}\n\
                washer := solid(std.solids.Revolution(face(bottom, rim, top, bore), about: spindle))\n\
                washer.rim {word} washer.top\n"));
            let b = exported(&e, "washer");
            close(props::volume(&b), PI * (big * big - 64.0) * 6.0 - cut);
        }
    }
}

/// A round section's area beside a square corner (`square_run`), and how far its centroid stands
/// off each face, `r(10 − 3π)/(12 − 3π)`. (Turned about an axis `R` from the corner, Pappus:
/// `common::rounds::root_ring`.)
fn spandrel(r: f64) -> (f64, f64) {
    (square_run(r), r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI))
}

/// `slot.sv`: rounds along chains of edges meeting tangent. Where a flat side goes on into a half
/// circle there is no corner, so nothing ends either round there: the boss's foot is filled along
/// its two flat sides (prisms) and round its two ends (stretches of rings, a half turn each), each
/// glued to the next at the section they share; the pocket's rim likewise, four quarter turns.
/// Pappus for the rings: the section's area along its centroid's circle, `R + z̄` from the axis.
#[test]
fn a_slots_rounds_go_on_round_its_tangent_ends() {
    let e = solved(include_str!("../../examples/rounds/slot.sv"));
    assert_eq!(lowered(&e).0, 12);
    let b = exported(&e, "part");
    let (foot, rim) = (square_run(2.0), square_run(1.0));
    let boss = (18.0 * 12.0 + PI * 36.0) * 8.0;
    let pocket = (20.0 * 16.0 - 4.0 * (16.0 - 4.0 * PI)) * 6.0;
    let want = 80.0 * 50.0 * 10.0 + boss - pocket + foot * 2.0 * 18.0 + root_ring(6.0, 2.0)
        - rim * (2.0 * 12.0 + 2.0 * 8.0) - root_ring(4.0, 1.0);
    close(props::volume(&b), want);
    assert_eq!(kinds(&b).get("torus"), Some(&6));
}

/// `notch.sv`'s outline walked anticlockwise, each arc as its centre, its radius, the angle it
/// starts at and its signed turn (a concave one's clockwise): the ends' arcs of 15, the waists'
/// of 30 and the notches' fillets of 4, each fillet's centre `30 − 4` from its arcs' centres.
fn notch_outline() -> Vec<([f64; 2], f64, f64, f64)> {
    let f = 36.0 - (26.0_f64 * 26.0 - 9.0).sqrt();
    let angle = |c: [f64; 2], p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
    // from `p` to `q` about `c`, anticlockwise where it is convex, else clockwise
    let arc = |c: [f64; 2], r: f64, p: [f64; 2], q: [f64; 2], convex: bool| {
        let (a, b) = (angle(c, p), angle(c, q));
        (c, r, a, if convex { (b - a).rem_euclid(2.0 * PI) } else { -(a - b).rem_euclid(2.0 * PI) })
    };
    // where a fillet (about `(0, fy)`) meets the waist's arc about `c`: on the line through both
    // centres, 30 from `c`
    let meet = |c: [f64; 2], fy: f64| { let k = 30.0 / 26.0; [c[0] * (1.0 - k), c[1] + k * (fy - c[1])] };
    let (t1, t2) = (meet([3.0, 36.0], f), meet([-3.0, 36.0], f));
    let (t3, t4) = (meet([-3.0, -36.0], -f), meet([3.0, -36.0], -f));
    let (ne, nw, sw, se) = ([15.0, 12.0], [-15.0, 12.0], [-15.0, -12.0], [15.0, -12.0]);
    vec![
        arc([24.0, 0.0], 15.0, se, ne, true), arc([-3.0, 36.0], 30.0, ne, t2, false),
        arc([0.0, f], 4.0, t2, t1, false), arc([3.0, 36.0], 30.0, t1, nw, false),
        arc([-24.0, 0.0], 15.0, nw, sw, true), arc([3.0, -36.0], 30.0, sw, t4, false),
        arc([0.0, -f], 4.0, t4, t3, false), arc([-3.0, -36.0], 30.0, t3, se, false),
    ]
}

/// The volume of `notch.sv`'s plate, `depth` deep and drafted by `draft`, its far rim rounded by
/// `r`. The outline's area `A` and perimeter `P` (Green over its arcs), drawn in by `s` at the
/// ordinate `s / tan θ`: `A − P s + π s²` (Steiner: its turn is a whole one), integrated over the
/// depth. Less the round's: at the far rim the material's angle is a right angle and the draft, the
/// same section beside every arc, its area `a` (the ball's kite less its sector) and its centroid
/// `δ` in from the rim; turned about each arc's axis at `R ∓ (s + δ)` (a convex arc's `−`), Pappus,
/// it takes `a (P − 2π (s + δ))` over the eight.
fn notch(depth: f64, draft: f64, r: f64) -> f64 {
    let arcs = notch_outline();
    let turn: f64 = arcs.iter().map(|&(_, _, _, phi)| phi).sum();
    assert!((turn - 2.0 * PI).abs() < 1e-12, "the outline turns {turn}");
    let area: f64 = arcs.iter().map(|&([cx, cy], radius, a, phi)| {
        let b = a + phi;
        0.5 * (radius * cx * (b.sin() - a.sin()) - radius * cy * (b.cos() - a.cos()) + radius * radius * phi)
    }).sum();
    let perimeter: f64 = arcs.iter().map(|&(_, radius, _, phi)| radius * phi.abs()).sum();
    let t = draft.tan();
    let prism = area * depth - perimeter * t * depth * depth / 2.0 + PI * t * t * depth.powi(3) / 3.0;
    // the section in the meridian, by its reach `u` in along the far face from the rim: the wall
    // leans out by the draft, so the bisector of the material's angle `α` is `α/2` from the face,
    // the ball's centre `r / sin(α/2)` out along it and its touches `r / tan(α/2)` from the rim
    let alpha = 0.5 * PI + draft;
    let (half, beta) = (0.5 * alpha, PI - alpha);
    let along = r / half.tan();
    let centre = half.cos() * r / half.sin();
    let kite = (r * along, (along - along * draft.sin() + 2.0 * centre) / 6.0);
    let sector = (0.5 * r * r * beta, centre - half.cos() * 4.0 * r * (0.5 * beta).sin() / (3.0 * beta));
    let a = kite.0 - sector.0;
    let delta = (kite.0 * kite.1 - sector.0 * sector.1) / a;
    prism - a * (perimeter - 2.0 * PI * (depth * t + delta))
}

/// `notch.sv`: a round across tangent seams between arcs on a drafted prism (#574). Each side is a
/// cone, so the far rim is eight stretches of rings, each going on from the next across a seam —
/// concave into concave at the notches' roots, convex into concave at the ends — glued at the
/// section they share. Unioned, two tori tangent along that section's circle were a trace too
/// shallow to follow, refused at some drafts and radii and not others (the top notch's seam and not
/// its mirror image). Every draft and radius the issue found refused, undrafted too: the closed
/// form's volume to 1e-9.
#[test]
fn a_round_across_seams_between_arcs_on_a_drafted_prism_is_glued() {
    let src = include_str!("../../examples/rounds/notch.sv");
    for (draft, r) in [(3.0_f64, 1.0), (0.0, 1.0), (1.0, 1.0), (6.0, 0.5), (6.0, 1.5), (7.0, 1.0)] {
        // undrafted, the plate is a plain prism
        let (word, drafted) = if draft > 0.0 { ("Drafted", format!(", draft: {draft}deg")) }
            else { ("Prism", String::new()) };
        assert!(src.contains("std.solids.Drafted(outline, from: -5mm, to: 0, draft: 3deg)"));
        let text = src.replace("std.solids.Drafted(", &format!("std.solids.{word}("))
            .replace(", draft: 3deg", &drafted)
            .replace("round(r: 1mm)", &format!("round(r: {r}mm)"));
        let e = solved(&text);
        let b = exported(&e, "body");
        let got = props::volume(&b);
        let want = notch(5.0, draft.to_radians(), r);
        assert!((got - want).abs() <= 1e-9 * want, "{draft}°, r {r}: {got} against {want}");
        assert_eq!(kinds(&b).get("torus"), Some(&8), "{draft}°, r {r}");
    }
}

/// `pad.sv`: the boss's root a ring, two of the plate's near edges each a run cut off flush at the
/// plate's sides, and the bore drilled through after — the rounds read the faces the body has
/// before it.
#[test]
fn the_pads_rounds_are_built_exactly() {
    let e = solved(include_str!("../../examples/rounds/pad.sv"));
    // the app's exact solid, built about the pad's own origin (its first corner, off the world's):
    // the pieces move with the rest (`solventc`'s export of it is the slow tier's)
    let x = e.sketch.exact_solid(ent(&e, "pad").i()).unwrap();
    let want = 60.0 * 40.0 * 10.0 + PI * 64.0 * 20.0 - PI * 16.0 * 30.0 + root_ring(8.0, 3.0)
        - 2.0 * 40.0 * square_run(2.0);
    close(props::volume(&x.brep) / x.mm.powi(3), want);
    assert_eq!(kinds(&x.brep), [("cylinder", 4), ("plane", 7), ("torus", 1)].into());
}

/// `rail.sv`: the rod splits the plate's top in two, so the round is over a face in pieces — a run
/// along each line where a piece meets the rod. In the section the rod is a circle: a prism of the
/// line, the ball's arc and the rod's arc, running out flush at the plate's ends.
#[test]
fn a_rods_sides_are_filled_where_it_splits_the_plates_top() {
    let e = solved(include_str!("../../examples/rounds/rail.sv"));
    let b = exported(&e, "rail");
    close(props::volume(&b), 60.0 * 10.0 * 40.0 + PI * 36.0 / 2.0 * 40.0 + 2.0 * 40.0 * beside_cylinder(6.0, 2.0));
    assert_eq!(kinds(&b).get("cylinder"), Some(&3));
}

/// The same rod cut as a groove, its rims along the plate's top rounded: convex, so the same word
/// takes them away — the ball within the plate and outside the groove, its section the fill's
/// mirror. (Rounding its rims at the plate's ends too mitres a run against a ring's stretch on one
/// cylinder: `a_grooves_rims_rounded_all_round_mitre_on_the_groove`.)
#[test]
fn a_grooves_rims_are_rounded_away() {
    let src = include_str!("../../examples/rounds/rail.sv").replace("rod union rail", "rod cut rail")
        .replace("use std.solids (union)", "use std.solids (cut)")
        .replace("round(r: r) rail.plate\n", "round(r: r) rail.plate.cd\n");
    assert!(src.contains("rail.plate.cd"));
    let e = solved(&src);
    let b = exported(&e, "rail");
    close(props::volume(&b), 60.0 * 10.0 * 40.0 - PI * 36.0 / 2.0 * 40.0 - 2.0 * 40.0 * beside_cylinder(6.0, 2.0));
}

/// `∫ f` over `[a, b]` by adaptive Simpson's rule, to `tol`.
pub(crate) fn simpson(f: &dyn Fn(f64) -> f64, a: f64, b: f64, tol: f64) -> f64 {
    fn step(f: &dyn Fn(f64) -> f64, a: f64, b: f64, fa: f64, fm: f64, fb: f64, whole: f64, tol: f64, depth: u32) -> f64 {
        let m = 0.5 * (a + b);
        let (lm, rm) = (f(0.5 * (a + m)), f(0.5 * (m + b)));
        let (left, right) = ((m - a) / 6.0 * (fa + 4.0 * lm + fm), (b - m) / 6.0 * (fm + 4.0 * rm + fb));
        if depth == 0 || (left + right - whole).abs() <= 15.0 * tol {
            return left + right + (left + right - whole) / 15.0;
        }
        step(f, a, m, fa, lm, fm, left, tol / 2.0, depth - 1) + step(f, m, b, fm, rm, fb, right, tol / 2.0, depth - 1)
    }
    let (fa, fm, fb) = (f(a), f(0.5 * (a + b)), f(b));
    step(f, a, b, fa, fm, fb, (b - a) / 6.0 * (fa + 4.0 * fm + fb), tol, 48)
}

/// **A run mitred against a ring's stretch on one cylinder** (#218's 1): `groove.sv`, the groove's
/// rims rounded all round — along the plate's top (two runs) and at its ends (two half rings). At each corner a
/// run and a stretch meet, each with a face on the groove's cylinder; their union shares those
/// faces on the one cylinder, and the two rounds meet in a curve ending where both touch the
/// groove — a point where the run's cylinder and the ring's torus touch, their meeting two branches
/// crossing there (`ssi::touch`), one of which runs into both faces: traced up to it and ended there.
///
/// The volume: the plate less the groove, less the two runs and the two half rings, plus what a
/// run and a stretch share at each of the four corners, counted twice. About the groove's axis at
/// the corner, a point of the run's section at distance `ρ` (from 6 out to where the ball touches
/// the top, √60) lies between the top and the run's ball, through the angle `φ(ρ) = α − acos((ρ² +
/// 60)/16ρ)` below the top (`α` the ball's touch on the groove); the stretch takes along the groove
/// from the end face `2 − √(4 − (ρ − 8)²)`. So each corner shares `∫ (2 − √(4 − (ρ − 8)²)) φ(ρ) ρ
/// dρ`, by quadrature (`ρ = 6 + (√60 − 6) u²` for the root at 6).
#[test]
fn a_grooves_rims_rounded_all_round_mitre_on_the_groove() {
    let e = solved(include_str!("../../examples/rounds/groove.sv"));
    assert_eq!(lowered(&e).0, 3);
    let b = exported(&e, "part");
    let (top, alpha) = (60f64.sqrt(), 2f64.atan2(60f64.sqrt()));
    let shared = |u: f64| {
        let rho = 6.0 + (top - 6.0) * u * u;
        let phi = alpha - ((rho * rho + 60.0) / (16.0 * rho)).min(1.0).acos();
        let along = 2.0 - (4.0 - (rho - 8.0) * (rho - 8.0)).max(0.0).sqrt();
        along * phi.max(0.0) * rho * 2.0 * (top - 6.0) * u
    };
    let corner = simpson(&shared, 0.0, 1.0, 1e-13);
    let want = 60.0 * 10.0 * 40.0 - PI * 36.0 / 2.0 * 40.0 - 2.0 * 40.0 * beside_cylinder(6.0, 2.0)
        - root_ring(6.0, 2.0) + 4.0 * corner;
    close(props::volume(&b), want);
    agrees_with_field(&e, "part", 0.01);
}

/// The groove's rim at the plate's near face: a half circle, its round a stretch of a ring ending
/// at the plate's top — a plane through the groove's axis, standing where the turn stops, so the
/// sector already ends there. In its meridian the corner is square: the spandrel, turned a half
/// turn about the axis at `R + z̄` (Pappus).
#[test]
fn a_rings_stretch_ends_on_a_plane_through_its_axis() {
    let src = include_str!("../../examples/rounds/rail.sv").replace("rod union rail", "rod cut rail")
        .replace("use std.solids (union)", "use std.solids (cut)")
        .replace("round(r: r) rail.plate\n", "round(r: r) rail.plate.near\n");
    let e = solved(&src);
    let b = exported(&e, "rail");
    close(props::volume(&b), 60.0 * 10.0 * 40.0 - PI * 36.0 / 2.0 * 40.0 - root_ring(6.0, 2.0) / 2.0);
    assert_eq!(kinds(&b).get("torus"), Some(&1));
}

/// `knob.sv` (#83's knob): the rod's root a ring between a plane and a cylinder, its neck one
/// between a cylinder and a sphere — in the meridian the sphere is a circle, the neck's section
/// the rod's line, the rolled ball's arc and the ball's own arc
/// (`common::rounds::meridian::knob_rounded`).
#[test]
fn a_knobs_neck_turns_a_section_with_a_curved_side() {
    let e = solved(include_str!("../../examples/rounds/knob.sv"));
    let b = exported(&e, "knob");
    close(props::volume(&b), knob_rounded([0.0, 44.0], 8.0, 4.0, 1.5));
    assert_eq!(kinds(&b).get("torus"), Some(&2));
}

/// Of a cylinder of radius `small` standing on the axis of one of radius `big` (square to it), the
/// volume inside the bigger: `∫ 2·√(small² − y²)·√(big² − y²) dy`, with `y = small·sin θ` a smooth
/// periodic integrand, which the midpoint rule over its period takes to roundoff.
fn inside_crossing(big: f64, small: f64) -> f64 {
    let n = 64;
    let mut total = 0.0;
    for k in 0..n {
        // the midpoint rule over a whole period of a smooth periodic integrand is spectral
        let t = -PI / 2.0 + PI * (k as f64 + 0.5) / n as f64;
        let (sn, cs) = t.sin_cos();
        total += 2.0 * small * small * cs * cs * (big * big - small * small * sn * sn).sqrt();
    }
    total * PI / n as f64
}

/// The volume is held to the rolled pieces' closed form — #85's quadrature
/// (`common::rounds::rolled`) — to 1e-6, as #194 asks of a rolled piece.
fn near_quadrature(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-6 * want, "{got} against {want}");
}

/// `tee.sv` (#85's tee): a branch pipe standing square on a main pipe, the crotch filled. No line
/// or circle carries where they meet: the ball rolls along a traced loop (`brep::fillet::roll`),
/// against the body as its other terms make it, its canal fitted.
#[test]
fn a_tees_crotch_is_rolled() {
    let e = solved(include_str!("../../examples/rounds/tee.sv"));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "tee");
    let want = PI * 100.0 * 60.0 + PI * 36.0 * 25.0 - inside_crossing(10.0, 6.0)
        + crate::common::rounds::tee_crotch(10.0, 6.0, 2.0);
    near_quadrature(props::volume(&b), want);
}

/// `bore.sv` (#85's bore): a bore drilled square into a solid pipe's wall, its rim rounded away —
/// convex, along a saddle, rolled against the pipe as the cut leaves it (the stratum).
#[test]
fn a_bores_rim_on_a_pipe_is_rolled_away() {
    let e = solved(include_str!("../../examples/rounds/bore.sv"));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "pipe");
    let want = PI * 100.0 * 60.0 - inside_crossing(10.0, 6.0) - crate::common::rounds::bore_rim(10.0, 6.0, 1.0);
    near_quadrature(props::volume(&b), want);
}

/// Of a disc of radius `r`, the segment beyond a chord `d` from its centre: its area, and how far
/// its centroid stands from the centre.
fn segment(r: f64, d: f64) -> (f64, f64) {
    let half = (d / r).acos();
    let area = r * r * half - d * (r * r - d * d).sqrt();
    (area, 2.0 * (r * r - d * d).powf(1.5) / (3.0 * area))
}

/// `runout.sv` (#110's run-outs): a boss's root against a sloped top, ending obliquely at the
/// wedge's near face, and a hole's rim on another's slope, breaking out of its low end — each a
/// ball rolled along a traced run, carried on past each end and cut off by the face there (#195).
/// Each is held to #85's quadrature cut off by the same plane (`common::rounds::sloped`):
///
/// - the lug: the wedge, plus the boss above the slope (all of it, less the part of its disc short
///   of the near face under the slope, at its centroid's height 15), plus the root;
/// - the vent: the block less the hole's disc short of the low end, under the slope (at its
///   centroid's height), less the rim.
///
/// With the boss centred on the near face, the face cuts the root square: half a whole boss's root.
#[test]
fn rounds_that_run_out_onto_a_face_are_rolled_and_cut_off() {
    use crate::common::rounds::{sloped, sloped_root, RIM, ROOT};
    let src = include_str!("../../examples/rounds/runout.sv");
    let e = solved(src);
    assert_eq!(lowered(&e).0, 2);
    let wedge = 40.0 * 15.0 * 24.0;
    let (seg, _) = segment(6.0, 3.0);
    let lug = wedge + PI * 36.0 * 30.0 - 15.0 * (PI * 36.0 - seg)
        + sloped(6.0, [20.0, -3.0], [20.0, 0.25], 2.0, ROOT, Some(([0.0, 1.0, 0.0], 0.0)));
    near_quadrature(props::volume(&exported(&e, "lug")), lug);
    let (seg, off) = segment(4.0, 2.0);
    let short = PI * 16.0 - seg;
    let x = (98.0 * PI * 16.0 - (98.0 + off) * seg) / short;
    let vent = wedge - (35.0 - 0.25 * x) * short
        - sloped(4.0, [98.0, -12.0], [35.0, 0.25], 1.0, RIM, Some(([1.0, 0.0, 0.0], 100.0)));
    near_quadrature(props::volume(&exported(&e, "vent")), vent);
    let centred = solved(&src.replace("fix((20, -3)) bc", "fix((20, 0)) bc"));
    let b = exported(&centred, "lug");
    let want = wedge + PI * 36.0 * 30.0 - 15.0 * PI * 18.0 + sloped_root(6.0, [20.0, 0.0], [20.0, 0.25], 2.0) / 2.0;
    near_quadrature(props::volume(&b), want);
}

/// **No term left unread**: the hand-written round with one side moved off its face (`p
/// distance(<= 1mm, side: outside) a`) is no set of the table's — every term must be one an entry
/// reads — so it is not built, and its export says no entry builds it.
#[test]
fn a_set_with_a_term_no_entry_reads_is_not_lowered() {
    let src = include_str!("../../examples/rounds/by_hand.sv")
        .replacen("  p in a.side\n", "  p distance(<= 1mm) a\n", 1);
    assert_ne!(src, include_str!("../../examples/rounds/by_hand.sv"));
    let e = solved(&src);
    assert_eq!(lowered(&e), (0, 0));
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let refusal = export::exact(&e.sketch, ent(&e, "block").i(), None, None, &say).err().expect("refused");
    assert!(format!("{refusal:?}").contains("no entry of the lowering table builds"), "{refusal:?}");
}

/// Solid `name`'s exact B-rep as the drawing reads it (`Sketch::exact_solid`), held to its own
/// field: every probe `offset` inside its boundary material by the field, every one `offset`
/// outside not (`agreement`, by area); and its volume (model units).
fn agrees_with_field(e: &Elaborated, name: &str, offset: f64) -> f64 {
    let body = ent(e, name).i();
    let exact = e.sketch.exact_solid(body).unwrap_or_else(|why| panic!("{name}: {why}"));
    let b = &exact.brep;
    let offset = offset * exact.mm;
    let m = gcs_core::brep::mesh::mesh(b, offset / 20.0, gcs_core::brep::export::ANGULAR).unwrap();
    let pts: Vec<[f64; 3]> = m.pts.iter().map(|&q| std::array::from_fn(|k| q[k] / exact.mm + exact.origin[k])).collect();
    let field = MaterialField::read(&e.sketch, body, 1e-10).unwrap();
    let offset = offset / exact.mm;
    let options = gcs_core::solid::agreement::Options {
        offset, confirm: offset / 4.0, mesh: offset / 20.0, value_tolerance: offset / 5.0, triangles: 2000, ..Default::default()
    };
    let report = gcs_core::solid::agreement::of_triangles_parallel(&pts, &m.tris, &field, 1, &options).unwrap();
    assert!(report.agrees(), "{name}: {} of {} probes disagree: {:?}", report.disagreements.len(), report.probes,
        report.disagreements);
    props::volume(b) / exact.mm.powi(3)
}

/// **A corner of a face in pieces** (#218's 4): `post.sv`'s stand rounded all over. The post
/// splits the plate's front side in two, so a corner where the plate's top, its front and an end
/// meet takes the piece of the front standing at that vertex. Where the plate's convex top edge
/// runs into the post's concave root, the rounds — each read off the stand before the others —
/// leave material touching itself along a line (#218, from #197): built as a boundary holding
/// that line twice, agreeing with the field, and refused by the export, which no manifold file
/// describes.
#[test]
fn a_corner_of_a_face_in_pieces_is_rounded() {
    let src = include_str!("../../examples/rounds/post.sv")
        .replace("stand.plate.near round(r: r) stand.plate.ab", "round(r: 1mm) stand");
    let e = solved(&src);
    lowered(&e);
    assert!(agrees_with_field(&e, "stand", 0.01) > 0.0);
    let why = refused(&e, "stand");
    assert!(why.contains("touches itself along a line") && why.contains("no manifold file describes it")
        && why.contains("edges of both turns meet where `stand.plate.ab`"), "{why}");
}

/// **A vertex where convex and concave rounds meet** (#218): `twin.sv`'s bar rounded all over.
/// Where the seam between the rods (concave, filled) meets a cap whose rims are convex (taken),
/// each round is read off the bar before the others, so the seam's fill and the rims' cuts leave
/// material touching itself along a short line at each end of the seam: built, the line held
/// twice, agreeing with the field, and refused by the export, which no manifold file describes.
#[test]
fn rounds_meeting_at_a_vertex_of_both_kinds_touch_along_a_line() {
    let src = include_str!("../../examples/rounds/twin.sv")
        .replace("bar.right.small round(r: r) bar.left.big", "round(r: 1mm) bar");
    let e = solved(&src);
    lowered(&e);
    assert!(agrees_with_field(&e, "bar", 0.01) > 0.0);
    let why = refused(&e, "bar");
    assert!(why.contains("touches itself along a line") && why.contains("no manifold file describes it")
        && why.contains("in a concave edge") && why.contains("round(r: …) bar.right.small"), "{why}");
}

/// **A corner where two curved faces meet** (#218's 4): `bores.sv`, a slab drilled twice, the
/// bores overlapping, rounded all over.
/// Where the cusp between the bores reaches a face of the block, three convex edges meet — the
/// cusp (a line between two cylinders) and each bore's rim (a circle where a plane meets a
/// cylinder) — and the ball touching the face and both walls rounds the corner: its cell over a
/// plane and two cylinders, the cusp's run and each rim's stretch of a ring cut short at its
/// sections there and glued (a ring's stretch to the corner at its own end of it, never to one
/// standing on another stretch of the same circle). Built, exported, and held to the field.
#[test]
fn a_corner_where_two_bores_meet_a_face_is_rounded() {
    let e = solved(include_str!("../../examples/rounds/bores.sv"));
    lowered(&e);
    let b = exported(&e, "slab");
    let k = kinds(&b);
    assert!(k.get("sphere").is_some_and(|&n| n >= 4) && k.contains_key("torus"), "{k:?}");
    agrees_with_field(&e, "slab", 0.01);
}


/// `frustum.sv`: a frustum (radius 10 at z = 0 to 6 at z = 12, about z), its half y < 0 cut away,
/// with `more` in place of its rounds.
fn half_frustum(more: &str) -> String {
    let src = include_str!("../../examples/rounds/frustum.sv");
    assert!(src.contains("round(r: r) half\n"));
    src.replace("round(r: r) half\n", more)
}

/// **A straight edge beside a curved face no line carries** (#218's 5): the half frustum's two
/// generators, where the cut through its axis meets the cone. In a section square to the edge
/// the cone is no circle, so the ball is rolled (`brep::fillet::roll`), its centre on the plane
/// grown by `r` and the cone shrunk by it — a hyperbola — and carried past the frustum's top and
/// bottom and cut off there: held to #85's quadrature over an open spine
/// (`common::rounds::frustum_generator`) to 1e-6.
#[test]
fn a_frustums_generators_are_rolled() {
    let e = solved(&half_frustum("half.cutter round(r: 1mm) half.cone.bc\n"));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "half");
    let want = 392.0 * PI - 2.0 * crate::common::rounds::frustum_generator(10.0, 1.0 / 3.0, [0.0, 12.0], 1.0);
    near_quadrature(props::volume(&b), want);
}

/// **A flat along a traced edge** (#218's 6): `crotch.sv`, a tee's crotch, and `bore.sv`'s rim
/// chamfered instead of rounded. No line or circle carries either edge: the flat — where the two walls'
/// distances, each over the other's leg, sum to one — is sectioned square to the edge between its
/// two legs (each wall met with the other grown by the leg) and fitted, its strips on the walls
/// built as a rolled round's are (`brep::fillet::flat_along`). Each held to a quadrature over its
/// sections square to the edge (`common::rounds::{tee_flat, bore_flat}`) to 1e-6.
#[test]
fn chamfers_along_traced_edges_are_flats_fitted() {
    let ex = |s: &str| s.replace("use std.rounds (round)", "use std.rounds (chamfer)").replace("round(r: r)", "chamfer(d: 1mm)");
    let e = solved(include_str!("../../examples/rounds/crotch.sv"));
    assert_eq!(lowered(&e).0, 1);
    let want = PI * 100.0 * 60.0 + PI * 36.0 * 25.0 - inside_crossing(10.0, 6.0)
        + crate::common::rounds::tee_flat(10.0, 6.0, 1.0);
    near_quadrature(props::volume(&exported(&e, "tee")), want);
    let e = solved(&ex(include_str!("../../examples/rounds/bore.sv")));
    assert_eq!(lowered(&e).0, 1);
    let want = PI * 100.0 * 60.0 - inside_crossing(10.0, 6.0) - crate::common::rounds::bore_flat(10.0, 6.0, 1.0);
    near_quadrature(props::volume(&exported(&e, "pipe")), want);
}

/// The same along runs that end: `runout.sv` chamfered. The lug's root and the vent's rim are each
/// cut on past the face their edge ends on and cut off by its plane, as their rolled rounds are:
/// held to the flat's quadrature over sections clipped by that plane (`sloped_flat`), on
/// `rounds_that_run_out_onto_a_face_are_rolled_and_cut_off`'s solids, to 1e-6.
#[test]
fn chamfers_that_run_out_onto_a_face_are_cut_off() {
    use crate::common::rounds::{sloped_flat, RIM, ROOT};
    let src = include_str!("../../examples/rounds/runout.sv").replace("use std.rounds (round)", "use std.rounds (chamfer)")
        .replace("round(r: 2mm)", "chamfer(d: 1mm)").replace("round(r: 1mm)", "chamfer(d: 1mm)");
    let e = solved(&src);
    assert_eq!(lowered(&e).0, 2);
    let wedge = 40.0 * 15.0 * 24.0;
    let (seg, _) = segment(6.0, 3.0);
    let lug = wedge + PI * 36.0 * 30.0 - 15.0 * (PI * 36.0 - seg)
        + sloped_flat(6.0, [20.0, -3.0], [20.0, 0.25], 1.0, ROOT, &[([0.0, 1.0, 0.0], 0.0)]);
    near_quadrature(props::volume(&exported(&e, "lug")), lug);
    let (seg, off) = segment(4.0, 2.0);
    let short = PI * 16.0 - seg;
    let x = (98.0 * PI * 16.0 - (98.0 + off) * seg) / short;
    let vent = wedge - (35.0 - 0.25 * x) * short
        - sloped_flat(4.0, [98.0, -12.0], [35.0, 0.25], 1.0, RIM, &[([1.0, 0.0, 0.0], 100.0)]);
    near_quadrature(props::volume(&exported(&e, "vent")), vent);
}

/// `runout.sv`'s vent with only its hole and its rim, the hole at `(hx, hy)`, and `more` after.
fn vent(hx: f64, hy: f64, more: &str) -> String {
    let src = include_str!("../../examples/rounds/runout.sv");
    let lug = src.find("wedge := solid(std.solids.Prism(side_f").expect("the wedge");
    let mut out = src[..lug].replace("fix((98, -12)) hc", &format!("fix(({hx}, {hy})) hc"));
    out.push_str("block := solid(std.solids.Prism(other_f, from: 0mm, to: 24mm))\nhole := solid(std.solids.Prism(face(hole_k), from: -1mm, to: 30mm))\n\
        vent := solid(block)\nhole cut vent\n");
    out.push_str(more);
    out.push_str("vent.block.vt round(r: 1mm) vent.hole\n");
    out
}


/// **A rolled run cut off by a face its other end stands on** (#218's 7): the vent's hole moved so
/// its circle passes through the block's corner where its end (x = 100) and its side (y = −24)
/// meet, the hole taking the end there. The rim's run ends on the end face at one end and the side
/// at the other, and the corner it leaves at stands on the end face's plane: each end's face cuts
/// the whole piece off, as the set keeps a point on its side of every face at either end
/// (`crease.ends`) wherever along the run it stands. The hole takes a segment of its disc (the
/// chord x = 100 at `r/√2` from its centre); the rim is #85's quadrature clipped by both planes
/// (`sloped_clipped`), to 1e-6.
#[test]
fn a_rolled_run_is_cut_off_by_both_its_ends_faces() {
    let k = 4.0 / 2f64.sqrt();
    let (hx, hy) = (100.0 + k, -24.0 + k);
    let e = solved(&vent(hx, hy, ""));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "vent");
    let wedge = 40.0 * 15.0 * 24.0;
    let (seg, off) = segment(4.0, k);
    let rim = crate::common::rounds::sloped_clipped(4.0, [hx, hy], [35.0, 0.25], 1.0, crate::common::rounds::RIM,
        &[([1.0, 0.0, 0.0], 100.0), ([0.0, -1.0, 0.0], 24.0)], &[]);
    near_quadrature(props::volume(&b), wedge - seg * (35.0 - 0.25 * (hx - off)) - rim);
}

/// **A rolled run that runs out onto a curved face** (#218's 2, #110): the vent's block bounded by an
/// upright drum of radius 60 about (40, −12), so its end is a cylinder the hole breaks out of. The
/// rim's run ends on the drum at both ends: carried on into it and kept within its solid. The block
/// within the drum and the hole within both by Simpson's rule over y (the hole's about its own
/// centre, `y = −12 + 4 sin θ`, split where the circles cross); the rim #85's quadrature clipped by
/// the drum, to 1e-6.
#[test]
fn a_rolled_run_onto_a_curved_face_is_cut_off_by_its_solid() {
    let drum = "in std.top {\n  dc := point\n  fix((40, -12)) dc\n  drum_k := circle(center: dc) hint(r: 60)\n  radius(60mm) drum_k\n}\n\
        drum := solid(std.solids.Prism(face(drum_k), from: -1mm, to: 40mm))\ndrum common vent\n";
    let e = solved(&vent(98.0, -12.0, drum)
        .replace("use std.solids (cut, union)", "use std.solids (cut, union, common)"));
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "vent");
    // the wedge's top `z = 35 − x/4` over the block within the drum
    let reach = |y: f64| 40.0 + (3600.0 - (y + 12.0) * (y + 12.0)).sqrt();
    let under = |x0: f64, x1: f64| 35.0 * (x1 - x0) - (x1 * x1 - x0 * x0) / 8.0;
    let block = crate::brep::simpson(-24.0, 0.0, 200_000, |y| under(60.0, reach(y).min(100.0)));
    // the hole within the drum: across its disc, `y = −12 + 4 sin θ`
    let hole = crate::brep::simpson(-PI / 2.0, PI / 2.0, 200_000, |t: f64| {
        let (sn, cs) = t.sin_cos();
        let y = -12.0 + 4.0 * sn;
        let half = 4.0 * cs;
        under(98.0 - half, (98.0 + half).min(reach(y))) * 4.0 * cs
    });
    let rim = crate::common::rounds::sloped_clipped(4.0, [98.0, -12.0], [35.0, 0.25], 1.0, crate::common::rounds::RIM,
        &[], &[([40.0, -12.0], 60.0)]);
    near_quadrature(props::volume(&b), block - hole - rim);
}

/// **A rolled round beside other pieces** (#218's 7): `frustum.sv`, the half frustum rounded all
/// over. Its two
/// generators are rolled, its rims rings, its cut's edges runs, and where three meet a corner's
/// cell — over a plane, a cone and a plane, its meetings traced where no closed form holds them
/// (`fillet::corner_among`), each section the plane of the ball's arc between two faces (through
/// its centre and where it touches both: square to the edge only where the centre runs along it,
/// not along a cone's generator). Each rolled run is cut short at the section of the corner at its
/// end, near that corner only, and glued to the cell there to the canal's fit. Built, exported,
/// held to Steiner's formula to 1e-9 (`half_frustum_opened`) and to the field.
#[test]
fn rolled_runs_are_glued_to_the_corners_at_their_ends() {
    let e = solved(include_str!("../../examples/rounds/frustum.sv"));
    lowered(&e);
    let b = exported(&e, "half");
    assert!(kinds(&b).get("sphere").is_some_and(|&n| n >= 4), "{:?}", kinds(&b));
    close(props::volume(&b), half_frustum_opened(10.0, 6.0, 12.0, 1.0));
    agrees_with_field(&e, "half", 0.01);
}

/// A frustum (radius `big` at its foot to `small` at its top, `h` high) halved through its axis,
/// rounded all over by `r`: convex, so rounded all over it is the body shrunk by `r` and grown by
/// the ball (Steiner's formula over the shrunk body: `V + S r + M r² + 4π r³ / 3`, `M` the integral
/// of mean curvature over the faces and of half the turn across each edge). The shrunk body is a
/// cone cut by `r ≤ z ≤ h − r` and `y ≥ r`; each integral along its height by Simpson's rule.
fn half_frustum_opened(big: f64, small: f64, h: f64, r: f64) -> f64 {
    let slope = (big - small) / h;
    let k = (1.0 + slope * slope).sqrt();
    let a = big - r * k;
    let rad = |z: f64| a - slope * z;
    let (z0, z1) = (r, h - r);
    let seg = |q: f64| segment(q, r).0;
    let arc = |z: f64| rad(z) * (PI - 2.0 * (r / rad(z)).asin());
    let chord = |z: f64| 2.0 * (rad(z) * rad(z) - r * r).sqrt();
    let n = 20_000;
    let v = crate::brep::simpson(z0, z1, n, |z| seg(rad(z)));
    let s = seg(rad(z0)) + seg(rad(z1)) + crate::brep::simpson(z0, z1, n, chord) + k * crate::brep::simpson(z0, z1, n, arc);
    // the cone's mean curvature `1 / (2 k ρ)` over its strip; the caps' rims, the cut's lines across
    // the caps (square) and its hyperbolas along the cone
    let m = crate::brep::simpson(z0, z1, n, |z| arc(z) / (2.0 * rad(z)))
        + (slope / k).acos() / 2.0 * arc(z1) + (-slope / k).acos() / 2.0 * arc(z0)
        + PI / 4.0 * (chord(z0) + chord(z1))
        + crate::brep::simpson(z0, z1, n, |z| {
            let q = rad(z);
            let dx = -slope * q / (q * q - r * r).sqrt();
            (-(r / q) / k).acos() * (1.0 + dx * dx).sqrt()
        });
    v + s * r + m * r * r + 4.0 * PI / 3.0 * r.powi(3)
}

/// The same where a rolled rim comes back past a corner's section: `runout.sv`'s vent rounded all
/// over, the hole's rim on the slope rolled, a corner's cell at each end where the rim reaches the
/// block's end. The rim curves round the hole, so each corner cuts it only near itself.
#[test]
fn a_rolled_rim_is_cut_only_near_its_corners() {
    let src = include_str!("../../examples/rounds/runout.sv")
        .replace("vent.block.vt round(r: 1mm) vent.hole", "round(r: 1mm) vent");
    let e = solved(&src);
    lowered(&e);
    exported(&e, "vent");
    agrees_with_field(&e, "vent", 0.01);
}

/// **A rolled round winding round both faces** (#218's 7): a frustum (radius 10 at its foot to 2
/// at its top, 16 high) bored down its tip by a bore of 3 whose axis stands 1 off the cone's, so
/// the cone's axis is inside the bore and the rim where they meet winds round both. Each strip is
/// seamed along its surface's iso line through a vertex of the rim, the second's contact split
/// where it crosses its own (or none, where by the part's symmetry it crosses it where the canal
/// starts: the bore turned about the cone's axis is the same part, split). The frustum less the bore — at each distance `ρ` from the cone's axis the bore
/// holds `2 acos((ρ² − 8)/2ρ)` of the turn, the whole of it within 2, under the cone `z = 2(10 −
/// ρ)` or the top — less the rim, #85's quadrature (`cone_bore_rim`), to 1e-6.
#[test]
fn a_rim_winding_round_both_faces_is_rolled() {
    let src = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round)\nin std.front {\n\
        a := point\nb := point\nc := point\nd := point\n\
        fix((0, 0)) a\nfix((10, 0)) b\nfix((2, 16)) c\nfix((0, 16)) d\n\
        (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close\n}\n\
        in std.top {\n  o := point\n  fix((1, 0)) o\n  k := circle(center: o) hint(r: 3)\n  radius(3mm) k\n}\n\
        cone := solid(std.solids.Revolution(face(ab, bc, cd, da), about: std.z))\n\
        bore := solid(std.solids.Prism(face(k), from: -1mm, to: 20mm))\n\
        part := solid(cone)\nbore cut part\npart.cone.bc round(r: 0.5mm) part.bore\n";
    let e = solved(src);
    assert_eq!(lowered(&e).0, 1);
    let b = exported(&e, "part");
    let frustum = PI * 16.0 * (100.0 + 20.0 + 4.0) / 3.0;
    // the bore's share between ρ = 2 and 4, `ρ = 4 − 2s²` for the root at 4
    let shared = crate::brep::simpson(0.0, 1.0, 20_000, |s: f64| {
        let rho = 4.0 - 2.0 * s * s;
        2.0 * ((rho * rho - 8.0) / (2.0 * rho)).clamp(-1.0, 1.0).acos() * 2.0 * (10.0 - rho) * rho * 4.0 * s
    });
    let bore = 64.0 * PI + shared;
    let want = frustum - bore - crate::common::rounds::cone_bore_rim(10.0, 0.5, 3.0, 1.0, 0.5);
    near_quadrature(props::volume(&b), want);
    agrees_with_field(&e, "part", 0.01);
    // the bore turned about the cone's axis: the same part, but the rim's vertices (where each
    // face's own seam meets it) no longer on its plane of symmetry, so the second contact is split
    let e = solved(&src.replace("fix((1, 0)) o", "fix((0.6, 0.8)) o"));
    near_quadrature(props::volume(&exported(&e, "part")), want);
}

/// **A round across a tangent seam** (#218's 7, `bullnose.sv`): a plate whose top runs from a flat
/// land on smoothly into a bullnose (a quarter round of 10), a boss of 4 standing on the seam, its
/// root rounded: a ring's stretch on the land and a ball rolled along the bullnose, carried on past
/// the seam and cut off at the section the stretch ends at — together the ball rolled the whole way
/// round (`bullnose_root`, #85's quadrature, to 1e-6). Stood off the seam, the ball's contact
/// crosses the seam in another section than the edge does, so no one section joins the run to the
/// piece going on: the root is its whole crease's, the ball rolled round the boss in one piece
/// (#1154 item 2), the quadrature with the boss's axis moved (`bullnose_root_at`).
#[test]
fn a_root_across_a_tangent_seam_is_rolled() {
    let src = include_str!("../../examples/rounds/bullnose.sv");
    let round = "part.boss round(r: 1mm) part.slab\n";
    assert!(src.contains(round));
    let e = solved(src);
    assert_eq!(lowered(&e).0, 2);
    let sharp = props::volume(&exported(&solved(&src.replace(round, "")), "part"));
    near_quadrature(props::volume(&exported(&e, "part")), sharp + crate::common::rounds::bullnose_root(4.0, 10.0, 1.0));
    agrees_with_field(&e, "part", 0.01);
    // off the seam either way, a boss on the land and over the bullnose: each of its two faces' runs
    // nearly half its circle, the plane square to one end of it passing through it beside the other
    for at in [-1.0, 2.0] {
        let src = src.replace("fix((0, 0)) q", &format!("fix((0, {at})) q"));
        let off = solved(&src);
        let sharp = props::volume(&exported(&solved(&src.replace(round, "")), "part"));
        near_quadrature(props::volume(&exported(&off, "part")),
            sharp + crate::common::rounds::bullnose_root_at(4.0, 10.0, 1.0, at));
        agrees_with_field(&off, "part", 0.01);
    }
}

/// **A root beside a tangent seam its edge does not cross, or barely crosses** (#948): `bullnose.sv`'s
/// boss moved until its side stands half a millimetre short of the seam, the ball reaching over it, on
/// the seam, and just past it, from the land and from the bullnose. Short of the seam and on it the root
/// was refused ("its section reaches across the seam"); just past it, where one face has all of the
/// boss's circle but a few degrees, the cut at either end of that run took its other end with it. Each
/// is the ball rolled the whole way round, held to the quadrature.
#[test]
fn a_root_beside_a_tangent_seam_is_rolled_over_it() {
    let src = include_str!("../../examples/rounds/bullnose.sv");
    let round = "part.boss round(r: 1mm) part.slab\n";
    for at in [-4.5, -4.0, -3.95, -3.5, 3.5, 3.95, 4.0, 4.5] {
        let src = src.replace("fix((0, 0)) q", &format!("fix((0, {at})) q"));
        let e = solved(&src);
        let sharp = props::volume(&exported(&solved(&src.replace(round, "")), "part"));
        let (got, want) = (props::volume(&exported(&e, "part")) - sharp, crate::common::rounds::bullnose_root_at(4.0, 10.0, 1.0, at));
        assert!((got - want).abs() < 1e-5 * want, "at {at}: the root is {got}, the ball's sections {want}");
        agrees_with_field(&e, "part", 0.01);
    }
}

/// **A boss's foot crossed by a rib stops at the rib's sides** (#1871): a boss out of a drum, its foot
/// reaching from the barrel onto the drum's rounded rims (25 and 22) or staying on the barrel (15), and
/// a rib joined across it. The first two were refused; the last was built with no round at all and
/// nothing said, a point being within none of its run where the run's two ends face each other. Each is
/// the solid with the rib joined in a second stage, one face more than the solid with no round (so no
/// sliver); the lowering's gate, which every export passes, holds the round's field to what is rolled.
#[test]
fn a_foot_crossed_by_a_rib_stops_at_the_ribs_sides() {
    let src = r"unit mm
use std
use std.solids (union)
use std.rounds (round)

in std.front {
  sec := step(v: 30mm) (n0 := line) -> step(u: 120mm) (side := line) ->
    step(v: 0mm) (n1 := line) -> step(u: 0mm) (ax := line) -> close
  web := step(u: 40mm, v: 10mm) (r4 := line) -> step(v: 55mm) (r0 := line) ->
    step(u: 110mm, v: 10mm) (top := line) -> close
}
in std.top {
  half := step(u: 60mm, v: -50mm) (d0 := line) -> step(v: 50mm) (barrel := line) ->
    step(u: 0mm) (d1 := line) -> step(v: -50mm) (ay := line) -> close
}
drum := solid(std.solids.Revolution(face(half), about: std.y))
nose := solid(std.solids.Revolution(face(sec), about: std.x))
drum.d0 round(r: 25mm) drum.barrel
drum.d1 round(r: 25mm) drum.barrel
rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))
body := solid(drum)
nose union body
body.nose round(r: 6mm) body.drum
rib union body
";
    let round = "body.nose round(r: 6mm) body.drum\n";
    for rim in ["25mm", "22mm", "15mm"] {
        let src = src.replace("25mm", rim);
        let e = solved(&src);
        let whole = exported(&e, "body");
        whole.check(1e-6).unwrap();
        let sharp = exported(&solved(&src.replace(round, "")), "body");
        let staged = exported(&solved(&src.replace("rib union body", "part := solid(body)\nrib union part")), "part");
        let (got, want) = (props::volume(&whole), props::volume(&staged));
        assert!(got - props::volume(&sharp) > 100.0, "{rim}: nothing is filled");
        assert!((got - want).abs() < 1e-8 * want, "{rim}: {got}, in two stages {want}");
        assert_eq!((whole.connected_shells().len(), whole.faces().len()), (1, sharp.faces().len() + 1), "{rim}");
    }
}

/// A plate 60 square and 20 thick, its edge at `x = 30` rounded to 5, of one block or of two flush
/// along `y = part`; a boss of 8 at `(x, 0)` on it (`union`), or its hole (`cut`), and `rest`.
fn plate_in_pieces(part: Option<f64>, x: f64, word: &str, rest: &str) -> String {
    let block = |n: &str, y0: f64, y1: f64| {
        let corners = [(-30.0, y0), (30.0, y0), (30.0, y1), (-30.0, y1)];
        let points: String = (0..4).map(|i| format!("  {n}{i} := point\n  fix(({}, {})) {n}{i}\n", corners[i].0, corners[i].1)).collect();
        let sides: String = (0..4).map(|i| format!("  {n}s{i} := line({n}{i}, {n}{})\n", (i + 1) % 4)).collect();
        format!("{points}{sides}  {n}f := face({n}s0, {n}s1, {n}s2, {n}s3)\n")
    };
    let (faces, solids) = match part {
        None => (block("b", -30.0, 30.0), "p0 := solid(ba)\n".to_string()),
        Some(y) => (block("b", -30.0, y) + &block("c", y, 30.0), "ca := solid(std.solids.Prism(cf, from: 0mm, to: 20mm))\n\
            p0 := solid(ba)\nca union p0\nrc := p0.ca.near round(r: 5mm) p0.ca.cs1\n".to_string()),
    };
    format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut, union)\nuse std.rounds (round)\nin std.top {{\n{faces}  kc := point\n  \
             fix(({x}, 0)) kc\n  kk := circle(center: kc) hint(r: 8)\n  radius(8mm) kk\n  kf := face(kk)\n}}\n\
             ba := solid(std.solids.Prism(bf, from: 0mm, to: 20mm))\nbo := solid(std.solids.Prism(kf, from: 10mm, to: 35mm))\n{solids}\
             ra := p0.ba.near round(r: 5mm) p0.ba.bs1\npart := solid(p0)\nbo {word} part\n{rest}")
}

/// **A round on a side in pieces of one surface is the round on the side whole** (#948): the foot of a
/// boss and the mouth of its hole on a plate of two blocks flush, the line between them through the
/// boss's middle and off it. Clear of the plate's rounded edge, its side against the seam into that
/// round and a tenth past it, where the ball touches the other block's round and its crease does not.
/// The crease is in runs parted by the line; each was refused beside the seam ("a circle along a seam
/// no circle"). Held to the plate of one block, whose own gates are the ball's sections.
#[test]
fn a_round_on_a_side_in_pieces_of_one_surface_is_the_round_on_it_whole() {
    let round = "part.bo round(r: 2mm) part.p0\n";
    for word in ["union", "cut"] {
        for x in [0.0, 17.0, 17.1] {
            let of = |part: Option<f64>| {
                let v = |rest: &str| props::volume(&exported(&solved(&plate_in_pieces(part, x, word, rest)), "part"));
                (v(round) - v("")).abs()
            };
            let want = of(None);
            for part in [0.0, 3.0] {
                let got = of(Some(part));
                assert!(want > 1.0 && (got - want).abs() < 1e-5 * want, "{word} at {x}, parted at {part}: its round is {got}, the whole's {want}");
                agrees_with_field(&solved(&plate_in_pieces(Some(part), x, word, round)), "part", 0.02);
            }
        }
    }
}

/// **An edge whose ball's contact passes the end of the seam its crease crosses** (#948,
/// CADGenBench 238 cut flat): a block of rounded uprights and a rounded rim, cut square half a
/// millimetre short of where the rim's round begins, its lower edge rounded by a ball of 1. The ball
/// touches the rim's round, past the end of the seam between the wall and the corner: refused, "larger
/// than the wall can hold". What it takes off is the section between the outline and the ball, along
/// the walls and about each corner's axis (Pappus).
#[test]
fn a_round_whose_ball_touches_past_the_end_of_a_seam_is_built() {
    let (rim, corner, r, up) = (10.0f64, 18.0, 1.0f64, 0.5f64);
    let doc = |round: &str| format!("unit mm\nuse std\nuse std.solids (cut)\nuse std.rounds (round)\nin std.top {{\n\
        a := point\n  b := point\n  c := point\n  d := point\n\
        fix((-80, -60)) a\n  fix((80, -60)) b\n  fix((80, 60)) c\n  fix((-80, 60)) d\n\
        (south := line(a, b)) -> (se := round(r: 18mm)) (east := line(b, c)) -> (ne := round(r: 18mm)) \
        (north := line(c, d)) -> (nw := round(r: 18mm)) (west := line(d, a)) -> (sw := round(r: 18mm)) close\n\
        plan := face(south, se, east, ne, north, nw, west, sw)\n\
        o := point\n  fix((0, 0)) o\n  k := circle(center: o)\n  radius(200) k\n}}\n\
        block := solid(std.solids.Prism(plan, from: 0mm, to: 30mm))\n\
        block.near round(r: 10mm) block\n\
        below := solid(std.solids.Prism(face(k), from: -1mm, to: 19.5mm))\n\
        part := solid(block)\nbelow cut part\n{round}\n");
    // by heights `1 − cos θ` up from the cut: the outline out to the ball, and that times how far out
    let c = ((rim - r).powi(2) - (r - up).powi(2)).sqrt() - rim;
    let outer = |z: f64| if z <= up { 0.0 } else { (rim * rim - (z - up).powi(2)).sqrt() - rim };
    let theta = |z: f64| ((r - z) / r).acos();
    let (mut area, mut moment) = (0.0, 0.0);
    for [from, to] in [[0.0, theta(up)], [theta(up), theta(up + rim * (r - up) / (rim - r))]] {
        let n = 20000;
        let h = (to - from) / n as f64;
        for i in 0..n {
            let t = from + h * (i as f64 + 0.5);
            let (x1, x0) = (outer(r * (1.0 - t.cos())), c + r * t.sin());
            area += h * r * t.sin() * (x1 - x0);
            moment += h * r * t.sin() * 0.5 * (x1 * x1 - x0 * x0);
        }
    }
    let want = 2.0 * (160.0 + 120.0 - 4.0 * corner) * area + 2.0 * PI * (corner * area + moment);
    let e = solved(&doc("part.below.near round(r: 1mm) part"));
    let took = props::volume(&exported(&solved(&doc("")), "part")) - props::volume(&exported(&e, "part"));
    assert!((took - want).abs() < 1e-5 * want, "the round takes {took}, the ball's sections {want}");
    agrees_with_field(&e, "part", 0.01);
}

/// **A roof's lower rim, the round under its eaves reaching nearer it than its ball** (#948): a flat
/// roof standing out 1 over upright walls, the round between them of 0.75, and the rim's of 0.4: the
/// ball touches the eaves' round, past the end of every seam its crease crosses. Each side and corner
/// a stretch of the one roll round the roof, so the rim is one face, where some rolled so and some
/// along themselves left forty more. Held to the drawing's own field.
#[test]
fn a_roofs_rim_beside_its_eaves_is_one_roll_round_it() {
    let plan = |n: &str, [x, y]: [f64; 2], r: f64| {
        let points: String = [[-x, -y], [x, -y], [x, y], [-x, y]].iter().enumerate()
            .map(|(i, [a, b])| format!("  {n}{i} := point\n  fix(({a}, {b})) {n}{i}\n")).collect();
        let sides: String = (0..4).map(|i| format!("({n}s{i} := line({n}{i}, {n}{})) -> ({n}r{i} := round(r: {r}mm)) ", (i + 1) % 4)).collect();
        let names: Vec<String> = (0..4).flat_map(|i| [format!("{n}s{i}"), format!("{n}r{i}")]).collect();
        format!("{points}  {sides}close\n  {n}plan := face({})\n", names.join(", "))
    };
    let doc = |rim: &str| format!("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round)\nin std.top {{\n{}{}}}\n\
        house := solid(std.solids.Prism(hplan, from: -10mm, to: 1mm))\n\
        slab := solid(std.solids.Prism(kplan, from: 0mm, to: 3mm))\n\
        covered := solid(house)\nslab union covered\n\
        covered.house round(r: 0.75mm) covered.slab.far\n\
        roofed := solid(covered)\n{rim}\n", plan("h", [10.0, 7.0], 0.5), plan("k", [11.0, 8.0], 1.4));
    let bare = exported(&solved(&doc("")), "roofed");
    let e = solved(&doc("roofed.covered.slab.far round(r: 0.4mm) roofed.covered.slab"));
    let rounded = exported(&e, "roofed");
    assert_eq!(rounded.faces().len(), bare.faces().len(), "the rim is one face, the underside it takes gone");
    agrees_with_field(&e, "roofed", 0.01);
    let took = props::volume(&bare) - props::volume(&rounded);
    // along the straight sides (73.6 less the corners' arcs) the section between the edge, the ball
    // and the eaves' round, its centre `√(1.15² − 0.15²) − 0.75` over the underside; as much again
    // of the corners' at most
    let (r, flat, eaves) = (0.4f64, 0.25f64, 0.75f64);
    let up = ((eaves + r).powi(2) - (r - flat).powi(2)).sqrt() - eaves;
    let to = flat + (r - flat) * eaves / (eaves + r);
    let n = 20000;
    let section: f64 = (0..n).map(|i| {
        let x = to * (i as f64 + 0.5) / n as f64;
        let under = if x < flat { 0.0 } else { (eaves * eaves - (x - flat).powi(2)).sqrt() - eaves };
        (up - (r * r - (x - r).powi(2)).sqrt() - under) * to / n as f64
    }).sum();
    let (sides, round) = (64.8, 2.0 * PI * 1.4);
    assert!(took > section * sides && took < section * (sides + round), "the rim takes {took}, a section {section}");
}

/// **A round or a chamfer on a curved side in pieces is the one on the side whole** (#948): a post out
/// of a drum of one length or of two flush, the line between them through the post's middle and off it,
/// its foot and its hole's mouth; and a leaning post on a plate of two flush blocks, its foot no circle.
/// Each piece's run was built as the whole of the foot and refused, "its exact construction disagrees
/// with the field". Held to the side of one piece.
#[test]
fn a_round_on_a_curved_side_in_pieces_is_the_round_on_it_whole() {
    let circle = |n: &str, r: f64| format!("  {n}c := point\n  fix((0, 0)) {n}c\n  {n}k := circle(center: {n}c) hint(r: {r})\n  \
        radius({r}mm) {n}k\n  {n}f := face({n}k)\n");
    let head = "unit mm\nuse std\nuse std.solids (cut, union)\nuse std.rounds (round, chamfer)\n";
    // the post square out of the drum's side, 20 up it
    let drum = |part: Option<f64>, word: &str, rest: &str| {
        let lengths = match part {
            None => "a := solid(std.solids.Prism(df, from: 0mm, to: 40mm))\ndrum := solid(a)\n".to_string(),
            Some(z) => format!("a := solid(std.solids.Prism(df, from: 0mm, to: {z}mm))\nb := solid(std.solids.Prism(df, from: {z}mm, to: 40mm))\n\
                drum := solid(a)\nb union drum\n"),
        };
        format!("{head}in std.top {{\n{}}}\nout := plane\nfix(origin == (0mm, 0mm, 20mm)) out\nfix(dir == (0, 1, 0)) out.u\n\
            fix(dir == (0, 0, 1)) out.v\nin out {{\n{}}}\n{lengths}post := solid(std.solids.Prism(pf, from: 5mm, to: 35mm))\n\
            part := solid(drum)\npost {word} part\n{rest}", circle("d", 20.0), circle("p", 5.0))
    };
    // the post leaning 30° over a plate, the line between its blocks at `x = part`
    let leaning = |part: Option<f64>, word: &str, from: f64, rest: &str| {
        let block = |n: &str, x0: f64, x1: f64| {
            let c = [(x0, -30.0), (x1, -30.0), (x1, 30.0), (x0, 30.0)];
            let points: String = (0..4).map(|i| format!("  {n}{i} := point\n  fix(({}, {})) {n}{i}\n", c[i].0, c[i].1)).collect();
            let sides: String = (0..4).map(|i| format!("  {n}s{i} := line({n}{i}, {n}{})\n", (i + 1) % 4)).collect();
            format!("in std.top {{\n{points}{sides}  {n}f := face({n}s0, {n}s1, {n}s2, {n}s3)\n}}\n\
                {n} := solid(std.solids.Prism({n}f, from: -10mm, to: 0mm))\n")
        };
        let blocks = match part {
            None => block("a", -30.0, 30.0) + "drum := solid(a)\n",
            Some(x) => block("a", -30.0, x) + &block("b", x, 30.0) + "drum := solid(a)\nb union drum\n",
        };
        let (s, c) = (0.5, 0.75f64.sqrt());
        format!("{head}{blocks}out := plane\nfix(origin == (0mm, 0mm, 0mm)) out\nfix(dir == ({c}, 0, {})) out.u\n\
            fix(dir == (0, 1, 0)) out.v\nin out {{\n{}}}\npost := solid(std.solids.Prism(pf, from: {}mm, to: 25mm))\n\
            part := solid(drum)\npost {word} part\n{rest}", -s, circle("p", 5.0), from)
    };
    let plate = |part: Option<f64>, word: &str, rest: &str| leaning(part, word, if word == "cut" { -20.0 } else { -5.0 }, rest);
    let took = |doc: &dyn Fn(&str) -> String, rest: &str| {
        let v = |rest: &str| props::volume(&exported(&solved(&doc(rest)), "part"));
        (v(rest) - v("")).abs()
    };
    for word in ["union", "cut"] {
        for said in ["part.post round(r: 2mm) part.drum\n", "part.post chamfer(d: 1.5mm) part.drum\n"] {
            let want = took(&|rest| drum(None, word, rest), said);
            for part in [20.0, 22.0] {
                let got = took(&|rest| drum(Some(part), word, rest), said);
                assert!(want > 1.0 && (got - want).abs() < 1e-5 * want, "{word}, the drum parted at {part}, {said}: {got}, the whole's {want}");
            }
            let want = took(&|rest| plate(None, word, rest), said);
            for part in [0.0, 2.0] {
                let got = took(&|rest| plate(Some(part), word, rest), said);
                assert!(want > 1.0 && (got - want).abs() < 1e-5 * want, "{word}, the plate parted at {part}, {said}: {got}, the whole's {want}");
            }
        }
    }
    agrees_with_field(&solved(&drum(Some(22.0), "union", "part.post round(r: 2mm) part.drum\n")), "part", 0.02);
    agrees_with_field(&solved(&plate(Some(2.0), "union", "part.post round(r: 2mm) part.drum\n")), "part", 0.02);
    // a hole shallower on one side than the ball is refused, at its mouth's place in the drawing
    let why = refused(&solved(&leaning(Some(2.0), "cut", -5.0, "part.post round(r: 2mm) part.drum\n")), "part");
    assert!(why.contains("larger than the wall at [-5.77"), "{why}");
}

/// A mixed vertex the stratum leaves to the kernel: `runout.sv`'s lug rounded all over. The boss's
/// root, rolled along its traced run, touches the boss's own wall along a curve, and the convex
/// rounds read after it meet that fitted canal there tangent. The meeting, once too ill-conditioned
/// to trace, then read from its critical set (#778) into a canal whose pieces did not close, is
/// read through its touches now (#994: surfaces resting on one another at a point meet there
/// alone), and what is left is the part's own: the export is refused naming where the solid
/// touches itself along a line, at the vertex where the wedge's top and far side meet the boss.
#[test]
fn a_lug_rounded_all_over_is_refused_by_the_kernel() {
    let src = include_str!("../../examples/rounds/runout.sv")
        .replace("lug.boss round(r: 2mm) lug.wedge.wt", "round(r: 1mm) lug");
    let why = refused(&solved(&src), "lug");
    assert!(why.contains("the solid touches itself along a line") && why.contains("`lug.wedge.wt`, `lug.wedge.far` and `lug.boss.boss_k`"),
        "{why}");
}

/// A plate 30 deep whose outline is the disc of radius 100 between flats at `y = ±60`: two arcs
/// about one centre, each ending on a flat that does not pass through the axis, or — with
/// `one_arc` — its left arc a line.  `rounded` is the round statement, over `base`'s faces.
fn arcs_between_flats(one_arc: bool, rounded: &str) -> String {
    let left = match one_arc {
        true => "le := line(p3, p4)",
        false => "le := arc(center: o, start: p3, end: p4) hint(r: 100)",
    };
    format!("unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\nin std.top {{\n\
        o := point\n  fix((0, 0)) o\n  p1 := point\n  p2 := point\n  p3 := point\n  p4 := point\n\
        fix((80, -60)) p1\n  fix((80, 60)) p2\n  fix((-80, 60)) p3\n  fix((-80, -60)) p4\n\
        re := arc(center: o, start: p1, end: p2) hint(r: 100)\n  tl := line(p2, p3)\n\
        {left}\n  bl := line(p4, p1)\n}}\n\
        base := solid(std.solids.Prism(face(re, tl, le, bl), from: 0mm, to: 30mm))\n\
        {rounded}\n")
}

/// **A stretch of a circle carried past an end on a plane** (#948): its section's point on the
/// edge itself starts on the end's plane, where its sinusoid rises from nothing at once — its
/// root read a rounding below the start, a whole turn on, and the falling root taken for where it
/// goes over (`piece::first_over`).  The arc's round was carried 106° past each end and kept
/// between the flats, its ring reaching the far corners of the plate, where the field reads none
/// of it: refused, whatever stood there — a corner of two lines on the plate's other side.  Now
/// carried to where its section has crossed the flat: the arc's rim alone is the plate less its
/// R10 spandrel turned about the axis between the flats (`∫ h(ρ) ρ 2 asin(60/ρ) dρ` over the
/// spandrel's depth), and the whole rim, over one arc or two about one centre, is built.
#[test]
fn a_stretch_of_a_circle_ending_on_planes_off_its_axis_is_carried_to_them() {
    let plate = crate::common::rounds::disc_band(100.0, 60.0) * 30.0;
    // the spandrel 10 deep at radius ρ = 90 + 10 sin t: 10 − 10 cos t, so dρ = 10 cos t dt
    let n = 20000;
    let spandrel: f64 = (0..n).map(|i| {
        let t = (i as f64 + 0.5) * (PI / 2.0) / n as f64;
        let rho = 90.0 + 10.0 * t.sin();
        (10.0 - 10.0 * t.cos()) * rho * 2.0 * (60.0 / rho).asin() * 10.0 * t.cos()
    }).sum::<f64>() * (PI / 2.0) / n as f64;
    let e = solved(&arcs_between_flats(false, "base.near round(r: 10mm) base.re"));
    close(props::volume(&exported(&e, "base")), plate - spandrel);
    for one_arc in [true, false] {
        let e = solved(&arcs_between_flats(one_arc, "base.near round(r: 10mm) base"));
        let v = props::volume(&exported(&e, "base"));
        assert!(v < plate - spandrel, "one arc {one_arc}: the whole rim takes more: {v}");
    }
}

/// **Two rounds meeting beside a touch are searched for once** (#948): the rim of a lug standing off
/// its plate rounded all along, two of whose rolled pieces touch along a curve and are refused as one
/// solid.  Their union refused in its arrangement is no more made again as a common
/// (`boolean::unioned_or_apart`), and where a branch crosses the touch is sought once a point, not
/// once each way from it (`boolean::crossing_near`); the body is what it was.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 10 s: a search from hundreds of points beside a touch")]
fn two_rounds_meeting_beside_a_touch_are_searched_for_once() {
    let e = solved("unit mm\nuse std\nuse std.solids\nuse std.solids (union)\nuse std.rounds (round)\nin std.top {\n\
        a := point\n  b := point\n  c := point\n  d := point\n\
        fix((-6.53, 7.5)) a\n  fix((0, 7.5)) b\n  fix((0, -7.5)) c\n  fix((-6.53, -7.4)) d\n\
        f := line(a, b) -> line(b, c) -> line(c, d) -> line(d, a) -> close\n  o := point\n  fix((-5.21, 5.25)) o\n\
        rim := circle(center: o) hint(r: 5.46)\n  radius(5.46mm) rim\n}\n\
        plate := solid(std.solids.Prism(f, from: 0mm, to: 10mm))\n\
        lug := solid(std.solids.Prism(face(rim), from: -3mm, to: 14.15mm))\n\
        body := solid(plate)\nlug union body\npart := solid(body)\n\
        part.body.plate.near round(r: 3.1mm) part.body.plate\n");
    e.sketch.caches.clear();
    let counted = gcs_core::brep::Context::new();
    let x = counted.run(|| e.sketch.exact_solid(ent(&e, "part").i())).unwrap();
    let v = props::volume(&x.brep);
    assert!((v - 2090.211716).abs() < 1e-5 && x.brep.faces().len() == 21, "{v} {}", x.brep.faces().len());
    let ([asked, sought], combined) = (counted.counts().crossings(), counted.counts().combined());
    eprintln!("{combined} combined, {asked} asked, {sought} sought");
    // (393 points; 1582 searches where each was sought both ways, and all of it for the common too)
    assert!(sought > 0 && sought < 500, "{asked} asked, {sought} sought");
}

/// **A round is built whatever is written after it** (#948): the corners of a plan of two arcs and two
/// flats rounded by a `repeat` over its sides, its top rim rounded, and a post on it with a round of
/// its own. The later round has the document read once more, with the corners' faces in the rim's set,
/// and each region of the rim was held to the field of the one that had stood at its place: a rim the
/// drawing alone builds was refused, "its exact construction disagrees with the field".
#[test]
fn a_rim_is_rounded_whatever_round_is_written_after_it() {
    let doc = |corners: &str, after: &str| format!("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round)\n\
        in std.top {{\n  o := point\n  fix((0, 0)) o\n  p1 := point\n  p2 := point\n  p3 := point\n  p4 := point\n  \
        fix((80, -60)) p1\n  fix((80, 60)) p2\n  fix((-80, 60)) p3\n  fix((-80, -60)) p4\n  \
        re := arc(center: o, start: p1, end: p2) hint(r: 100)\n  tl := line(p2, p3)\n  \
        le := arc(center: o, start: p3, end: p4) hint(r: 100)\n  bl := line(p4, p1)\n  \
        plan := face(re, tl, le, bl)\n  rim := circle(center: o) hint(r: 20)\n  radius(20mm) rim\n}}\n\
        stock := solid(std.solids.Prism(plan, from: 0mm, to: 30mm))\n{corners}\nouter := solid(stock)\n\
        outer.stock.near round(r: 10mm) outer.stock\npart := solid(outer)\n\
        post := solid(std.solids.Prism(face(rim), from: 20mm, to: 45mm))\npost union part\n{after}\n");
    let each = "up := { f | f in stock.faces; f parallel std.z }\nrepeat f in up {\n  \
        others := { g | g in stock.faces; g parallel std.z; g != f }\n  repeat g in others { f round(r: 18mm) g }\n}";
    let named = "stock.re round(r: 18mm) stock.tl\nstock.tl round(r: 18mm) stock.le\n\
        stock.le round(r: 18mm) stock.bl\nstock.bl round(r: 18mm) stock.re";
    let volume = |corners: &str, after: &str, solid: &str| props::volume(&exported(&solved(&doc(corners, after)), solid));
    for after in ["", "part.post round(r: 3mm) part.outer.stock.near", "part.post.near round(r: 2mm) part.post.rim"] {
        let (got, want) = (volume(each, after, "part"), volume(named, after, "part"));
        assert!((got - want).abs() < 1e-9 * want, "{after}: {got}, the corners named {want}");
        let e = solved(&doc(each, after));
        agrees_with_field(&e, "part", 0.02);
        // and each region of a round, of 18, of 10 or of the later one, is read as the round it is:
        // its field as the drawing remembers it the field of a drawing that remembers nothing
        let fresh = e.sketch.clone();
        fresh.caches.clear();
        let mut read = 0;
        for i in (0..e.sketch.solids.len()).filter(|&i| matches!(e.sketch.solids[i].def, gcs_core::model::SolidDef::Region { .. })) {
            let [was, is] = [&e.sketch, &fresh].map(|sk| MaterialField::read(sk, i, 1e-10));
            let (Ok(was), Ok(is)) = (was, is) else { panic!("{}", e.sketch.solids[i].name) };
            for k in 0..7 * 7 * 5 {
                let p = [-96.0 + 32.0 * (k % 7) as f64, -58.0 + 19.5 * (k / 7 % 7) as f64, [1.0, 21.0, 27.0, 29.5, 44.5][k / 49]];
                assert_eq!(was.side(p), is.side(p), "{after}: {} at {p:?}", e.sketch.solids[i].name);
            }
            read += 1;
        }
        assert!(read >= 18, "{read} regions");
    }
}

/// **A round wider than the wall it stands in is refused by the wall** (#948): a hole's mouth 2 from the
/// plate's rounded edge, asked for a ball 4 across. The place is the drawing's own, off to one side of
/// the origin a round is built about, and the wall's thickness is said: "rolls off its offsets' meeting"
/// gave neither.
#[test]
fn a_round_wider_than_its_wall_is_refused_by_the_wall() {
    let e = solved("unit mm\n\
        use std\n\
        use std.solids\n\
        use std.solids (cut, union)\n\
        use std.rounds (round)\n\
        in std.top {\n\
          b0 := point\n\
          fix((-30, -30)) b0\n\
          b1 := point\n\
          fix((30, -30)) b1\n\
          b2 := point\n\
          fix((30, 30)) b2\n\
          b3 := point\n\
          fix((-30, 30)) b3\n\
          bs0 := line(b0, b1)\n\
          bs1 := line(b1, b2)\n\
          bs2 := line(b2, b3)\n\
          bs3 := line(b3, b0)\n\
          bf := face(bs0, bs1, bs2, bs3)\n\
          kc := point\n\
          fix((20, 0)) kc\n\
          kk := circle(center: kc) hint(r: 8)\n\
          radius(8mm) kk\n\
          kf := face(kk)\n\
        }\n\
        ba := solid(std.solids.Prism(bf, from: 0mm, to: 20mm))\n\
        bo := solid(std.solids.Prism(kf, from: 10mm, to: 35mm))\n\
        p0 := solid(ba)\n\
        ra := p0.ba.near round(r: 5mm) p0.ba.bs1\n\
        part := solid(p0)\n\
        bo cut part\n\
        part.bo round(r: 2mm) part.p0\n");
    let why = e.sketch.field_meshed_ahead(ent(&e, "part").i()).expect("no ball of 2 stands in a wall of 2");
    assert!(why.impossible, "{why}");
    let why = why.why;
    assert!(why.contains("it is 2 thick at the most, and the ball is 4 across"), "{why}");
    let at = why.split("larger than the wall at [").nth(1).and_then(|x| x.split(']').next()).unwrap_or_else(|| panic!("{why}"));
    let p: Vec<f64> = at.split(", ").map(|x| x.parse().unwrap()).collect();
    assert!((p[0] - 28.0).abs() < 1e-3 && p[1].abs() < 0.1 && (p[2] - 19.0).abs() < 1e-3, "{why}");
}

/// **A rim's rounds are the same a metre and ten off** (#993): a block with a corner rounded to 10
/// and its top a hair off level, the rim rounded to 10 as well, so the ball stands still at the
/// corner while the runs beside it stop short of its sections or reach past them.  What a run is cut
/// off by is read by a part of the solid (`fillet::on_bar`): read by its distance from the origin, a
/// tilt of a twentieth of a degree was refused from a metre on, one of a degree ten metres off.
#[test]
fn a_rims_rounds_are_the_same_a_metre_and_ten_off() {
    let of = |off: f64, slope: f64| {
        let points: String = [("a", 0.0, 0.0), ("b", 30.0, 0.0), ("c", 40.0, 10.0), ("d", 40.0, 30.0), ("e", 0.0, 30.0), ("m", 30.0, 10.0)]
            .map(|(n, x, y)| format!("{n} := point\nfix(({:?}mm, {y:?}mm)) {n}\n", off + x)).concat();
        let above: String = [("p", -5.0, 20.0 - 5.0 * slope), ("q", 45.0, 20.0 + 45.0 * slope), ("u", 45.0, 60.0), ("v", -5.0, 60.0)]
            .map(|(n, x, z)| format!("{n} := point\nfix(({:?}mm, {z:?}mm)) {n}\n", off + x)).concat();
        props::volume(&exported(&solved(&format!("unit mm\nuse std\nuse std.solids (cut)\nuse std.rounds (round)\n\
            in std.top {{\n{points}south := line(a, b)\nturn := arc(center: m, start: b, end: c)\neast := line(c, d)\n\
            north := line(d, e)\nwest := line(e, a)\nfoot := face(south, turn, east, north, west)\n}}\n\
            in std.front {{\n{above}above := face(p, q, u, v, -> close)\n}}\n\
            part := solid(std.solids.Prism(foot, from: 0mm, to: 50mm))\n\
            top := solid(std.solids.Prism(above, from: -100mm, to: 100mm))\ntop cut part\n\
            part.south round(r: 10mm) part.top.close0\npart.turn round(r: 10mm) part.top.close0\n\
            part.east round(r: 10mm) part.top.close0\n")), "part"))
    };
    for slope in [1e-3, -1e-3, 0.02, -0.02] {
        let here = of(0.0, slope);
        for off in [1e3, 1e4] {
            let there = of(off, slope);
            assert!((there - here).abs() <= 1e-8 * here, "slope {slope}, {off} off: {there} against {here}");
        }
    }
}

/// A rib standing across a drum and the fillet of 6, made a stage earlier, that joins a boss to it,
/// with `foot` said of it (#1872): the fillet's face a fitted canal, the drum and the boss crossing.
fn rib_over_a_fillet(foot: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round)\n\
        in std.front {{\n\
        sec := step(v: 30mm) (n0 := line) -> step(u: 120mm) (side := line) -> step(v: 0mm) (n1 := line) -> \
        step(u: 0mm) (ax := line) -> close\n\
        web := step(u: 40mm, v: 10mm) (r4 := line) -> step(v: 55mm) (r0 := line) -> \
        step(u: 110mm, v: 10mm) (top := line) -> close\n}}\n\
        in std.top {{\n\
        half := step(u: 60mm, v: -50mm) (d0 := line) -> step(v: 50mm) (barrel := line) -> \
        step(u: 0mm) (d1 := line) -> step(v: -50mm) (ay := line) -> close\n}}\n\
        drum := solid(std.solids.Revolution(face(half), about: std.y))\n\
        nose := solid(std.solids.Revolution(face(sec), about: std.x))\n\
        rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))\n\
        body := solid(drum)\nnose union body\nbody.nose round(r: 6mm) body.drum\n\
        part := solid(body)\nrib union part\n{foot}")
}

/// **A foot over a drum and the fillet that joins a boss to it** (#1872): that rib rounded at
/// its foot by 1, 2 and 3. The foot is a ring's stretch round the drum and the crease's rolled piece on from it, cut
/// at the section where they meet: the seam strayed a hair past the tolerance off the other's round,
/// and was refused at 1 and 2 ("its search read more boxes than any search may"); and the two were
/// cut in planes a millionth of a radian apart, which left faces 4 nm wide at 3 and a solid touching
/// itself at 1. What the near side's foot adds is an integral worked out apart from the kernel: the
/// ball's centre runs in the plane `4 + r` out, a distance `r` from the drum, the boss and the canal
/// (each a distance itself), and its sections are summed along it, cut off at the rib's two ends.
#[test]
fn a_foot_over_a_drum_and_the_fillet_beside_it_is_built() {
    // (each with no face of it thinner than the export's tolerance)
    let of = |foot: &str| exported_volume(&rib_over_a_fillet(foot), "part");
    let sharp = of("");
    for (r, near) in [(1.0, 8.0658), (2.0, 31.5357), (3.0, 69.5098)] {
        let got = of(&format!("part.rib.near round(r: {r:?}mm) part.body\n")) - sharp;
        assert!((got - near).abs() < 3e-5 * near, "{r}: the near side's foot is {got}, the integral {near}");
        let all = of(&format!("part.rib round(r: {r:?}mm) part.body\n")) - sharp;
        assert!(all > 2.0 * near, "{r}: {all}");
    }
}

/// **That foot all round is its field's** (#1872), at 1, where the two pieces cut a millionth of a
/// radian apart left a solid touching itself.
#[test]
fn a_foot_over_a_drum_and_the_fillet_beside_it_is_its_field() {
    agrees_with_field(&solved(&rib_over_a_fillet("part.rib round(r: 1mm) part.body\n")), "part", 0.01);
}

/// An L drafted `draft` from the plane it is drawn in, `from` below to `to` above, and `round` said of it.
fn drafted_ell(from: i32, to: i32, draft: f64, round: &str) -> String {
    format!(r#"
unit mm
use std
use std.solids
use std.rounds (round, chamfer)

in std.top {{
  plan := step(u: 60mm) (a := line) -> step(v: 20mm) (b := line) -> step(u: 20mm) (c := line) ->
    step(v: 60mm) (d := line) -> step(u: 0mm) (e := line) -> step(v: 0mm) (f := line) -> close
}}
out := solid(std.solids.Drafted(face(plan), from: {from}mm, to: {to}mm, draft: {draft}deg))
{round}
"#)
}

/// **A drafted corner's two runs that part at the parting plane are refused, naming it** (#1944),
/// whatever its height: each ends square to its own half of the edge, so a fill of the inside corner of a
/// draft narrowing from the plane, and a cut of the outside corner of one widening from it, leave a slot
/// down to the edge. The field has it filled, or cut, there; the gate's points may all miss it.
#[test]
fn a_drafted_corners_runs_that_part_at_the_parting_plane_are_refused() {
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    // (a point on the corner's bisector at the plane, and whether the material holds it)
    let (inside, outside) = (([21.0, 21.0, 0.0], true), ([59.0, 1.0, 0.0], false));
    for (from, to, draft, round, what, (at, filled)) in [
        (-120, 120, 1.5, "out.c round(r: 8mm) out.d", "fillet", inside),
        (-80, 80, 1.5, "out.c round(r: 8mm) out.d", "fillet", inside),
        (-80, 120, 1.5, "out.c round(r: 5mm) out.d", "fillet", inside),
        (-120, 120, 0.001, "out.c round(r: 8mm) out.d", "fillet", inside),
        (-120, 120, 1.5, "out.c chamfer(d: 8mm) out.d", "chamfer", inside),
        (-120, 120, -1.5, "out.a round(r: 8mm) out.b", "round", outside),
        (-80, 80, -1.5, "out.a round(r: 8mm) out.b", "round", outside),
        (-120, 120, -1.5, "out.a chamfer(d: 8mm) out.b", "chamfer", outside),
    ] {
        let e = solved(&drafted_ell(from, to, draft, round));
        let id = ent(&e, "out").i();
        let field = MaterialField::read(&e.sketch, id, 1e-10).unwrap();
        assert_eq!(field.side(at) < 0.0, filled, "{round} at {draft}: the field at the parting plane");
        let why = export::exact(&e.sketch, id, None, None, &say).err()
            .unwrap_or_else(|| panic!("{round} at {draft} degrees from {from} to {to} is built with its slot"));
        assert!(why.message.contains(&format!("the {what} of")) && why.message.contains("parting plane")
            && why.message.contains("mitre"), "{why:?}");
    }
}

/// **Runs that cross at the parting plane, and a run that does not turn, are built** (#1944): the same
/// corners leaning the other way, both pieces reaching past the plane; a draft to one side; and none.
/// The round is whole at the plane as it is beside it, its depth on the bisector `(√2 − 1) r` by the
/// corner's right angle there.
#[test]
fn a_drafted_corners_runs_that_cross_at_the_parting_plane_are_built() {
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let half = 0.5f64.sqrt();
    let (inside, outside) = (([20.0, 20.0], [half, half]), ([60.0, 0.0], [-half, half]));
    for (from, to, draft, round, (corner, way), z) in [
        (-120, 120, -1.5, "out.c round(r: 8mm) out.d", inside, 0.0),
        (-120, 120, 1.5, "out.a round(r: 8mm) out.b", outside, 0.0),
        (0, 120, 1.5, "out.c round(r: 8mm) out.d", inside, 0.01),
        (-120, 0, 1.5, "out.c round(r: 8mm) out.d", inside, -0.01),
        (-120, 120, 0.0, "out.c round(r: 8mm) out.d", inside, 0.0),
    ] {
        let e = solved(&drafted_ell(from, to, draft, round));
        let b = export::exact(&e.sketch, ent(&e, "out").i(), None, None, &say)
            .unwrap_or_else(|why| panic!("{round} at {draft} from {from} to {to}: {why:?}")).solid;
        let tol = gcs_core::brep::geom::tolerance(b.size());
        b.check(tol).unwrap();
        let loc = gcs_core::brep::query::Located::new(&b, tol);
        let depth = 8.0 * (2.0f64.sqrt() - 1.0);
        let at = |s: f64| loc.solid_place([corner[0] + way[0] * s, corner[1] + way[1] * s, z]);
        // (the corner's round reached within a hundredth either way: filled, or cut, short of it alone)
        let (near, far) = (at(depth - 0.01), at(depth + 0.01));
        use gcs_core::brep::query::Place::{In, Out};
        assert_eq!((near, far), if corner[0] == 20.0 { (In, Out) } else { (Out, In) }, "{round} at {draft}");
    }
}
