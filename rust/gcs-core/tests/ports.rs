//! **Ports** (`docs/ports-plan.md`, [0.217]): a relation word's operands typed by interfaces,
//! `s: Journal fitted h: Bore := { … }`.  A use is held to each operand's interface as a call is
//! to a typed formal: whatever the interface asks that the operand lacks is E103 at the operand,
//! naming the member; inside the body an operand holds only what its interface declares (E101
//! otherwise); and a word given what its types ask elaborates to the rows the same word written
//! bare gives.
use std::f64::consts::PI;
use crate::common::{built, lenient, parsed::determined};
use gcs_core::brep::props;

/// A pin seated in a block: each part declares a port, a group of its own geometry, and the word
/// relates the two ports — its frame's origin on the face's, and the pin's relief cut from the
/// face's host.  `TYPES` stands where the word's head types its operands, or nothing.
const SEATED: &str = "unit mm
use std
use std.sets
use std.solids (cut)

interface Shoulder { at: point, host: solid }
interface End { at: point, relief: solid }

component Block() gives (face: group) {
  in std.front {
    c := point
    std.origin distance(0mm, along: u) c
    std.origin distance(0mm, along: v) c
  }
  body := solid({ q | q distance(<= 20mm) c })
  face := {at: c, host: body}
}

component Pin() gives (end: group) {
  in std.front {
    c := point
    std.origin distance(0mm, along: u) c
    std.origin distance(0mm, along: v) c
  }
  construction relief := solid({ q | q distance(<= 5mm) c })
  end := {at: c, relief: relief}
}

pHEAD seats_in hTAIL := {
  p.at coincident h.at
  p.relief cut h.host
}

b := Block()
pin := Pin()
pin.end seats_in b.face
";

fn seated(head: &str, tail: &str) -> String {
    SEATED.replace("pHEAD", &format!("p{head}")).replace("hTAIL", &format!("h{tail}"))
}

/// The volume of `b.body` as the document builds it.
fn block_volume(src: &str) -> f64 {
    props::volume(&built(&determined(src), "b.body").0.solid)
}

#[test]
fn a_typed_word_reads_as_the_bare_word_does() {
    let bare = block_volume(&seated("", ""));
    let typed = block_volume(&seated(": End", ": Shoulder"));
    let want = 4. / 3. * std::f64::consts::PI * (20f64.powi(3) - 5f64.powi(3));
    assert!((bare - want).abs() < 1e-6 * want, "{bare}");
    assert!((typed - bare).abs() < 1e-9 * want, "{typed} against {bare}");
}

#[test]
fn an_operand_missing_a_member_its_interface_asks_for_is_refused_at_the_use() {
    // the face handed where the pin's end is asked for: it has no `relief`
    let src = seated(": End", ": Shoulder").replace("pin.end seats_in b.face", "b.face seats_in b.face");
    let (_, said) = lenient::read(&src);
    assert!(said.iter().any(|d| d.starts_with("E103") && d.contains("`b.face` has no `relief`")
                            && d.contains("`End`")), "{said:?}");
}

#[test]
fn the_body_reads_only_what_the_interface_declares() {
    // `End` says nothing of a host, though the pin's group would not have one either: the body is
    // refused for reading past its type, wherever it is used
    let src = seated(": End", ": Shoulder").replace("p.relief cut h.host", "h.relief cut p.relief");
    let (_, said) = lenient::read(&src);
    assert!(said.iter().any(|d| d.starts_with("E101")), "{said:?}");
}

#[test]
fn a_type_naming_no_interface_is_refused_where_it_is_written() {
    let (_, said) = lenient::read(&seated(": Ending", ": Shoulder"));
    assert!(said.iter().any(|d| d.starts_with("E101") && d.contains("Ending")), "{said:?}");
}

/// A housing and a shaft along one axis, a 6804 seated in the housing at a station and held by a
/// DIN 471 ring grooved into the shaft — written with the mates (`seats_in`, `abuts`, `grooves`)
/// or with the bundle `Held`, which `JOINT` stands for.
const FITTED: &str = "unit mm
use std
use std.sets
use std.ports (seats_in, abuts, grooves)
use std.bearings
use std.retaining
use std.place (vertical)

in std.front {
  up := point
  construction ax := line(std.origin, up)
  vertical ax
  length(10mm) ax
  std.origin distance(>= 0mm, along: v) up
}
housing := solid({ q | q in std.sets.Cylinder(ax, r: 25mm)
                       std.origin distance(in: (-10mm, 10mm), along: ax) q })
shaft := solid({ q | q in std.sets.Cylinder(ax, r: 10mm)
                     std.origin distance(in: (-30mm, 30mm), along: ax) q })
journal := {host: shaft}
st := std.ports.Station(ax, std.origin, d: 0mm, toward: std.z, east: std.x, host: housing)
JOINT
";

const MATES: &str = "b := std.bearings.Bearing(std.bearings.b6804)
b.od seats_in st.seat
clip := std.retaining.Ring(std.retaining.din471_20)
clip.face abuts b.left
clip.seat grooves journal";

const BUNDLE: &str = "j := std.bearings.Held(std.bearings.b6804, ring: std.retaining.din471_20,
  seat: st.seat, on: journal)";

/// The volumes of `names` as `src` builds them.
fn volumes(src: &str, names: &[&str]) -> Vec<f64> {
    let e = determined(src);
    names.iter().map(|n| props::volume(&built(&e, n).0.solid)).collect()
}

#[test]
fn a_bearing_seated_by_its_port_takes_its_room_and_its_ring_its_groove() {

    let v = volumes(&FITTED.replace("JOINT", MATES), &["housing", "shaft"]);
    // the housing less the bearing's room, its outside's cylinder a millimetre past either side
    let housing = PI * 625. * 20. - PI * 256. * 9.;
    // the shaft less the ring's groove, 1.3 mm wide from the groove's 19 mm out past its 20 mm
    let shaft = PI * 100. * 60. - PI * (100. - 90.25) * 1.3;
    assert!((v[0] - housing).abs() < 1e-6 * housing, "{} against {housing}", v[0]);
    assert!((v[1] - shaft).abs() < 1e-6 * shaft, "{} against {shaft}", v[1]);
}

#[test]
fn a_joint_of_joints_is_the_joints_it_is_written_as() {
    let mates = volumes(&FITTED.replace("JOINT", MATES), &["housing", "shaft"]);
    let bundle = volumes(&FITTED.replace("JOINT", BUNDLE), &["housing", "shaft"]);
    for (a, b) in mates.iter().zip(&bundle) {
        assert!((a - b).abs() < 1e-9 * a, "{a} against {b}");
    }
}

#[test]
fn a_part_handing_out_its_datum_in_a_port_stands_in_a_frame_its_mate_places() {
    // the bearing's ring abutting the bearing's left side: the ring's frame stands below the
    // bearing's, though nothing outside reads either's `std`
    let e = determined(&FITTED.replace("JOINT", MATES));
    let at = |name: &str| {
        let p = crate::common::ent(&e, name).i();
        e.sketch.world_point(p)
    };
    let (b, ring) = (at("b.lf.at.origin"), at("clip.ff.at.origin"));
    assert!((b[2] + 3.5).abs() < 1e-9 && (ring[2] + 3.5).abs() < 1e-9, "{b:?} {ring:?}");
}

#[test]
fn a_part_joined_only_by_a_side_it_frames_from_its_datums_stands_in_a_frame_of_its_own() {
    // the bearing against a shoulder 20 mm up the axis, joined by its left side alone: `left` is
    // `{at: lf.at}`, `lf` a frame the bearing stands on its own `std.z`, so the bearing has a
    // frame of its own for the mate to place (where it stood in the world, and the mate
    // conflicted with it)
    let src = FITTED.replace("JOINT", "sf := std.ports.FrameOn(ax, std.origin, d: 20mm, toward: std.z, east: std.x)
shoulder := {at: sf.at}
b := std.bearings.Bearing(std.bearings.b6804)
b.left abuts shoulder");
    let e = determined(&src);
    let at = |name: &str| {
        let p = crate::common::ent(&e, name).i();
        e.sketch.world_point(p)
    };
    let (left, right) = (at("b.lf.at.origin"), at("b.rf.at.origin"));
    assert!((left[2] - 20.).abs() < 1e-9 && (right[2] - 27.).abs() < 1e-9, "{left:?} {right:?}");
}

/// A shaft 20 across with a hub 30 long on it, a key seated in the shaft at 13 and its way
/// broached through the hub.
const KEYED: &str = "unit mm
use std
use std.sets
use std.keys
use std.ports
use std.ports (seats_in, grooves)
use std.place (vertical)

in std.front {
  up := point
  construction ax := line(std.origin, up)
  vertical ax
  length(10mm) ax
  std.origin distance(>= 0mm, along: v) up
}
shaft := solid({ q | q in std.sets.Cylinder(ax, r: 10mm)
                     std.origin distance(in: (-30mm, 30mm), along: ax) q })
hub := solid({ q | q in std.sets.Cylinder(ax, r: 20mm)
                   q not in std.sets.Cylinder(ax, r: 10mm)
                   std.origin distance(in: (-2mm, 28mm), along: ax) q })
st := std.ports.Station(ax, std.origin, d: 13mm, toward: std.z, east: std.x, host: shaft)
k := std.keys.Key(std.keys.SIZE, d: 20mm, L: 25mm, through: 32mm)
k.seat seats_in st.seat
bore := {host: hub}
k.way grooves bore
";

/// What a shaft of radius `r` and length `shaft`, a hub `hub` long and `wall` thick on it, and a
/// key `[b, h, t1, t2]`, `l` long, come to: the way `t1` deep in the shaft, round ended, and `t2`
/// into the hub, right through it, each measured from the shaft's surface.
fn keyed_volumes([b, h, t1, t2]: [f64; 4], r: f64, l: f64, shaft: f64, hub: f64, wall: f64)
                 -> [f64; 3] {
    let half = b / 2.;
    // over the key's width, y = b/2 sin a, by Simpson's rule: smooth to both ends
    let across = |f: &dyn Fn(f64) -> f64| -> f64 {
        let n = 400;
        let h = PI / n as f64;
        (0..=n).map(|i| {
            let a = -PI / 2. + i as f64 * h;
            let w = if i == 0 || i == n { 1. } else if i % 2 == 1 { 4. } else { 2. };
            w * f(half * a.sin()) * half * a.cos()
        }).sum::<f64>() * h / 3.
    };
    let deep = |y: f64| (r * r - y * y).sqrt() - (r - t1);
    let long = |y: f64| l - b + 2. * (half * half - y * y).max(0.).sqrt();
    let out = r + wall;
    [PI * r * r * shaft - across(&|y| deep(y) * long(y)),
     PI * (out * out - r * r) * hub - hub * across(&|y| r + t2 - (r * r - y * y).sqrt()),
     h * ((l - b) * b + PI * half * half)]
}

/// **A key takes its way in the shaft and in the hub** (#904 C10): one in a shaft of 20 mm, and
/// one past the rows [0.293] had, in a shaft of 180 ([0.305]).
#[test]
fn a_key_seated_in_its_shaft_cuts_its_way_there_and_in_the_hub() {
    let large = KEYED.replace("ax, r: 10mm", "ax, r: 90mm").replace("ax, r: 20mm", "ax, r: 140mm")
        .replace("in: (-30mm, 30mm)", "in: (-130mm, 130mm)")
        .replace("in: (-2mm, 28mm)", "in: (-100mm, 120mm)")
        .replace("d: 20mm, L: 25mm, through: 32mm", "d: 180mm, L: 200mm, through: 240mm");
    for (text, want) in [
        (KEYED.replace("SIZE", "key6x6"),
         keyed_volumes([6., 6., 3.5, 2.8], 10., 25., 60., 30., 10.)),
        (large.replace("SIZE", "key45x25"),
         keyed_volumes([45., 25., 15., 10.4], 90., 200., 260., 220., 50.)),
    ] {
        for (got, want) in volumes(&text, &["shaft", "hub", "k.body"]).iter().zip(want) {
            assert!((got - want).abs() < 1e-7 * want, "{got} against {want}");
        }
    }
}

/// **The rows of `std.keys` cover every shaft past 6 mm and up to 500, once**: each begins where
/// the one before it ends, and leaves room between the key and its way in the hub.
#[test]
fn the_keys_rows_follow_one_another() {
    let rows = ["key2x2", "key3x3", "key4x4", "key5x5", "key6x6", "key8x7", "key10x8", "key12x8",
                "key14x9", "key16x10", "key18x11", "key20x12", "key22x14", "key25x14", "key28x16",
                "key32x18", "key36x20", "key40x22", "key45x25", "key50x28", "key56x32", "key63x32",
                "key70x36", "key80x40", "key90x45", "key100x50"];
    let mut text = "unit mm\nuse std.keys\n".to_string();
    for (k, r) in rows.iter().enumerate() {
        text += &format!("claim std.keys.{r}.t1 + std.keys.{r}.t2 > std.keys.{r}.h\n");
        text += &match k {
            0 => format!("claim std.keys.{r}.over == 6mm\n"),
            _ => format!("claim std.keys.{r}.over == std.keys.{}.upto\n", rows[k - 1]),
        };
    }
    text += "claim std.keys.key100x50.upto == 500mm\n";
    let e = determined(&text);
    assert_eq!(e.value_claims.len(), 2 * rows.len() + 1);
    assert!(e.value_claims.iter().all(|c| c.holds));
}

/// A key in a shaft its row is not for is said, and drawn all the same.
#[test]
fn a_key_in_a_shaft_it_is_not_for_is_a_claim_refuted() {
    let claims = |size: &str| {
        let e = determined(&KEYED.replace("SIZE", size));
        e.value_claims.iter().map(|c| c.holds).collect::<Vec<_>>()
    };
    assert_eq!(claims("key6x6"), [true, true]);
    assert_eq!(claims("key8x7"), [false, true]);
}

/// **A shaft at the end of one row is that row's, and not the next's** ([0.382]): "past 17" is not 17.
#[test]
fn a_shaft_where_two_key_rows_meet_takes_the_one_it_is_up_to() {
    for (d, own, next) in [(17, "key5x5", "key6x6"), (22, "key6x6", "key8x7")] {
        let fits = |size: &str| {
            let text = KEYED.replace("SIZE", size).replace("d: 20mm", &format!("d: {d}mm"))
                .replace("ax, r: 10mm", &format!("ax, r: {}mm", d as f64 / 2.0));
            determined(&text).value_claims[0].holds
        };
        assert!(fits(own) && !fits(next), "{d}: {own} {}, {next} {}", fits(own), fits(next));
    }
}

/// **The rows of `std.bearings` are the five series over their bores, 10 to 100 mm** (#904 C10):
/// each series' bores run in step, and at every bore a heavier series is larger across and leaves
/// room for its balls' tracks between its sides.
#[test]
fn the_bearings_rows_run_over_the_bores_of_five_series() {
    let mut text = "unit mm\nuse std.bearings\n".to_string();
    let mut n = 0;
    let mut say = |claim: String| {
        text += &format!("claim {claim}\n");
        n += 1;
    };
    for code in 0..=20 {
        let bore = [10, 12, 15, 17].get(code).copied().unwrap_or(5 * code);
        let mut lighter: Option<String> = None;
        for series in ["68", "69", "60", "62", "63"] {
            // 6819 is not in the catalogue the rows are read from
            if (series, code) == ("68", 19) {
                continue;
            }
            let row = format!("std.bearings.b{series}{code:02}");
            say(format!("{row}.d == {bore}mm"));
            say(format!("0.312 * ({row}.D - {row}.d) < {row}.B"));
            if let Some(l) = lighter.replace(row.clone()) {
                say(format!("{l}.D < {row}.D"));
            }
        }
    }
    let e = determined(&text);
    assert_eq!(e.value_claims.len(), n);
    assert!(e.value_claims.iter().all(|c| c.holds));
}

/// **A bearing is drawn from its three numbers** (#904 C10): each ring the band its size leaves
/// either side of the balls, less the track turned into it, and as many balls as the makers put in
/// one of its size — a 6204's eight, a 6205's nine, a 6804's fourteen.
#[test]
fn a_bearing_is_its_rings_and_as_many_balls_as_its_size_takes() {
    for (row, [d, outside, b], balls) in [("b6204", [20., 47., 14.], 8.),
                                          ("b6205", [25., 52., 15.], 9.),
                                          ("b6804", [20., 32., 7.], 14.),
                                          ("b6320", [100., 215., 47.], 9.)] {
        let v = volumes(&format!("unit mm\nuse std\nuse std.bearings\n\
            b := std.bearings.Bearing(std.bearings.{row})\n"),
            &["b.inner_ring", "b.outer_ring", "b.ball_set"]);
        let (dw, rm): (f64, f64) = (0.3 * (outside - d), (d + outside) / 4.);
        // the track's round past the shoulder: a segment of its circle, and its moment
        let (rho, h): (f64, f64) = (0.52 * dw, 0.35 * dw);
        let half = (rho * rho - h * h).sqrt();
        let area = rho * rho * (h / rho).acos() - h * half;
        let moment = 2. / 3. * half.powi(3);
        let ring = |r0: f64, r1: f64| PI * (r1 * r1 - r0 * r0) * b;
        let inner = ring(d / 2., rm - h) - 2. * PI * (rm * area - moment);
        let outer = ring(rm + h, outside / 2.) - 2. * PI * (rm * area + moment);
        for (got, want) in v.iter().zip([inner, outer, balls * PI / 6. * dw.powi(3)]) {
            assert!((got - want).abs() < 1e-6 * want, "{row}: {v:?} against {want}");
        }
    }
}

/// **The rows of `std.retaining` are rings that fit their grooves** (#904 C10): a shaft's groove
/// within the shaft and a bore's outside the bore, a tenth or 0.15 mm wider than the ring is
/// thick, the band deeper than the groove, and the lug past the band with room for its hole.
#[test]
fn the_retaining_rings_rows_fit_their_grooves() {
    let shafts = [8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 24, 25, 26, 28, 29, 30,
                  32, 34, 35, 36, 38, 40, 42, 45, 48, 50, 52, 55, 56, 58, 60, 62, 63, 65, 68, 70,
                  72, 75, 78, 80, 82, 85, 88, 90, 95, 100];
    let bores = [10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 24, 25, 26, 28, 30, 31, 32, 34,
                 35, 36, 37, 38, 40, 42, 45, 47, 48, 50, 52, 55, 56, 58, 60, 62, 63, 65, 68, 70, 72,
                 75, 80, 85, 88, 90, 92, 95, 98, 100];
    let mut text = "unit mm\nuse std.retaining\n".to_string();
    let rows = shafts.map(|d| (471, d)).into_iter().chain(bores.map(|d| (472, d)));
    for (din, d) in rows {
        let r = format!("std.retaining.din{din}_{d}");
        let deep = if din == 471 { format!("({r}.d - {r}.groove)") }
                   else { format!("({r}.groove - {r}.d)") };
        for claim in [format!("{r}.d == {d}mm"), format!("{deep} > 0.3mm"),
                      format!("abs({r}.m - {r}.t - 0.125mm) < 0.026mm"),
                      format!("{r}.band > {deep} / 2"),
                      format!("{r}.lug - {r}.band / 2 > {r}.hole + 0.4mm")] {
            text += &format!("claim {claim}\n");
        }
    }
    let e = determined(&text);
    assert_eq!(e.value_claims.len(), 5 * (shafts.len() + bores.len()));
    assert!(e.value_claims.iter().all(|c| c.holds));
}

/// **A ring is its band and two eyes, each with its hole through** (#904 C10), on a shaft and in a
/// bore, its hole whole where it reaches into the band; and the groove it takes is the table's
/// width, from the wall the ring stands against toward what it holds.
#[test]
fn a_retaining_ring_is_its_band_and_two_eyes() {
    for (row, [groove, t, band, lug, hole], out) in [
        ("din471_8", [7.6, 0.8, 1.5, 3.2, 1.2], 1.),
        ("din471_20", [19., 1.2, 2.6, 4., 2.], 1.),
        ("din472_24", [25.2, 1.2, 2.6, 4.4, 2.], -1.),
        ("din472_100", [103.5, 3., 8.4, 9.2, 3.5], -1.),
    ] {
        let v = volumes(&format!("unit mm\nuse std\nuse std.retaining\n\
            r := std.retaining.Ring(std.retaining.{row})\n"), &["r.ring.body"]);
        let (near, far): (f64, f64) = (groove / 2., groove / 2. + out * band);
        let eye: f64 = lug - band / 2.;
        let centre = groove / 2. + out * (lug - eye / 2.);
        // each eye past the band, by the arc it takes of each circle about the axis there
        let past = simpson(far, groove / 2. + out * lug, 4000, |r| {
            let cos = (centre * centre + r * r - eye * eye / 4.) / (2. * centre * r);
            2. * r * cos.clamp(-1., 1.).acos()
        }).abs();
        let ring = 320. / 360. * PI * (far * far - near * near).abs();
        let want = t * (ring + 2. * past - PI / 2. * hole * hole);
        assert!((v[0] - want).abs() < 1e-5 * want, "{row}: {v:?} against {want}");
    }
}

/// **A ring stands against the wall of its groove away from what it holds** (#904 C10): the
/// groove's 1.3 mm run from the ring's far side, 4.7 mm down the shaft, back past its near one.
#[test]
fn a_retaining_rings_groove_is_wider_toward_what_it_holds() {
    let e = determined(&FITTED.replace("JOINT", MATES));
    let shaft = built(&e, "shaft").0.solid;
    let cut = PI * (100. - 90.25) * 1.3;
    // the first moment along the axis, of a shaft whose middle is its origin less that groove
    let m = props::moments(&shaft, [0.; 3], 1., [true; 10]);
    assert!((m[3] - 4.05 * cut).abs() < 1e-6 * cut, "{m:?} against {}", 4.05 * cut);
}

/// A shaft 20 across with a hub 30 long on it, a spline of 19 teeth and module 1 seated in the
/// shaft at 13 and broached through the hub: `call` the component and the form it takes, if any.
fn splined(call: &str, es: f64) -> String {
    KEYED.replace("use std.keys", "use std.splines")
        .replace("q not in std.sets.Cylinder(ax, r: 10mm)", "q not in std.sets.Cylinder(ax, r: 9mm)")
        .replace("k := std.keys.Key(std.keys.SIZE, d: 20mm, L: 25mm, through: 32mm)", &format!(
            "k := std.splines.{call}m: 1mm, Z: 19, \
             d: 20mm, L: 20mm, through: 32mm, es: {es}mm)"))
}

/// Half the angle of the space the basic rack of ISO 4156 (module 1, 19 teeth, its flanks `alpha`
/// from the radius, its tip `hf` in from its reference line and rounded `rho` at its corners, stood
/// `shift` out) leaves at the radius `r`: a point of the rack's side `x` out and `w(x)` from its
/// middle stands at `r` when the rack has rolled to `y − w(x)`, the blank turned as far as that is
/// on the pitch circle; the space is what the farthest of them clears.
fn space_at(r: f64, shift: f64, [alpha, hf, rho]: [f64; 3]) -> f64 {
    let (rp, lean) = (9.5, alpha.tan());
    let tip = rp + shift - hf;
    // the corner's round: its centre `rho` in from the crest and as far from the flank
    let middle = PI / 4. - (hf - rho) * lean - rho / alpha.cos();
    let side = |x: f64| {
        let t = x - tip;
        if t >= rho * (1. - alpha.sin()) { return PI / 4. + (x - rp - shift) * lean }
        middle + (rho * rho - (t - rho) * (t - rho)).max(0.).sqrt()
    };
    let n = 4000;
    (0..=n).flat_map(|i| {
        let x = tip + (r - tip) * i as f64 / n as f64;
        let y = (r * r - x * x).max(0.).sqrt();
        [y, -y].map(|y| y.atan2(x) - (y - side(x)) / rp)
    }).fold(0., f64::max)
}

/// `f` over `(a, b)` by Simpson's rule.
fn simpson(a: f64, b: f64, n: usize, f: impl Fn(f64) -> f64) -> f64 {
    let h = (b - a) / n as f64;
    (0..=n).map(|i| {
        let w = if i == 0 || i == n { 1. } else if i % 2 == 1 { 4. } else { 2. };
        w * f(a + i as f64 * h)
    }).sum::<f64>() * h / 3.
}

/// **A spline cuts its teeth in the shaft and its spaces in the hub** (#904 C10), as ISO 4156's
/// basic rack leaves them: the shaft's to the rack's envelope read point by point, its root fillets
/// and all, and the hub's, whose flanks are involutes down to its minor diameter, to the involute's
/// own formula.  The rack's corners are rounds, smooth into its flanks, which the sheet of a
/// prism's cut read as concave and refused.
#[test]
fn a_spline_cuts_the_shaft_and_the_hub_as_its_basic_rack_does() {
    // each form's angle, how far its teeth reach out and its spaces in, its rack's round, and how
    // far in its flank is straight: ISO 4156's figures 3 to 6
    for (form, deg, ha, hf, rho, hs, es) in [
        ("flat30", 30f64, 0.5, 0.75, 0.2, 0.6, 0.), ("flat30", 30., 0.5, 0.75, 0.2, 0.6, -0.05),
        ("fillet30", 30., 0.5, 0.9, 0.4, 0.6, 0.), ("fillet37_5", 37.5, 0.45, 0.7, 0.3, 0.55, 0.),
        ("fillet45", 45., 0.4, 0.6, 0.25, 0.5, -0.05),
    ] {
        let alpha = deg.to_radians();
        // the form most are has a name of its own, by numbers alone
        let call = if es < 0. && form == "flat30" { "Spline(".to_string() }
                   else { format!("FormSpline(std.splines.{form}, ") };
        let v = volumes(&splined(&call, es), &["shaft", "hub"]);
        let shift = es / 2. / alpha.tan();
        // the shaft turned to its major diameter over the teeth, less nineteen spaces
        let (root, tip) = (9.5 - hf + shift, 9.5 + ha + shift);
        let spaces = 19. * simpson(root, tip, 2000,
                                   |r| 2. * space_at(r, shift, [alpha, hf, rho]) * r);
        let shaft = PI * 100. * 60. - 20. * (PI * (100. - tip * tip) + spaces);
        assert!((v[0] - shaft).abs() < 2e-6 * shaft,
                "{form} {es}: the shaft {} against {shaft}", v[0]);
        // the hub: a disc to the minor diameter, and from there nineteen spaces to the major, each
        // as wide at `r` as a tooth: half a pitch at the pitch circle, less by the involute
        let rb = 9.5 * alpha.cos();
        let roll = 9.5 * alpha.sin() - hs / alpha.sin();
        let minor = (rb * rb + roll * roll).sqrt() + 0.1;
        let inv = |a: f64| a.tan() - a;
        let half = |r: f64| PI / 38. + inv(alpha) - inv((rb / r).acos());
        let teeth = 19. * simpson(minor, 9.5 + hf, 2000, |r| 2. * half(r) * r);
        let hub = PI * 400. * 30. - 30. * (PI * minor * minor + teeth);
        assert!((v[1] - hub).abs() < 2e-6 * hub, "{form} {es}: the hub {} against {hub}", v[1]);
    }
}

/// A rod 60 long and a nut 30 deep on it, joined by the thread `size`, cut past both parts' ends:
/// the rod turned to the diameter the thread's crests are at, the nut bored to its own's.
fn threaded(size: &str, hand: i32, fit: &str) -> String {
    KEYED.replace("use std.keys", "use std.threads")
        .replace("q | q in std.sets.Cylinder(ax, r: 10mm)", "q | q in std.sets.Cylinder(ax, r: k.major / 2)")
        .replace("q not in std.sets.Cylinder(ax, r: 10mm)", "q not in std.sets.Cylinder(ax, r: k.minor / 2)")
        .replace("k := std.keys.Key(std.keys.SIZE, d: 20mm, L: 25mm, through: 32mm)", &format!(
            "k := std.threads.Thread(std.threads.{size}, L: 100mm, through: 100mm, hand: {hand}{fit})"))
}

/// **A thread cuts the rod and the nut to ISO 68-1's basic profile** (#904 C10), right-handed and
/// left, coarse and fine, each part's stood off it by its deviation ([0.307]): every section along
/// the axis has the one profile, so each part's volume is its cylinder's less the profile's own
/// area turned, `∫ 2πr w(r) dr / P` a length.
#[test]
fn a_thread_cuts_the_rod_and_the_nut_to_the_basic_profile() {
    let loose = ", es: -std.threads.m10x1_25.g, EI: std.threads.m10x1_25.g";
    for (size, d, p, hand, fit, g) in [
        ("m20", 20., 2.5, 1, "", 0.), ("m20", 20., 2.5, -1, "", 0.),
        ("bsa", 34.798, 25.4 / 24., -1, "", 0.), ("m10x1_25", 10., 1.25, 1, loose, 0.028),
    ] {
        let v = volumes(&threaded(size, hand, fit), &["shaft", "hub"]);
        let (lean, deep) = ((PI / 6.).tan(), 5. / 16. * 3f64.sqrt() * p);
        let major = (d - g) / 2.;
        let minor = major - deep;
        let rod = PI * major * major * 60.
            - 60. / p * simpson(minor, major, 2, |r| 2. * PI * r * (p / 4. + 2. * (r - minor) * lean));
        assert!((v[0] - rod).abs() < 1e-7 * rod, "{size} {hand}: the rod {} against {rod}", v[0]);
        let major = (d + g) / 2.;
        let minor = major - deep;
        let nut = PI * (400. - minor * minor) * 30.
            - 30. / p * simpson(minor, major, 2, |r| 2. * PI * r * (p / 8. + 2. * (major - r) * lean));
        assert!((v[1] - nut).abs() < 1e-7 * nut, "{size} {hand}: the nut {} against {nut}", v[1]);
    }
}

/// **A shaft seal seated in a housing's face cuts the bore it is pressed in** (#904 C10), 0.9 mm
/// deeper than a seal no wider than 10 mm and 1.2 deeper than a wider one, its mouth chamfered, and
/// stands in it with its outer face the housing's.
#[test]
fn a_lip_seal_seated_in_a_housing_cuts_its_bore() {
    let src = "unit mm
use std
use std.sets
use std.seals
use std.ports
use std.ports (seats_in)
use std.place (vertical)

in std.front {
  up := point
  construction ax := line(std.origin, up)
  vertical ax
  length(10mm) ax
  std.origin distance(>= 0mm, along: v) up
}
housing := solid({ q | q in std.sets.Cylinder(ax, r: 30mm)
                       q not in std.sets.Cylinder(ax, r: 12mm)
                       std.origin distance(in: (-30mm, 5mm), along: ax) q })
st := std.ports.Station(ax, std.origin, d: 5mm, toward: std.z, east: std.x, host: housing)
s := std.seals.LipSeal(std.seals.seal20x35x7)
s.seat seats_in st.seat
probe := solid({ q | q in s.body
                     std.origin distance(in: (-2mm, 5mm), along: ax) q })
";
    let wide = src.replace("ax, r: 30mm", "ax, r: 90mm").replace("ax, r: 12mm", "ax, r: 60mm")
        .replace("seal20x35x7", "seal100x125x12").replace("in: (-2mm, 5mm)", "in: (-7mm, 5mm)");
    for (text, [out, bore, r, shaft, b, deep, lead]) in [
        (src, [30., 12., 17.5, 10., 7., 7.9, 0.85]),
        (&wide, [90., 60., 62.5, 50., 12., 13.2, 1.35f64]),
    ] {
        let v = volumes(text, &["housing", "s.body", "probe"]);
        let m = r + lead * 20f64.to_radians().tan();
        let mouth = PI * lead * (m * m + m * r + r * r) / 3. - PI * r * r * lead;
        let housing = PI * (out * out - bore * bore) * 35.
            - PI * (r * r - bore * bore) * deep - mouth;
        let seal = PI * (r * r - shaft * shaft) * b;
        for (got, want) in v.iter().zip([housing, seal, seal]) {
            assert!((got - want).abs() < 1e-7 * want, "{v:?} against {housing} and {seal}");
        }
    }
}
