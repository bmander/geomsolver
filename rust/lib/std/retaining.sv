// Retaining rings (DIN 471 on a shaft, DIN 472 in a bore), drawn about their own axis, `std.z`,
// their mid-plane their frame's `std.top`, each with its ports: `face` (−z, its normal out of the
// ring), which abuts what it holds, and `seat`, the groove it takes in what it is fitted to.  A
// shaft's groove is smaller across than the shaft and a bore's larger than the bore, which says
// which way a row's ring runs from its groove, so one `Ring` draws either.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut, union)
use std.place (left_of)
use std.ports

// A ring's size, as the table gives it: the shaft or bore `d` it is for; its groove's diameter
// `groove` (d2) and width `m`; its thickness `t` (s), its radial width `band` opposite the gap (b)
// and `lug` at the eyes (a, the most it may be), and its eyes' `hole` (d5, the least).
interface RingSize { d: Length, groove: Length, m: Length, t: Length, band: Length, lug: Length,
                     hole: Length }

// DIN 471, normal type, for shafts from 8 to 100 mm; two published tables of the standard agree
// in every number here.
din471_8 := {d: 8mm, groove: 7.6mm, m: 0.9mm, t: 0.8mm, band: 1.5mm, lug: 3.2mm, hole: 1.2mm}
din471_9 := {d: 9mm, groove: 8.6mm, m: 1.1mm, t: 1mm, band: 1.7mm, lug: 3.3mm, hole: 1.2mm}
din471_10 := {d: 10mm, groove: 9.6mm, m: 1.1mm, t: 1mm, band: 1.8mm, lug: 3.3mm, hole: 1.5mm}
din471_11 := {d: 11mm, groove: 10.5mm, m: 1.1mm, t: 1mm, band: 1.8mm, lug: 3.3mm, hole: 1.5mm}
din471_12 := {d: 12mm, groove: 11.5mm, m: 1.1mm, t: 1mm, band: 1.8mm, lug: 3.3mm, hole: 1.7mm}
din471_13 := {d: 13mm, groove: 12.4mm, m: 1.1mm, t: 1mm, band: 2mm, lug: 3.4mm, hole: 1.7mm}
din471_14 := {d: 14mm, groove: 13.4mm, m: 1.1mm, t: 1mm, band: 2.1mm, lug: 3.5mm, hole: 1.7mm}
din471_15 := {d: 15mm, groove: 14.3mm, m: 1.1mm, t: 1mm, band: 2.2mm, lug: 3.6mm, hole: 1.7mm}
din471_16 := {d: 16mm, groove: 15.2mm, m: 1.1mm, t: 1mm, band: 2.2mm, lug: 3.7mm, hole: 1.7mm}
din471_17 := {d: 17mm, groove: 16.2mm, m: 1.1mm, t: 1mm, band: 2.3mm, lug: 3.8mm, hole: 1.7mm}
din471_18 := {d: 18mm, groove: 17mm, m: 1.3mm, t: 1.2mm, band: 2.4mm, lug: 3.9mm, hole: 2mm}
din471_19 := {d: 19mm, groove: 18mm, m: 1.3mm, t: 1.2mm, band: 2.5mm, lug: 3.9mm, hole: 2mm}
din471_20 := {d: 20mm, groove: 19mm, m: 1.3mm, t: 1.2mm, band: 2.6mm, lug: 4mm, hole: 2mm}
din471_21 := {d: 21mm, groove: 20mm, m: 1.3mm, t: 1.2mm, band: 2.7mm, lug: 4.1mm, hole: 2mm}
din471_22 := {d: 22mm, groove: 21mm, m: 1.3mm, t: 1.2mm, band: 2.8mm, lug: 4.2mm, hole: 2mm}
din471_24 := {d: 24mm, groove: 22.9mm, m: 1.3mm, t: 1.2mm, band: 3mm, lug: 4.4mm, hole: 2mm}
din471_25 := {d: 25mm, groove: 23.9mm, m: 1.3mm, t: 1.2mm, band: 3mm, lug: 4.4mm, hole: 2mm}
din471_26 := {d: 26mm, groove: 24.9mm, m: 1.3mm, t: 1.2mm, band: 3.1mm, lug: 4.5mm, hole: 2mm}
din471_28 := {d: 28mm, groove: 26.6mm, m: 1.6mm, t: 1.5mm, band: 3.2mm, lug: 4.7mm, hole: 2mm}
din471_29 := {d: 29mm, groove: 27.6mm, m: 1.6mm, t: 1.5mm, band: 3.4mm, lug: 4.8mm, hole: 2mm}
din471_30 := {d: 30mm, groove: 28.6mm, m: 1.6mm, t: 1.5mm, band: 3.5mm, lug: 5mm, hole: 2mm}
din471_32 := {d: 32mm, groove: 30.3mm, m: 1.6mm, t: 1.5mm, band: 3.6mm, lug: 5.2mm, hole: 2.5mm}
din471_34 := {d: 34mm, groove: 32.3mm, m: 1.6mm, t: 1.5mm, band: 3.8mm, lug: 5.4mm, hole: 2.5mm}
din471_35 := {d: 35mm, groove: 33mm, m: 1.6mm, t: 1.5mm, band: 3.9mm, lug: 5.6mm, hole: 2.5mm}
din471_36 := {d: 36mm, groove: 34mm, m: 1.85mm, t: 1.75mm, band: 4mm, lug: 5.6mm, hole: 2.5mm}
din471_38 := {d: 38mm, groove: 36mm, m: 1.85mm, t: 1.75mm, band: 4.2mm, lug: 5.8mm, hole: 2.5mm}
din471_40 := {d: 40mm, groove: 37.5mm, m: 1.85mm, t: 1.75mm, band: 4.4mm, lug: 6mm, hole: 2.5mm}
din471_42 := {d: 42mm, groove: 39.5mm, m: 1.85mm, t: 1.75mm, band: 4.5mm, lug: 6.5mm, hole: 2.5mm}
din471_45 := {d: 45mm, groove: 42.5mm, m: 1.85mm, t: 1.75mm, band: 4.7mm, lug: 6.7mm, hole: 2.5mm}
din471_48 := {d: 48mm, groove: 45.5mm, m: 1.85mm, t: 1.75mm, band: 5mm, lug: 6.9mm, hole: 2.5mm}
din471_50 := {d: 50mm, groove: 47mm, m: 2.15mm, t: 2mm, band: 5.1mm, lug: 6.9mm, hole: 2.5mm}
din471_52 := {d: 52mm, groove: 49mm, m: 2.15mm, t: 2mm, band: 5.2mm, lug: 7mm, hole: 2.5mm}
din471_55 := {d: 55mm, groove: 52mm, m: 2.15mm, t: 2mm, band: 5.4mm, lug: 7.2mm, hole: 2.5mm}
din471_56 := {d: 56mm, groove: 53mm, m: 2.15mm, t: 2mm, band: 5.5mm, lug: 7.3mm, hole: 2.5mm}
din471_58 := {d: 58mm, groove: 55mm, m: 2.15mm, t: 2mm, band: 5.6mm, lug: 7.3mm, hole: 2.5mm}
din471_60 := {d: 60mm, groove: 57mm, m: 2.15mm, t: 2mm, band: 5.8mm, lug: 7.4mm, hole: 2.5mm}
din471_62 := {d: 62mm, groove: 59mm, m: 2.15mm, t: 2mm, band: 6mm, lug: 7.5mm, hole: 2.5mm}
din471_63 := {d: 63mm, groove: 60mm, m: 2.15mm, t: 2mm, band: 6.2mm, lug: 7.6mm, hole: 2.5mm}
din471_65 := {d: 65mm, groove: 62mm, m: 2.65mm, t: 2.5mm, band: 6.3mm, lug: 7.8mm, hole: 3mm}
din471_68 := {d: 68mm, groove: 65mm, m: 2.65mm, t: 2.5mm, band: 6.5mm, lug: 8mm, hole: 3mm}
din471_70 := {d: 70mm, groove: 67mm, m: 2.65mm, t: 2.5mm, band: 6.6mm, lug: 8.1mm, hole: 3mm}
din471_72 := {d: 72mm, groove: 69mm, m: 2.65mm, t: 2.5mm, band: 6.8mm, lug: 8.2mm, hole: 3mm}
din471_75 := {d: 75mm, groove: 72mm, m: 2.65mm, t: 2.5mm, band: 7mm, lug: 8.4mm, hole: 3mm}
din471_78 := {d: 78mm, groove: 75mm, m: 2.65mm, t: 2.5mm, band: 7.3mm, lug: 8.6mm, hole: 3mm}
din471_80 := {d: 80mm, groove: 76.5mm, m: 2.65mm, t: 2.5mm, band: 7.4mm, lug: 8.6mm, hole: 3mm}
din471_82 := {d: 82mm, groove: 78.5mm, m: 2.65mm, t: 2.5mm, band: 7.6mm, lug: 8.7mm, hole: 3mm}
din471_85 := {d: 85mm, groove: 81.5mm, m: 3.15mm, t: 3mm, band: 7.8mm, lug: 8.7mm, hole: 3.5mm}
din471_88 := {d: 88mm, groove: 84.5mm, m: 3.15mm, t: 3mm, band: 8mm, lug: 8.8mm, hole: 3.5mm}
din471_90 := {d: 90mm, groove: 86.5mm, m: 3.15mm, t: 3mm, band: 8.2mm, lug: 8.8mm, hole: 3.5mm}
din471_95 := {d: 95mm, groove: 91.5mm, m: 3.15mm, t: 3mm, band: 8.6mm, lug: 9.4mm, hole: 3.5mm}
din471_100 := {d: 100mm, groove: 96.5mm, m: 3.15mm, t: 3mm, band: 9mm, lug: 9.6mm, hole: 3.5mm}

// DIN 472, normal type, for bores from 10 to 100 mm; two published tables of the standard agree in
// every number here.  Bores of 78 and 82 mm are left out, where they do not.
din472_10 := {d: 10mm, groove: 10.4mm, m: 1.1mm, t: 1mm, band: 1.4mm, lug: 3.2mm, hole: 1.2mm}
din472_11 := {d: 11mm, groove: 11.4mm, m: 1.1mm, t: 1mm, band: 1.5mm, lug: 3.3mm, hole: 1.2mm}
din472_12 := {d: 12mm, groove: 12.5mm, m: 1.1mm, t: 1mm, band: 1.7mm, lug: 3.4mm, hole: 1.5mm}
din472_13 := {d: 13mm, groove: 13.6mm, m: 1.1mm, t: 1mm, band: 1.8mm, lug: 3.6mm, hole: 1.5mm}
din472_14 := {d: 14mm, groove: 14.6mm, m: 1.1mm, t: 1mm, band: 1.9mm, lug: 3.7mm, hole: 1.7mm}
din472_15 := {d: 15mm, groove: 15.7mm, m: 1.1mm, t: 1mm, band: 2mm, lug: 3.7mm, hole: 1.7mm}
din472_16 := {d: 16mm, groove: 16.8mm, m: 1.1mm, t: 1mm, band: 2mm, lug: 3.8mm, hole: 1.7mm}
din472_17 := {d: 17mm, groove: 17.8mm, m: 1.1mm, t: 1mm, band: 2.1mm, lug: 3.9mm, hole: 1.7mm}
din472_18 := {d: 18mm, groove: 19mm, m: 1.1mm, t: 1mm, band: 2.2mm, lug: 4.1mm, hole: 2mm}
din472_19 := {d: 19mm, groove: 20mm, m: 1.1mm, t: 1mm, band: 2.2mm, lug: 4.1mm, hole: 2mm}
din472_20 := {d: 20mm, groove: 21mm, m: 1.1mm, t: 1mm, band: 2.3mm, lug: 4.2mm, hole: 2mm}
din472_21 := {d: 21mm, groove: 22mm, m: 1.1mm, t: 1mm, band: 2.4mm, lug: 4.2mm, hole: 2mm}
din472_22 := {d: 22mm, groove: 23mm, m: 1.1mm, t: 1mm, band: 2.5mm, lug: 4.2mm, hole: 2mm}
din472_24 := {d: 24mm, groove: 25.2mm, m: 1.3mm, t: 1.2mm, band: 2.6mm, lug: 4.4mm, hole: 2mm}
din472_25 := {d: 25mm, groove: 26.2mm, m: 1.3mm, t: 1.2mm, band: 2.7mm, lug: 4.5mm, hole: 2mm}
din472_26 := {d: 26mm, groove: 27.2mm, m: 1.3mm, t: 1.2mm, band: 2.8mm, lug: 4.7mm, hole: 2mm}
din472_28 := {d: 28mm, groove: 29.4mm, m: 1.3mm, t: 1.2mm, band: 2.9mm, lug: 4.8mm, hole: 2mm}
din472_30 := {d: 30mm, groove: 31.4mm, m: 1.3mm, t: 1.2mm, band: 3mm, lug: 4.8mm, hole: 2mm}
din472_31 := {d: 31mm, groove: 32.7mm, m: 1.3mm, t: 1.2mm, band: 3.2mm, lug: 5.2mm, hole: 2.5mm}
din472_32 := {d: 32mm, groove: 33.7mm, m: 1.3mm, t: 1.2mm, band: 3.2mm, lug: 5.4mm, hole: 2.5mm}
din472_34 := {d: 34mm, groove: 35.7mm, m: 1.6mm, t: 1.5mm, band: 3.3mm, lug: 5.4mm, hole: 2.5mm}
din472_35 := {d: 35mm, groove: 37mm, m: 1.6mm, t: 1.5mm, band: 3.4mm, lug: 5.4mm, hole: 2.5mm}
din472_36 := {d: 36mm, groove: 38mm, m: 1.6mm, t: 1.5mm, band: 3.5mm, lug: 5.4mm, hole: 2.5mm}
din472_37 := {d: 37mm, groove: 39mm, m: 1.6mm, t: 1.5mm, band: 3.7mm, lug: 5.5mm, hole: 2.5mm}
din472_38 := {d: 38mm, groove: 40mm, m: 1.6mm, t: 1.5mm, band: 3.7mm, lug: 5.5mm, hole: 2.5mm}
din472_40 := {d: 40mm, groove: 42.5mm, m: 1.85mm, t: 1.75mm, band: 3.9mm, lug: 5.8mm, hole: 2.5mm}
din472_42 := {d: 42mm, groove: 44.5mm, m: 1.85mm, t: 1.75mm, band: 4.1mm, lug: 5.9mm, hole: 2.5mm}
din472_45 := {d: 45mm, groove: 47.5mm, m: 1.85mm, t: 1.75mm, band: 4.3mm, lug: 6.2mm, hole: 2.5mm}
din472_47 := {d: 47mm, groove: 49.5mm, m: 1.85mm, t: 1.75mm, band: 4.4mm, lug: 6.4mm, hole: 2.5mm}
din472_48 := {d: 48mm, groove: 50.5mm, m: 1.85mm, t: 1.75mm, band: 4.5mm, lug: 6.4mm, hole: 2.5mm}
din472_50 := {d: 50mm, groove: 53mm, m: 2.15mm, t: 2mm, band: 4.6mm, lug: 6.5mm, hole: 2.5mm}
din472_52 := {d: 52mm, groove: 55mm, m: 2.15mm, t: 2mm, band: 4.7mm, lug: 6.7mm, hole: 2.5mm}
din472_55 := {d: 55mm, groove: 58mm, m: 2.15mm, t: 2mm, band: 5mm, lug: 6.8mm, hole: 2.5mm}
din472_56 := {d: 56mm, groove: 59mm, m: 2.15mm, t: 2mm, band: 5.1mm, lug: 6.8mm, hole: 2.5mm}
din472_58 := {d: 58mm, groove: 61mm, m: 2.15mm, t: 2mm, band: 5.2mm, lug: 6.9mm, hole: 2.5mm}
din472_60 := {d: 60mm, groove: 63mm, m: 2.15mm, t: 2mm, band: 5.4mm, lug: 7.3mm, hole: 2.5mm}
din472_62 := {d: 62mm, groove: 65mm, m: 2.15mm, t: 2mm, band: 5.5mm, lug: 7.3mm, hole: 2.5mm}
din472_63 := {d: 63mm, groove: 66mm, m: 2.15mm, t: 2mm, band: 5.6mm, lug: 7.3mm, hole: 2.5mm}
din472_65 := {d: 65mm, groove: 68mm, m: 2.65mm, t: 2.5mm, band: 5.8mm, lug: 7.6mm, hole: 3mm}
din472_68 := {d: 68mm, groove: 71mm, m: 2.65mm, t: 2.5mm, band: 6.1mm, lug: 7.8mm, hole: 3mm}
din472_70 := {d: 70mm, groove: 73mm, m: 2.65mm, t: 2.5mm, band: 6.2mm, lug: 7.8mm, hole: 3mm}
din472_72 := {d: 72mm, groove: 75mm, m: 2.65mm, t: 2.5mm, band: 6.4mm, lug: 7.8mm, hole: 3mm}
din472_75 := {d: 75mm, groove: 78mm, m: 2.65mm, t: 2.5mm, band: 6.6mm, lug: 7.8mm, hole: 3mm}
din472_80 := {d: 80mm, groove: 83.5mm, m: 2.65mm, t: 2.5mm, band: 7mm, lug: 8.5mm, hole: 3mm}
din472_85 := {d: 85mm, groove: 88.5mm, m: 3.15mm, t: 3mm, band: 7.2mm, lug: 8.6mm, hole: 3.5mm}
din472_88 := {d: 88mm, groove: 91.5mm, m: 3.15mm, t: 3mm, band: 7.4mm, lug: 8.6mm, hole: 3.5mm}
din472_90 := {d: 90mm, groove: 93.5mm, m: 3.15mm, t: 3mm, band: 7.6mm, lug: 8.6mm, hole: 3.5mm}
din472_92 := {d: 92mm, groove: 95.5mm, m: 3.15mm, t: 3mm, band: 7.8mm, lug: 8.7mm, hole: 3.5mm}
din472_95 := {d: 95mm, groove: 98.5mm, m: 3.15mm, t: 3mm, band: 8.1mm, lug: 8.8mm, hole: 3.5mm}
din472_98 := {d: 98mm, groove: 101.5mm, m: 3.15mm, t: 3mm, band: 8.3mm, lug: 9mm, hole: 3.5mm}
din472_100 := {d: 100mm, groove: 103.5mm, m: 3.15mm, t: 3mm, band: 8.4mm, lug: 9.2mm, hole: 3.5mm}

// A retaining ring: a flat ring from `r_in` to `r_out`, `t` thick, open `gap` across its ends
// toward −x, with an eye either side of the gap on the circle `r_eye`, each `eye` across with a
// hole `hole` across for the pliers.
component RetainingRing(r_in: Length, r_out: Length, t: Length, gap: Angle, r_eye: Length,
                        eye: Length, hole: Length) {
  // the eyes stand clear of the ring's ends, turned this much past them: a tenth of an eye more
  // than would only touch, where a sliver of the band would be left between the two
  eye_turn := asin(0.6 * eye / r_eye)
  in std.top {
    o := point
    o coincident std.top.origin
    west := point
    west left_of(d: 10mm) o
    construction back := line(o, west)
    a_in := point
    a_out := point
    b_in := point
    b_out := point
    construction end_a := line(o, a_out)
    construction end_b := line(o, b_out)
    a_in coincident end_a
    b_in coincident end_b
    back angle(-gap / 2) end_a
    back angle(gap / 2) end_b
    outer := arc(center: o, start: b_out, end: a_out)
    // the band's inside, turned clockwise: the ring is notched there by most of a turn
    inner := arc(center: o, start: a_in, end: b_in, sense: cw)
    radius(r_out) outer
    radius(r_in) inner
    o distance(>= 0mm, along: end_a) a_in
    o distance(>= 0mm, along: end_b) b_in
    e_a := point
    e_b := point
    construction to_ea := line(o, e_a)
    construction to_eb := line(o, e_b)
    o distance(r_eye) e_a
    o distance(r_eye) e_b
    back angle(-gap / 2 - eye_turn) to_ea
    back angle(gap / 2 + eye_turn) to_eb
    eye_a := circle(center: e_a)
    eye_b := circle(center: e_b)
    radius(eye / 2) eye_a
    radius(eye / 2) eye_b
    side_a := line(a_out, a_in)
    side_b := line(b_in, b_out)
    hole_a := circle(center: e_a)
    hole_b := circle(center: e_b)
    radius(hole / 2) hole_a
    radius(hole / 2) hole_b
  }
  body := solid(std.solids.Prism(face(outer, side_a, inner, side_b), from: -t / 2, to: t / 2))
  construction eyes_a := solid(std.solids.Prism(face(eye_a), from: -t / 2, to: t / 2))
  construction eyes_b := solid(std.solids.Prism(face(eye_b), from: -t / 2, to: t / 2))
  eyes_a union body
  eyes_b union body
  // a hole may reach into the band, so it is cut from both
  construction pin_a := solid(std.solids.Prism(face(hole_a), from: -t, to: t))
  construction pin_b := solid(std.solids.Prism(face(hole_b), from: -t, to: t))
  pin_a cut body
  pin_b cut body
}

// A retaining ring of size `s` and its ports: its `seat`, the groove it takes in what it is
// fitted to — `m` wide, the ring against the wall that bears it, the one away from what it holds,
// and as deep as its band — and its `face`, `t / 2` down its axis.  The shape of the eyes is the
// maker's (DIN 471): each is drawn round, from the middle of the band to the lug's end.
component Ring(s: RingSize) {
  out := (s.d - s.groove) / abs(s.d - s.groove)      // 1 about a shaft, -1 in a bore
  r_far := s.groove / 2 + out * s.band
  r_in := min(s.groove / 2, r_far)
  r_out := max(s.groove / 2, r_far)
  eye := s.lug - s.band / 2
  ring := RetainingRing(r_in: r_in, r_out: r_out, t: s.t, gap: 40deg,
    r_eye: s.groove / 2 + out * (s.lug - eye / 2), eye: eye, hole: s.hole)
  in std.front {
    up := point
    construction ax := line(std.origin, up)
    std.origin distance(0mm, along: u) up
    std.origin distance(10mm, along: v) up
  }
  construction groove := solid({ q | q in std.sets.Cylinder(ax, r: r_out)
                                     q not in std.sets.Cylinder(ax, r: r_in)
                                     std.origin distance(in: (s.t / 2 - s.m, s.t / 2),
                                                         along: ax) q })
  down := axis
  down parallel(sense: opposite) std.z
  std.origin coincident down
  ff := std.ports.FrameOn(std.z, std.origin, d: -s.t / 2, toward: down, east: std.x)
  seat := {at: std.top, groove: groove}
  face := {at: ff.at}
}
