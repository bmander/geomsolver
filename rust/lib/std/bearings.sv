// Deep-groove ball bearings (ISO 15), drawn about their own axis, `std.z`, their mid-plane their
// frame's `std.top`, each with its ports: `od` (seated in a housing, the room it takes there),
// and its two sides `left` (−z) and `right` (+z), each a face whose normal runs out of the bearing.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut, union)
use std.place (vertical, right_of, offset)
use std.ports
use std.ports (seats_in, abuts, grooves)
use std.retaining

// A bearing's size, as the table gives it: bore `d`, outside `D`, width `B`.
interface BearingSize { d: Length, D: Length, B: Length }

// ISO 15's boundary dimensions for bores from 10 to 100 mm, a row by its maker's number, read from
// Koyo's catalogue (CAT.203EX) and checked against a second table. 6819 is not here: the catalogue
// lists none.
// Dimension series 18, the thinnest (ISO's 618).
b6800 := {d: 10mm, D: 19mm, B: 5mm}
b6801 := {d: 12mm, D: 21mm, B: 5mm}
b6802 := {d: 15mm, D: 24mm, B: 5mm}
b6803 := {d: 17mm, D: 26mm, B: 5mm}
b6804 := {d: 20mm, D: 32mm, B: 7mm}
b6805 := {d: 25mm, D: 37mm, B: 7mm}
b6806 := {d: 30mm, D: 42mm, B: 7mm}
b6807 := {d: 35mm, D: 47mm, B: 7mm}
b6808 := {d: 40mm, D: 52mm, B: 7mm}
b6809 := {d: 45mm, D: 58mm, B: 7mm}
b6810 := {d: 50mm, D: 65mm, B: 7mm}
b6811 := {d: 55mm, D: 72mm, B: 9mm}
b6812 := {d: 60mm, D: 78mm, B: 10mm}
b6813 := {d: 65mm, D: 85mm, B: 10mm}
b6814 := {d: 70mm, D: 90mm, B: 10mm}
b6815 := {d: 75mm, D: 95mm, B: 10mm}
b6816 := {d: 80mm, D: 100mm, B: 10mm}
b6817 := {d: 85mm, D: 110mm, B: 13mm}
b6818 := {d: 90mm, D: 115mm, B: 13mm}
b6820 := {d: 100mm, D: 125mm, B: 13mm}
// Dimension series 19 (ISO's 619).
b6900 := {d: 10mm, D: 22mm, B: 6mm}
b6901 := {d: 12mm, D: 24mm, B: 6mm}
b6902 := {d: 15mm, D: 28mm, B: 7mm}
b6903 := {d: 17mm, D: 30mm, B: 7mm}
b6904 := {d: 20mm, D: 37mm, B: 9mm}
b6905 := {d: 25mm, D: 42mm, B: 9mm}
b6906 := {d: 30mm, D: 47mm, B: 9mm}
b6907 := {d: 35mm, D: 55mm, B: 10mm}
b6908 := {d: 40mm, D: 62mm, B: 12mm}
b6909 := {d: 45mm, D: 68mm, B: 12mm}
b6910 := {d: 50mm, D: 72mm, B: 12mm}
b6911 := {d: 55mm, D: 80mm, B: 13mm}
b6912 := {d: 60mm, D: 85mm, B: 13mm}
b6913 := {d: 65mm, D: 90mm, B: 13mm}
b6914 := {d: 70mm, D: 100mm, B: 16mm}
b6915 := {d: 75mm, D: 105mm, B: 16mm}
b6916 := {d: 80mm, D: 110mm, B: 16mm}
b6917 := {d: 85mm, D: 120mm, B: 18mm}
b6918 := {d: 90mm, D: 125mm, B: 18mm}
b6919 := {d: 95mm, D: 130mm, B: 18mm}
b6920 := {d: 100mm, D: 140mm, B: 20mm}
// Dimension series 10.
b6000 := {d: 10mm, D: 26mm, B: 8mm}
b6001 := {d: 12mm, D: 28mm, B: 8mm}
b6002 := {d: 15mm, D: 32mm, B: 9mm}
b6003 := {d: 17mm, D: 35mm, B: 10mm}
b6004 := {d: 20mm, D: 42mm, B: 12mm}
b6005 := {d: 25mm, D: 47mm, B: 12mm}
b6006 := {d: 30mm, D: 55mm, B: 13mm}
b6007 := {d: 35mm, D: 62mm, B: 14mm}
b6008 := {d: 40mm, D: 68mm, B: 15mm}
b6009 := {d: 45mm, D: 75mm, B: 16mm}
b6010 := {d: 50mm, D: 80mm, B: 16mm}
b6011 := {d: 55mm, D: 90mm, B: 18mm}
b6012 := {d: 60mm, D: 95mm, B: 18mm}
b6013 := {d: 65mm, D: 100mm, B: 18mm}
b6014 := {d: 70mm, D: 110mm, B: 20mm}
b6015 := {d: 75mm, D: 115mm, B: 20mm}
b6016 := {d: 80mm, D: 125mm, B: 22mm}
b6017 := {d: 85mm, D: 130mm, B: 22mm}
b6018 := {d: 90mm, D: 140mm, B: 24mm}
b6019 := {d: 95mm, D: 145mm, B: 24mm}
b6020 := {d: 100mm, D: 150mm, B: 24mm}
// Dimension series 02.
b6200 := {d: 10mm, D: 30mm, B: 9mm}
b6201 := {d: 12mm, D: 32mm, B: 10mm}
b6202 := {d: 15mm, D: 35mm, B: 11mm}
b6203 := {d: 17mm, D: 40mm, B: 12mm}
b6204 := {d: 20mm, D: 47mm, B: 14mm}
b6205 := {d: 25mm, D: 52mm, B: 15mm}
b6206 := {d: 30mm, D: 62mm, B: 16mm}
b6207 := {d: 35mm, D: 72mm, B: 17mm}
b6208 := {d: 40mm, D: 80mm, B: 18mm}
b6209 := {d: 45mm, D: 85mm, B: 19mm}
b6210 := {d: 50mm, D: 90mm, B: 20mm}
b6211 := {d: 55mm, D: 100mm, B: 21mm}
b6212 := {d: 60mm, D: 110mm, B: 22mm}
b6213 := {d: 65mm, D: 120mm, B: 23mm}
b6214 := {d: 70mm, D: 125mm, B: 24mm}
b6215 := {d: 75mm, D: 130mm, B: 25mm}
b6216 := {d: 80mm, D: 140mm, B: 26mm}
b6217 := {d: 85mm, D: 150mm, B: 28mm}
b6218 := {d: 90mm, D: 160mm, B: 30mm}
b6219 := {d: 95mm, D: 170mm, B: 32mm}
b6220 := {d: 100mm, D: 180mm, B: 34mm}
// Dimension series 03, the heaviest here.
b6300 := {d: 10mm, D: 35mm, B: 11mm}
b6301 := {d: 12mm, D: 37mm, B: 12mm}
b6302 := {d: 15mm, D: 42mm, B: 13mm}
b6303 := {d: 17mm, D: 47mm, B: 14mm}
b6304 := {d: 20mm, D: 52mm, B: 15mm}
b6305 := {d: 25mm, D: 62mm, B: 17mm}
b6306 := {d: 30mm, D: 72mm, B: 19mm}
b6307 := {d: 35mm, D: 80mm, B: 21mm}
b6308 := {d: 40mm, D: 90mm, B: 23mm}
b6309 := {d: 45mm, D: 100mm, B: 25mm}
b6310 := {d: 50mm, D: 110mm, B: 27mm}
b6311 := {d: 55mm, D: 120mm, B: 29mm}
b6312 := {d: 60mm, D: 130mm, B: 31mm}
b6313 := {d: 65mm, D: 140mm, B: 33mm}
b6314 := {d: 70mm, D: 150mm, B: 35mm}
b6315 := {d: 75mm, D: 160mm, B: 37mm}
b6316 := {d: 80mm, D: 170mm, B: 39mm}
b6317 := {d: 85mm, D: 180mm, B: 41mm}
b6318 := {d: 90mm, D: 190mm, B: 43mm}
b6319 := {d: 95mm, D: 200mm, B: 45mm}
b6320 := {d: 100mm, D: 215mm, B: 47mm}

// A rectangle in the view `o` is drawn in, by its corners' ordinates from `o`: a turned part's
// section, a radius out (`x0` to `x1`) and a station along the axis (`y0` to `y1`).
component Section(o: point, x0: Length, y0: Length, x1: Length, y1: Length) gives (profile: path) {
  a := point
  b := point
  c := point
  d := point
  profile := (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) ->
             (da := line(d, a)) -> close
  a offset(dx: x0, dy: y0) o
  b offset(dx: x1, dy: y0) o
  c offset(dx: x1, dy: y1) o
  d offset(dx: x0, dy: y1) o
}

// A deep-groove ball bearing of size `s`, its balls on the pitch circle midway between bore and
// outside.  ISO 15 gives a bearing's outside alone and leaves its balls to the maker, so they are
// drawn by a rule: each 0.3 of the depth between bore and outside across, and as many as fill 0.6
// of the pitch circle, to the nearest (a 6204's eight, a 6205's nine).  Each ring is its section
// turned about the axis, the ball's track grooved into it a little wider than the ball; the cage
// and seals are not drawn.
component Bearing(s: BearingSize)
    gives (d: Length, D: Length, B: Length, inner_ring: solid, outer_ring: solid, ball_set: solid,
           od: std.ports.Seated, left: std.ports.Flat, right: std.ports.Flat) {
  d := s.d
  D := s.D
  B := s.B
  dw := 0.3 * (D - d)
  dm := (d + D) / 2
  balls := floor(0.6 * pi * dm / dw + 0.5)
  shoulder := 0.35 * dw                // each ring's shoulder, either side of the pitch circle
  in std.front {
    up := point
    construction axis_line := line(std.origin, up)
    vertical axis_line
    length(10mm) axis_line
    std.origin distance(>= 0mm, along: v) up
    inner_sec := Section(std.origin, x0: d / 2, y0: -B / 2, x1: dm / 2 - shoulder, y1: B / 2)
    outer_sec := Section(std.origin, x0: dm / 2 + shoulder, y0: -B / 2, x1: D / 2, y1: B / 2)
    track_c := point
    track_c right_of(d: dm / 2) std.origin
    track := circle(center: track_c)
    radius(0.52 * dw) track
  }
  inner_ring := solid(std.solids.Revolution(inner_sec.profile, about: axis_line))
  outer_ring := solid(std.solids.Revolution(outer_sec.profile, about: axis_line))
  construction groove := solid(std.solids.Revolution(face(track), about: axis_line))
  groove cut inner_ring
  groove cut outer_ring
  // one ball on the pitch circle, a half disc turned about its diameter, then the rest turned
  // round the axis a ball pitch apart
  in std.front {
    c := point
    c right_of(d: dm / 2) std.origin
    n := point
    s_ := point
    c distance(dw / 2, along: v) n
    c distance(0mm, along: u) n
    c distance(0mm, along: u) s_
    c distance(<= 0mm, along: v) s_
    rim := arc(center: c, start: s_, end: n)
    construction across := line(n, s_)
  }
  construction ball := solid(std.solids.Revolution(face(rim, across), about: across))
  ball_set := solid(ball)
  repeat balls - 1 as i {
    construction placed := ball at(under: axis_line) (i + 1) * 360deg / balls
    placed union ball_set
  }
  // the ports: the room it takes in a housing, its outside's cylinder a millimetre past either
  // side, seated by its mid-plane; and its sides
  construction pocket := solid({ q | q in std.sets.Cylinder(axis_line, r: D / 2)
                                     std.origin distance(in: (-B / 2 - 1mm, B / 2 + 1mm),
                                                         along: axis_line) q })
  od := {at: std.top, pocket: pocket}
  lf := std.ports.FrameOn(std.z, std.origin, d: -B / 2, toward: -std.z, east: std.x)
  rf := std.ports.FrameOn(std.z, std.origin, d: B / 2, toward: std.z, east: std.x)
  left := {at: lf.at}
  right := {at: rf.at}
}

// A bearing held in its seat by a ring: seated by its outside in `seat`, the seat's axis running
// the way the bearing went in, and a ring of size `ring` abutting its trailing side, grooved into
// `on` — the shaft for a DIN 471 ring, the bore for a DIN 472.  A joint of joints
// (docs/ports-plan.md, P6): one statement where the joint was six.
component Held(size: BearingSize, ring: std.retaining.RingSize, seat: std.ports.Seat,
               on: std.ports.Grooved) gives (clip: group, bearing: group) {
  b := Bearing(size)
  b.od seats_in seat
  clip := std.retaining.Ring(ring)
  clip.face abuts b.left
  clip.seat grooves on
  // what a parent reads of the bearing it holds
  bearing := {inner_ring: b.inner_ring, outer_ring: b.outer_ring, ball_set: b.ball_set}
}
