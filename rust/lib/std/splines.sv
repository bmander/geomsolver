// Involute splines (ISO 4156, side fit, 30° pressure angle, flat root), drawn about their own axis,
// `std.z`, their middle on `std.top` and a space between the shaft's teeth toward `std.x`, with their
// ports: `seat`, seated in the shaft, what is cut from it to leave its teeth, and `way`, the way
// broached through the hub (`s.way grooves bore`, `bore := {host: hub}`).  The formulas are table 2's
// and the basic rack figure 3's of ISO 4156:1981.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.rounds (round)
use std.motion (spins, slides)
use std.ports
use std.ports (seats_in, grooves)
use std.place (right_of, above)

// A toothed bar about `std.z`, `L` long about `std.top`: a blank of radius `ra` cut by ISO 4156's
// basic rack for a 30° flat root spline (figure 3), rolled on the pitch circle.  The rack's tooth is
// half a pitch wide at its reference line, reaches 0.75 `m` inside it and is rounded 0.2 `m` at its
// corners, so each flank is an involute and each root the fillet the standard's rack leaves.  The
// reference line stands `shift` outside the pitch circle.
component Toothed(m: Length, Z: Int, ra: Length, shift: Length, L: Length) {
  rp := m * Z / 2
  tip := rp + shift - 0.75 * m
  back := rp + shift + 1.5 * m
  // half the rack tooth's width at its tip and at its back
  w0 := pi * m / 4 - 0.75 * m * tan(30deg)
  w1 := pi * m / 4 + 1.5 * m * tan(30deg)
  in std.top {
    o := point
    o coincident std.top.origin
    rim := circle(center: o)
    radius(ra) rim
    s0 := point
    s1 := point
    s0 right_of(d: rp) o
    s1 above(d: 10mm) s0
    construction pitch_line := line(s0, s1)
    a := point hint((tip, -w0))
    b := point hint((tip, w0))
    c := point hint((back, w1))
    d := point hint((back, -w1))
    // the flanks 30° from the radius, half a pitch apart where they cross the reference line
    pr := point
    pl := point
    fix((rp + shift, pi * m / 4)) pr
    fix((rp + shift, -pi * m / 4)) pl
    construction radial := line(o, s0)
    o distance(tip, along: u) a
    o distance(tip, along: u) b
    o distance(back, along: u) c
    o distance(back, along: u) d
    rack := (crest := line(a, b)) -> round(r: 0.2 * m) (right := line(b, c)) ->
            (rear := line(c, d)) -> (left := line(d, a)) -> round(r: 0.2 * m) close
    pr coincident right
    pl coincident left
    radial angle(30deg) right
    radial angle(150deg) left
  }
  construction blank := solid(std.solids.Prism(face(rim), from: -L / 2, to: L / 2))
  construction tooth := solid(std.solids.Prism(rack, from: -L, to: L))
  turn := frame
  turn spins(1) o
  feed := frame
  feed slides(2 * pi * rp) pitch_line
  construction space := solid({ p | some t: p in tooth at(under: feed, seen_from: turn) t })
  construction body := solid(blank)
  repeat Z as i {
    construction indexed := space at(under: turn) i * 360deg / Z
    indexed cut body
  }
}

// A spline of module `m` and `Z` teeth on a shaft turned `d` across, its teeth `L` long, and the
// hub's way cut `through` long about the same middle.  The teeth are the basic ones, half a pitch
// thick as the spaces are, less `es`, the fundamental deviation the fit gives the shaft (0 for h,
// below it for f, e and d), which stands the shaft's rack that much farther in: its tips and roots
// come in with its flanks, as the standard has them.  The rack leaves the shaft's root fillets and
// those of the hub's spaces; no run-out is drawn past the teeth's ends.
component Spline(m: Length, Z: Int, d: Length, L: Length, through: Length, es: Length) {
  shift := es / (2 * tan(30deg))
  dee := m * (Z + 1) + 2 * shift                 // the shaft's major diameter
  dei := m * (Z + 1.5)                           // the hub's
  // the hub's minor diameter: the shaft's form diameter as its rack leaves it 0.6 m in, and the
  // form clearance, 0.1 m either side
  rb := m * Z / 2 * cos(30deg)
  roll := m * Z / 2 * sin(30deg) - 0.6 * m / sin(30deg)
  dii := 2 * sqrt(rb ^ 2 + roll ^ 2) + 0.2 * m
  shaft := Toothed(m: m, Z: Z, ra: dee / 2, shift: shift, L: L + 2 * m)
  space := Toothed(m: m, Z: Z, ra: dei / 2, shift: 0mm, L: through)
  in std.top {
    stock := circle(center: std.top.origin)
    radius(d / 2 + m) stock
    minor := circle(center: std.top.origin)
    radius(dii / 2) minor
  }
  construction relief := solid(std.solids.Prism(face(stock), from: -L / 2, to: L / 2))
  shaft.body cut relief
  construction broach := solid(std.solids.Prism(face(minor), from: -through / 2, to: through / 2))
  space.body union broach
  seat := {at: std.top, pocket: relief}
  way := {groove: broach}
  claim m >= 0.5mm and m <= 10mm and es <= 0mm
  claim d >= dee
}
