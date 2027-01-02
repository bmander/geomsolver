// Involute splines (ISO 4156, side fit, its four forms), drawn about their own axis,
// `std.z`, their middle on `std.top` and a space between the shaft's teeth toward `std.x`, with their
// ports: `seat`, seated in the shaft, what is cut from it to leave its teeth, and `way`, the way
// broached through the hub (`s.way grooves bore`, `bore := {host: hub}`).  The formulas are table 2's
// and the basic racks figures 3 to 6's of ISO 4156:1981.
unit mm
use std
use std.solids
use std.solids (cut, union)
use std.rounds (round)
use std.motion (spins, slides)
use std.ports
use std.ports (seats_in, grooves)
use std.place (right_of, above, seats)

// A form of spline, as its basic rack's figure gives it: the pressure angle `alpha`; how far from
// the reference line the shaft's teeth reach out, `ha`, and its spaces in, `hf`, the hub's as far
// the other way; the radius `rho` of the rack's corners; how far in its flank is straight, `hs`,
// each of these in modules; and the modules it is for, `least` to `most`.
interface SplineForm {
  alpha: Angle, ha: Scalar, hf: Scalar, rho: Scalar, hs: Scalar, least: Length, most: Length
}

flat30 := {alpha: 30deg, ha: 0.5, hf: 0.75, rho: 0.2, hs: 0.6, least: 0.5mm, most: 10mm}
fillet30 := {alpha: 30deg, ha: 0.5, hf: 0.9, rho: 0.4, hs: 0.6, least: 0.5mm, most: 10mm}
fillet37_5 := {alpha: 37.5deg, ha: 0.45, hf: 0.7, rho: 0.3, hs: 0.55, least: 0.5mm, most: 10mm}
fillet45 := {alpha: 45deg, ha: 0.4, hf: 0.6, rho: 0.25, hs: 0.5, least: 0.25mm, most: 2.5mm}

// A toothed bar about `std.z`, `L` long about `std.top`: a blank of radius `ra` cut by the
// basic rack of `form`, rolled on the pitch circle.  The rack's tooth is half a pitch wide at its
// reference line and rounded at its corners, so each flank is an involute and each root the fillet
// the standard's rack leaves.  The reference line stands `shift` outside the pitch circle.
component FormToothed(form: SplineForm, m: Length, Z: Int, ra: Length, shift: Length, L: Length)
    gives (body: solid) {
  rp := m * Z / 2
  tip := rp + shift - form.hf * m
  back := rp + shift + 1.5 * m
  // half the rack tooth's width at its tip and at its back
  w0 := pi * m / 4 - form.hf * m * tan(form.alpha)
  w1 := pi * m / 4 + 1.5 * m * tan(form.alpha)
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
    // the flanks `alpha` from the radius, half a pitch apart where they cross the reference line
    pr := point
    pl := point
    fix((rp + shift, pi * m / 4)) pr
    fix((rp + shift, -pi * m / 4)) pl
    construction radial := line(o, s0)
    o distance(tip, along: u) a
    o distance(tip, along: u) b
    o distance(back, along: u) c
    o distance(back, along: u) d
    rack := (crest := line(a, b)) -> round(r: form.rho * m) (right := line(b, c)) ->
            (rear := line(c, d)) -> (left := line(d, a)) -> round(r: form.rho * m) close
    pr in right
    pl in left
    radial angle(form.alpha) right
    radial angle(180deg - form.alpha) left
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

// A spline of the form `form`, module `m` and `Z` teeth on a shaft turned `d` across, its teeth `L`
// long, and the hub's way cut `through` long about the same middle.  The teeth are the basic ones,
// half a pitch thick as the spaces are, less `es`, the fundamental deviation the fit gives the
// shaft (0 for h, below it for f, e and d), which stands the shaft's rack that much farther in: its
// tips and roots come in with its flanks, as the standard has them.  The rack leaves the shaft's root
// fillets; the hub's roots, at its major diameter, are drawn sharp, where the standard rounds them,
// and no run-out is drawn past the teeth's ends.
component FormSpline(form: SplineForm, m: Length, Z: Int, d: Length, L: Length, through: Length,
                     es: Length)
    gives (seat: std.ports.Seated, way: std.ports.RingSeat) {
  shift := es / (2 * tan(form.alpha))
  dee := m * (Z + 2 * form.ha) + 2 * shift       // the shaft's major diameter
  dei := m * (Z + 2 * form.hf)                   // the hub's
  // the hub's minor diameter: the shaft's form diameter as its rack leaves it `hs` in, and the
  // form clearance, 0.1 m either side
  rb := m * Z / 2 * cos(form.alpha)
  roll := m * Z / 2 * sin(form.alpha) - form.hs * m / sin(form.alpha)
  dii := 2 * sqrt(rb ^ 2 + roll ^ 2) + 0.2 * m
  shaft := FormToothed(form, m: m, Z: Z, ra: dee / 2, shift: shift, L: L + 2 * m)
  space := FormToothed(form, m: m, Z: Z, ra: dei / 2, shift: 0mm, L: through)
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
  claim m >= form.least and m <= form.most and es <= 0mm
  claim d >= dee
}

// The spline of the form most are, `flat30`, by the same numbers: `Spline(m: 1mm, Z: 19, d: 20mm,
// L: 20mm, through: 32mm, es: 0mm)`.
component Spline(m: Length, Z: Int, d: Length, L: Length, through: Length, es: Length)
    gives (seat: std.ports.Seated, way: std.ports.RingSeat) {
  of := FormSpline(flat30, m: m, Z: Z, d: d, L: L, through: through, es: es)
  of seats(turn: 0deg, up: std.z, east: std.x) std.origin
  seat := {at: std.top, pocket: of.seat.pocket}
  way := {groove: of.way.groove}
}

// And its toothed bar.
component Toothed(m: Length, Z: Int, ra: Length, shift: Length, L: Length) gives (body: solid) {
  of := FormToothed(flat30, m: m, Z: Z, ra: ra, shift: shift, L: L)
  construction body := solid(of.body)
}
