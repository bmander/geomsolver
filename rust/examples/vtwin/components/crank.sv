// The crank train, seen along the axis: the pin `R` from the axis on the disc (`components.disc`),
// and the arm from the axis to it, drawn in the plane the axis `o` is drawn in — the view along
// the crank axis.
//
// The arm stands at `theta` from the reference up the page, and its dimension reads it: the
// assembly binds it to its crank angle `t`, and its timeline shows whatever instant the drawing is
// shown at.  The disc is drawn in its own frame, turned to the pin, on its own mid-plane in front
// of the plate — `zdisc` clear of the plate's face, the plate drawn on *its* mid-plane — and
// everything in both banks follows from where the pin is.

use std
use components.dims (R, rpin, tdisc, tp, zdisc)
use components.parts
use components.parts (abreast)
use components.disc

// `o` is the crank axis, seen end on, and `ref` the reference the angle is measured from.
component Crank(o: point, ref: line, theta: Angle) gives (pin: point, bodies: group) {
  in o.plane {
    // at `theta = 0` the pin stands straight up the reference
    pin := point hint((o.x, o.y + R))
    arm := line(o, pin)
    o distance(R) pin
    arm angle(theta) ref
    path := circle(center: o)
    radius(R) path
    // the clevis pin's end, seen on
    kp := circle(center: pin)
    radius(rpin) kp
  }
  seat := components.parts.Station(o, d: tp / 2 + zdisc + tdisc / 2)
  in seat.at {
    o_z := point hint((o.x, o.y))
    pin_z := point hint((pin.x, pin.y))
    o_z abreast o
    pin_z abreast pin
    disc_axes := std.Turned(o_z, pin_z)
  }
  disc := components.disc.Disc(disc_axes)
  // what an assembly stands clear of its other parts
  bodies := {disc: disc.body}
}

// Open this file to preview the crank; `theta` is left unbound, so it is the preview's own
// unknown, and dragging the pin turns it.
preview {
  unit mm
  in std.front {
    ref := line(std.origin, hint((0, 1)))
    fix((0, 1)) ref.p2
  }
  crank := Crank(std.origin, ref)
}
