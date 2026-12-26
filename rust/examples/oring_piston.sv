// A piston in its bore, sealed by a #014 O-ring in a groove whose size is the ring's
// (`hardware.Groove`).
//
// Closed form: `π (7.7² 30 − (7.7² − rb²) w)`, the groove's bottom `rb = 8 − 0.88·1.78 = 6.4336` off
// the axis, on which the ring stretches 3.6%, and its width `w = 1.35·1.78 = 2.403`: 5452.828 mm³.
//
// The report's `lining` is the metal just round the groove, its floor and two walls: what of it the
// piston lacks is claimed to be nothing, so a groove off the end of the piston is refuted.
unit mm
use std
use std.solids
use std.measures (volume)
use hardware

bore := 8mm            // its radius
clear := 0.3mm         // and the piston's, less than it
in std.front {
  crown := point
  skirt := point hint((0, -30))
  crown coincident std.front.origin
  crown distance(-30mm, along: v) skirt
  crown level(u) skirt
  middle := line(crown, skirt)
}
piston := solid(std.solids.Tube(middle, at: crown, r: bore - clear, from: 0mm, to: 30mm))
groove := hardware.Groove(piston, middle, crown, r: bore, z: 8mm,
                          cs: hardware.oring014_cs, seal: hardware.seal_dims)
claim volume(>= 5452.828 * 1mm^3) piston
claim volume(<= 5452.829 * 1mm^3) piston
