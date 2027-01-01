// A spur gear cut by a rack, as a gear shaper's rack cutter cuts one: generation by motion in space.
//
// Nothing here states an involute.  The rack's tooth is a trapezoid, its flanks `alpha` from the
// radius, drawn in the rack's frame and extruded through the blank; the rack slides along its
// pitch line while the blank turns, so the line rolls on the pitch circle without slipping.
// `space` is everything the tooth sweeps through over the roll, seen from the blank, and each
// `indexed` copy of it, a pitch apart, is cut from the blank.  The flanks it leaves are involutes
// of the base circle, and the root fillets trochoids of the rack's tip corners.
//
// Beside the solid, the sketch carries the same generation in the plane: `involute` and `fillet`
// are curves of the drawing, the envelopes of the rack's flank and tip corner seen from the blank.
//
// `solventc --step` and `--stl` build this exactly (the generating-sweep class,
// docs/generating-sweeps.md): one tooth space's boundary traced as a sheet, one sector of the
// gear cut by it, and that sector turned into the whole.  The rack's tip stops at the working
// depth `m`, short of the end of the line of action, `rp sin² alpha` below the pitch line: a rack
// reaching past it undercuts the teeth, its tip corners cutting into the involutes.

unit mm
use std
use std.solids (cut)
use std.place (vertical, right_of)
use std.motion (spins, slides)

N := 20                     // teeth
m := 2mm                    // module
alpha := 20deg              // pressure angle
width := 6mm                // face width
bore_r := 6mm
rp := m * N / 2             // pitch radius
hw := pi * m / 4            // half the rack tooth's thickness at the pitch line

in std.front {
  o := point
  fix((0, 0)) o
  rim := circle(center: o) hint(r: 22)
  radius(rp + m) rim
  construction bore_c := circle(center: o) hint(r: 6)
  radius(bore_r) bore_c
  blank := solid(std.solids.Prism(face(rim), from: -width, to: 0))
  construction bore := solid(std.solids.Prism(face(bore_c), from: -width - 2mm, to: 2mm))

  // the rack's pitch line, tangent to the pitch circle at the pitch point
  s0 := point hint((20, 0))
  s1 := point hint((20, 10))
  s0 right_of(d: rp) o
  slide := vertical line(s0, s1)
  s0 distance(10) s1
}

// the rack's tooth, drawn in the rack: its tip at the working depth, its back past the blank's
// rim, where it stands at roll 0
in (rack := frame) {
  in std.front {
    t0 := point hint((18, -0.84))
    t1 := point hint((18, 0.84))
    t2 := point hint((24, 3.03))
    t3 := point hint((24, -3.03))
    o distance(rp - m, along: u) t0
    o distance(rp - m, along: u) t1
    o distance(rp + 2 * m, along: u) t2
    o distance(rp + 2 * m, along: u) t3
    o distance(-(hw - m * tan(alpha)), along: v) t0
    o distance(hw - m * tan(alpha), along: v) t1
    o distance(hw + 2 * m * tan(alpha), along: v) t2
    o distance(-(hw + 2 * m * tan(alpha)), along: v) t3
  }
}
tooth := face(t0, t1, t2, t3, -> close)
construction rack_tooth := solid(std.solids.Prism(tooth, from: -width - 2mm, to: 2mm))

// The blank turns in the front view about its centre, and the rack slides along its pitch line
// a pitch circle's turn a turn: the rack rolls on the pitch circle.  What it cuts is the tooth,
// riding the rack, seen from the blank.
turn := frame
turn spins(1) o
rack slides(2 * pi * rp) slide
construction space := solid({ p | some t: p in rack_tooth at(seen_from: turn) t })

// The same motion draws on the sketch what it cuts in the solid: the envelope of the rack's flank
// is the tooth's involute, and the envelope of its tip corner the root fillet, curves of the
// drawing lying on the gear's face.  The flank's involute is of the base circle.
in std.front {
  rack_flank := line(t1, t2)
}
involute := envelope(rack_flank over t in (-30deg, 30deg), seen_from: turn)
fillet := envelope(t1 over t in (-30deg, 30deg), seen_from: turn)
in std.front {
  base_c := circle(center: o) hint(r: 18.8)
  radius(rp * cos(alpha)) base_c

  gear := solid(blank)
  bore cut gear
  repeat N as i {
    construction indexed := space at(under: turn) i * 360deg / N
    indexed cut gear
  }
}
