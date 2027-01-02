// A grinding wheel: a revolution whose rim, the part that grinds, is a round between two straight
// flanks, each tangent to it. Its axis lies square to the drill's axis and to the helix it grinds
// along, `setting` from the drill's side datum; its rim comes within `nearest` of the drill's
// axis. Every face it grinds with meets the next one tangent, so its characteristic under a
// screw runs smoothly from face to face (docs/generating-sweeps.md, the constant-twist class).
use std
use std.solids
use std.place (coords)

// `wheel` gives the wheel's radius to its rim (`rim`), how near the drill's axis the rim comes
// (`nearest`), the round's radius (`round`), the flanks' lean from the wheel's radius (`flank`),
// and how far up from the rim they run (`depth`) before the wheel's sides close it to the hub.
component GrindingWheel(side: plane, setting: Angle, wheel: group) gives (body: solid) {
  centre := wheel.rim + wheel.nearest
  // where the round meets each flank, and where the flanks end, across the wheel's mid-plane
  tangent_across := wheel.round * cos(wheel.flank)
  tangent_up := wheel.nearest + wheel.round - wheel.round * sin(wheel.flank)
  flank_across := tangent_across + (wheel.nearest + wheel.depth - tangent_up) * tan(wheel.flank)

  // the wheel's axial plane: square to the side datum on a line `setting` from its vertical, its v
  // out of the side datum the way its normal does not point
  in side {
    o := point
    h := point
    o coincident side.origin
    h coords(du: -10mm * sin(setting), dv: 10mm * cos(setting)) side
    construction hinge := line(o, h)
  }
  out := axis hint(dir: (-1, 0, 0))
  out perpendicular side
  section := plane(u: hint(dir: hinge), v: out)
  hinge parallel(sense: same) section.u
  side.origin coincident section.origin

  in section {
    a0 := point
    a1 := point
    a0 coords(du: -10mm, dv: centre) section
    a1 coords(du: 10mm, dv: centre) section
    construction ax := line(a0, a1)
    round_centre := point hint((0, wheel.nearest + wheel.round))
    tl := point
    tr := point
    tl coords(du: -tangent_across, dv: tangent_up) section
    tr coords(du: tangent_across, dv: tangent_up) section
    fl := point
    fr := point
    fl coords(du: -flank_across, dv: wheel.nearest + wheel.depth) section
    fr coords(du: flank_across, dv: wheel.nearest + wheel.depth) section
    hl := point
    hr := point
    hl coords(du: -flank_across, dv: centre) section
    hr coords(du: flank_across, dv: centre) section
    round := arc(center: round_centre, start: tl, end: tr)
    radius(wheel.round) round
    // the round bulges down to the rim: its centre is on the hub's side of its ends
    ccw(tl, tr, round_centre)
    right_flank := line(tr, fr)
    right_side := line(fr, hr)
    hub := line(hr, hl)
    left_side := line(hl, fl)
    left_flank := line(fl, tl)
  }
  body := solid(std.solids.Revolution(face(round, right_flank, right_side, hub, left_side, left_flank), about: hub))
}

preview {
  unit mm
  // the drill's side datum: u down the drill's axis, v along y, so x is its normal
  down := axis
  fix(dir == (0, 0, -1)) down
  side := plane(u: down, v: std.y)
  fix(origin == (0, 0, 0)) side
  sizes := {rim: 25mm, nearest: 0.75mm, round: 2.5mm, flank: 35deg, depth: 7mm}
  wheel := GrindingWheel(side, setting: 30deg, wheel: sizes)
}
