// A worm wheel hobbed by its worm: a disc of radius 32 mm about z, 12 mm thick, less everything a
// single-start worm's thread passes through as the two turn in mesh — brep-bench's
// `worm-wheel-hobbed-by-its-worm`. The worm lies along x, 40 mm out along y, its thread a module-2
// rack's tooth (pi wide at its pitch radius of 10 mm, from 7.5 to 12.5, its sides 20 degrees from
// square to the axis) carried up a right-hand screw of lead 2 pi and kept between x = -20 and 20.
// It turns thirty times while the wheel turns once, so the wheel has thirty teeth.
//
// The tool is itself swept: a face carried up a screw, built exactly as its section's screwed
// sheets (`solid::carried`). Turning a thread about its own axis moves it as sliding it along that
// axis does, so seen from the wheel the worm is a rack slid past a turning blank, and every point
// of the thread's faces touches the wheel at one instant, in closed form. The closed class admits
// it by that structure — a thread, under a turn about its own line seen from a turn, over a roll
// after which both stand as they began — and the kernel's rack's road (`swept::generated`) cuts
// one tooth space within its sector of the blank and patterns it round. In the mid-plane the
// worm's section is a straight rack, so there the teeth are involutes of the circle of radius
// 30 cos 20 degrees; off it they lean with the thread, and the cut is deepest in the mid-plane,
// where the worm comes nearest: the wheel's toroidal throat.
unit mm
use std
use std.solids (cut, common)
use std.place (coords)
use std.shapes
use std.motion (turns, screws)

teeth := 30              // the wheel's teeth: the worm's turns to one of the wheel's
pitch := 10mm            // the worm's pitch radius
half := 20mm             // the thread's half length along its axis

in std.top {
  private o := point
  fix((0, 0)) o
  private rim := circle(center: o) hint(r: 32)
  radius(32mm) rim
}
wheel := solid(std.solids.Prism(face(rim), from: -6mm, to: 6mm))

// the worm's axis, and the half-plane through it toward +y the thread's section is drawn in
private along := axis
fix(dir == (1, 0, 0)) along
private out := axis
fix(dir == (0, 1, 0)) out
section_plane := plane(u: along, v: out)
fix(origin == (0, 40, 0)) section_plane
in section_plane {
  private w0 := point
  private w1 := point
  w0 coords(du: -1mm, dv: 0mm) section_plane
  w1 coords(du: 1mm, dv: 0mm) section_plane
  construction centerline worm_axis := line(w0, w1)
  // the tooth: pi / 2 either side at the pitch radius, narrowing 2.5 tan 20 each way out to the
  // tip and widening as much in to the root
  private r0 := point
  private r1 := point
  private r2 := point
  private r3 := point
  r0 coords(du: -(pi / 2 + 2.5 * tan(20deg)) * 1mm, dv: pitch - 2.5mm) section_plane
  r1 coords(du: (pi / 2 + 2.5 * tan(20deg)) * 1mm, dv: pitch - 2.5mm) section_plane
  r2 coords(du: (pi / 2 - 2.5 * tan(20deg)) * 1mm, dv: pitch + 2.5mm) section_plane
  r3 coords(du: -(pi / 2 - 2.5 * tan(20deg)) * 1mm, dv: pitch + 2.5mm) section_plane
  private root := line(r0, r1)
  private lead_flank := line(r1, r2)
  private tip := line(r2, r3)
  private trail_flank := line(r3, r0)
  tooth := face(root, lead_flank, tip, trail_flank)
}
// the thread: the tooth carried up the screw past both ends, kept between its end planes
lead := frame
lead screws(2 * pi * 1mm) worm_axis
construction thread := solid({ p | some t in (-1440deg, 1440deg): p in tooth at(under: lead) t })
in std.side {
  private m := point
  fix((40, 0)) m
  private span := std.shapes.CenteredRectangle(m, w: 40mm, h: 40mm)
}
construction ends := solid(std.solids.Prism(span.loop, from: -half, to: half))
ends common thread

// the worm turning about its axis, the wheel a thirtieth as fast about z, and what the thread
// passes through as the wheel sees it over thirty turns of the worm
worm := frame
worm turns(1) worm_axis
gear := frame
gear turns(1 / teeth) std.z
construction hob := solid({ p | some t in (0deg, 360deg * teeth): p in thread at(under: worm, seen_from: gear) t })
hob cut wheel
