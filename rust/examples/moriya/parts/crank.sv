// The crankshaft in its bearings: the stands, the bearing mounts pressed into them, the built-up
// shaft, and the power crank on its rear end.

use std
use std.solids (common, cut, union)
use std.place (coords, vertical)
use parts.dims (brg_od, brg_w, crank_t, foot_d, foot_h, mount_bore, mount_hole, mount_l, mount_od,
                mount_step, pin_d, pin_head, pin_head_t, pin_l, pin_slot, pin_thread, pin_thread_l,
                relief_d, set_screw, shaft_d, shaft_front, shaft_h, shaft_rear, side, spacer_l,
                spacer_od, stand_in, stand_r, stand_t, stud, stud_pitch, throw, web_gap, web_l,
                web_out, web_t, web_w)
use parts.shapes (At, Disc, Pair, Slab, Tube)

// The outline of a crank web, seen along the shaft: a bar `web_w` wide with the shaft through its
// middle at `o`, its ends turned about that, and the throw's hole at `pin` above it.
component WebOutline(o: point) {
  tall := sqrt((web_l / 2)^2 - (web_w / 2)^2)
  in o.plane {
    pin := point hint((o.x, o.y + throw))
    pin vertical o
    o distance(throw, along: up) pin
    a := point hint((o.x + web_w / 2, o.y - tall))
    b := point hint((o.x + web_w / 2, o.y + tall))
    c := point hint((o.x - web_w / 2, o.y + tall))
    d := point hint((o.x - web_w / 2, o.y - tall))
    loop := (right := line(a, b)) -> (crown := arc(center: o, start: b, end: c)) ->
            (left := line(c, d)) -> (heel := arc(center: o, start: d, end: a)) -> close
    vertical right
    vertical left
    radius(web_l / 2) crown
    radius(web_l / 2) heel
    o distance(web_w / 2, along: u) a
    o distance(-web_w / 2, along: u) d
    a distance(>= 0in, along: up) o
    d distance(>= 0in, along: up) o
    o distance(>= 0in, along: up) b
    o distance(>= 0in, along: up) c
  }
}

// The displacer's crank and the shaft it is built on, soldered into one: the origin on the shaft at
// the displacer's axis, z up the throw, the fan's end toward the viewer of the front plane.
component Crankshaft() {
  outline := WebOutline(std.origin)
  front := solid(std.solids.Prism(outline.loop, from: web_gap / 2, to: web_out))
  rear := solid(std.solids.Prism(outline.loop, from: -web_out, to: -web_gap / 2))
  pin := Disc(outline.pin, r: shaft_d / 2, from: -web_out, to: web_out)
  fore := Disc(std.origin, r: shaft_d / 2, from: web_gap / 2, to: web_out + shaft_front)
  aft := Disc(std.origin, r: shaft_d / 2, from: -web_out - shaft_rear, to: -web_gap / 2)
  body := solid(front)
  rear union body
  pin.body union body
  fore.body union body
  aft.body union body
}

// The power crank and its pin: the origin on the shaft at the power cylinder's axis, z up the
// throw, the crank ahead of it and the pin's bearing astride it.  A set screw in the tail holds the
// crank at whatever angle it is set to.
component PowerCrank() {
  back := pin_l / 2                         // ordinates toward the fan
  near := back + crank_t
  outline := WebOutline(std.origin)
  bore := Disc(std.origin, r: shaft_d / 2, from: back, to: near)
  thread := Disc(outline.pin, r: pin_thread / 2, from: back, to: near)
  screw_at := At(std.top.origin, dx: 0in, dy: -(near + back) / 2)
  screw := Disc(screw_at.p, r: set_screw / 2, from: -web_l / 2, to: 0in)
  body := solid(std.solids.Prism(outline.loop, from: back, to: near))
  bore.body cut body
  thread.body cut body
  screw.body cut body

  journal := Disc(outline.pin, r: pin_d / 2, from: -back, to: back)
  screwed := Disc(outline.pin, r: pin_thread / 2, from: back, to: back + pin_thread_l)
  head := Disc(outline.pin, r: pin_head / 2, from: -back - pin_head_t, to: -back)
  slot := Slab(outline.pin, w: 2 * pin_head, h: pin_slot, from: -back - pin_head_t,
               to: -back - pin_head_t / 2)
  pin := solid(journal.body)
  screwed.body union pin
  head.body union pin
  slot.body cut pin
}

// A bearing stand: the origin on the shaft at the plate's inner face, z up, the plate toward the
// viewer of the front plane.  The plate and the square foot are riveted into one.  Both are alike;
// the fan guard cuts its bolt's hole in the front one (`parts.fan.GuardBolt`).
component Stand() {
  in std.front {
    bl := point hint((-side / 2, -shaft_h))
    br := point hint((side / 2, -shaft_h))
    rl := point hint((-side / 2, foot_h - shaft_h))
    rr := point hint((side / 2, foot_h - shaft_h))
    tr := point hint((stand_r, 0.1in))
    tl := point hint((-stand_r, 0.1in))
    loop := (sole := line(bl, br)) -> (right := line(br, rr)) -> (lean_r := line(rr, tr)) ->
            tangent -> (crown := arc(center: std.origin, start: tr, end: tl)) ->
            tangent -> (lean_l := line(tl, rl)) -> (left := line(rl, bl)) -> close
    bl coords(du: -side / 2, dv: -shaft_h) std.front
    br coords(du: side / 2, dv: -shaft_h) std.front
    rl coords(du: -side / 2, dv: foot_h - shaft_h) std.front
    rr coords(du: side / 2, dv: foot_h - shaft_h) std.front
    radius(stand_r) crown
    std.origin distance(>= 0in, along: u) tr
    std.origin distance(<= 0in, along: u) tl
    middle := point hint((0in, foot_h / 2 - shaft_h))
    middle coords(du: 0in, dv: foot_h / 2 - shaft_h) std.front
  }
  plate := solid(std.solids.Prism(loop, from: 0in, to: stand_t))
  foot := Slab(middle, w: side, h: foot_h, from: -foot_d, to: 0in)
  // the studs come up through the foot where the cover's holes are
  studs_at := At(std.top.origin, dx: 0in, dy: stand_in - stud_pitch / 2)
  studs := Pair(studs_at.p, pitch: stud_pitch, r: stud / 2, from: -shaft_h, to: foot_h - shaft_h)
  hole := Disc(std.origin, r: mount_hole / 2, from: 0in, to: stand_t)
  body := solid(plate)
  foot.body union body
  studs.body cut body
  hole.body cut body
}

// What the stand carries, in the stand's frame: the mount pressed into it from within, the ball
// bearing pushed into that, and the spacer that keeps the web off the bearing.
component Bearing() {
  seat := brg_w - mount_l
  barrel := Disc(std.origin, r: mount_od / 2, from: -mount_l, to: 0in)
  spigot := Disc(std.origin, r: mount_hole / 2, from: 0in, to: mount_step)
  pocket := Disc(std.origin, r: brg_od / 2, from: -mount_l, to: seat)
  through := Disc(std.origin, r: mount_bore / 2, from: seat, to: mount_step)
  // the chamfer, a cone standing on the pocket's floor: its half section, the shaft along u
  in std.side {
    foot := point hint((-seat, 0in))
    rim := point hint((-seat, relief_d / 2))
    apex := point hint((-seat - relief_d / 2, 0in))
    foot coords(du: -seat, dv: 0in) std.side
    rim coords(du: -seat, dv: relief_d / 2) std.side
    apex coords(du: -seat - relief_d / 2, dv: 0in) std.side
    half := (axle := line(apex, foot)) -> line(foot, rim) -> line(rim, apex) -> close
  }
  cone := solid(std.solids.Revolution(half, about: axle))
  mount := solid(barrel.body)
  spigot.body union mount
  pocket.body cut mount
  through.body cut mount
  cone cut mount
  race := Tube(std.origin, r0: shaft_d / 2, r1: brg_od / 2, from: -mount_l, to: seat)
  spacer := Tube(std.origin, r0: shaft_d / 2, r1: spacer_od / 2, from: -mount_l - spacer_l,
                 to: -mount_l)
}

// Open this file to preview a stand and what it carries.
preview {
  unit in
  stand := Stand()
  bearing := Bearing()
}
