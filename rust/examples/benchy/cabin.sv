// #3DBenchy's cabin, on its own frame: `std.top` is the deck it stands on, its origin the middle of
// the back wall's foot, x forward.  Four walls stand on the lines of its plot, each leaning out;
// the roof lies on them; and each door, window and fitting is drawn on the wall, the roof or the
// console that carries it.  `body` is what the cabin adds to the boat, `open` what it opens in it
// (the room, its doors and windows, the flue), and `inside` what then stands in the room
unit mm
use std
use std.place (aligned, raised, seats, above, below, left_of, right_of)
use std.rounds (round)
use std.solids (cut, union, common)
use letters

length := 18mm              // its plot on the deck: from the back wall to the front,
back_breadth := 14mm        // and across each
front_breadth := 16mm
wall := 2mm
upright := 1.5deg           // how far its back and its sides lean out,
rake := 4.5deg              // and its front
corner := 0.5mm             // the round down its corners

height := 26.7307mm         // up the back wall, from the deck to the roof's underside
pitch := 5.5deg             // the roof, rising forward
roof := 3mm
cover := 1.5941mm           // from the roof's top, over the back wall, down to the ceiling
overhang := 1mm             // its eaves past the walls,
front_overhang := 0.94mm    // and past the front
roof_corner := 1.4mm
roof_rim := 0.4mm
under_eaves := 0.75mm

trim := 0.3mm               // how far the door's and the windows' frames stand off the wall,
trim_width := 1.5mm         // and how wide they are
root := 0.3mm               // how deep one is set in it

door_at := 9.1009mm         // along each side from the back corner,
door_rise := 18.9476mm      // and up the wall to the middle of its arch
door_r := 4.5mm

window_side := 1.25mm       // the front window's frame, in from the wall's ends at the deck,
window_foot := 2.6474mm     // over the console's shelf,
window_head := 1.6145mm     // and under the eaves
light_rise := 18.7476mm     // the back window's middle, up the wall
light_r := 4.5mm

console := 4.4923mm         // the console's face, aft of the front wall's outside,
shelf := 12mm               // and its top over the deck
wheel_drop := 0.8726mm      // the wheel's hub, down the console from its edge
wheel_r := 5mm

chimney_at := 3mm           // forward of the back wall's foot
chimney_height := 9.4083mm  // over the roof there
words_drop := 36.7513mm     // the lettering's own baseline zero, down the wall from the ceiling
words_deep := 0.0255mm

past := 40mm                // how far a cut runs, past the cabin on every side
sunk := 0.5mm               // how far the walls go down into the deck

// a square of the plane it is drawn in, past the cabin every way
component Sheet() gives (all: face) {
  repeat q in [(-past, -past), (past, -past), (past, past), (-past, past)] { p := fix(q) point }
  all := face(p, -> close)
}

// a wall standing on `foot`, seen from outside: `face_p` its outside, u along its foot and v up it;
// `behind` all that is within it, and `room` within its inside
component Wall(foot: line, lean: Angle) gives (face_p: plane, behind: solid, room: solid) {
  face_p := plane(u: hint(dir: foot), v: hint(dir: std.z)) hint(origin: (foot.p1.x, foot.p1.y, 0))
  face_p.origin coincident foot.p1
  face_p.u parallel(sense: same) foot
  face_p.v perpendicular face_p.u
  std.z angle(lean, about: foot) face_p.v
  in face_p { sheet := Sheet() }
  behind := solid(std.solids.Prism(sheet.all, from: -past, to: 0mm))
  room := solid(std.solids.Prism(sheet.all, from: -past, to: -wall))
}

// a wall's two ends, drawn in it: where its face meets the walls `before` and `after` it
component Ends(face_p: plane, foot: line, before: plane, after: plane)
    gives (first: line, last: line) {
  in face_p {
    a := fix((0mm, 0mm)) point
    b := fix(y == 0mm) point hint((18, 0))
    over_a := fix(y == 20mm) point hint((0, 20))
    over_b := fix(y == 20mm) point hint((20, 20))
    b distance(0mm, along: face_p.u) foot.p2
    over_a in before
    over_b in after
    first := line(a, over_a)
    last := line(b, over_b)
  }
}

// an opening with an arched head, in the plane it is drawn in: its arch round `middle`, its jambs
// running down from the arch beside `first` and `last`, the wall's own edges, to `foot` below
component Arched(middle: point, r: Length, first: line, last: line, foot: Length)
    gives (outline: path) {
  a := point hint((middle.x - 0.8 * r, middle.y - foot))
  b := point hint((middle.x + 0.7 * r, middle.y - foot))
  c := point hint((middle.x + r, middle.y))
  d := point hint((middle.x - r, middle.y))
  middle distance(-foot, along: v) a
  middle distance(-foot, along: v) b
  outline := (sill := line(a, b)) -> (leading := line(b, c)) -> tangent
    radius(r) (head := arc(center: middle, start: c, end: d)) -> tangent (trailing := line(d, a)) -> close
  leading parallel last
  trailing parallel first
}

// a rectangle with its corners rounded, from `sill` up to `head`, `half` either side of them
component Pane(sill: point, head: point, half: Length) gives (outline: path) {
  a := point hint((sill.x - half, sill.y))
  b := point hint((sill.x + half, sill.y))
  c := point hint((head.x + half, head.y))
  d := point hint((head.x - half, head.y))
  a left_of(d: half) sill
  b right_of(d: half) sill
  c right_of(d: half) head
  d left_of(d: half) head
  outline := (low := line(a, b)) -> round(r: 0.5mm) (right_jamb := line(b, c)) -> round(r: 0.5mm)
    (top := line(c, d)) -> round(r: 0.5mm) (left_jamb := line(d, a)) -> round(r: 0.5mm) close
}

// a door in a wall, over `stand` on its foot, its jambs beside the wall's two ends
component Door(wall_p: plane, stand: point, first: line, last: line)
    gives (frame: solid, opening: solid) {
  in wall_p {
    middle := point hint((9, door_rise))
    middle distance(0mm, along: wall_p.u) stand
    stand distance(door_rise, along: wall_p.v) middle
    way := Arched(middle, r: door_r, first: first, last: last, foot: door_rise + sunk)
    round_it := Arched(middle, r: door_r + trim_width, first: first, last: last, foot: door_rise + sunk)
  }
  frame := solid(std.solids.Prism(round_it.outline, from: -root, to: trim))
  opening := solid(std.solids.Prism(way.outline, from: -3 * wall, to: 2 * trim))
}

// the chimney, on its own axis from the roof up: a flue flaring to a cap, its rims rounded, the
// lower on into the flank by as much again; and the flue's bore, down past the roof's top
component Chimney() gives (body: solid, bore: solid) {
  in std.front {
    foot := fix((0mm, -chimney_root)) point
    head := fix((0mm, chimney_height)) point
    middle := line(foot, head)
    foot_edge := fix(y == -chimney_root) point hint((2.75, -1.6))
    at_roof := fix((chimney_r, 0mm)) point
    neck := point hint((3.03, 6.13))
    turn := point hint((3.27, 6.42))
    cap_low := fix((cap_r, chimney_height - cap + chimney_round)) point
    cap_high := fix((cap_r, chimney_height)) point
    in_c := point hint((3.33, 6.12))
    rim_c := fix((cap_r - chimney_round, chimney_height - cap + chimney_round)) point
    side := (low := line(foot, foot_edge)) -> (flank := line(foot_edge, neck)) -> tangent
      radius(chimney_round) (under := arc(center: in_c, start: neck, end: turn, sense: cw)) ->
      (rim := arc(center: rim_c, start: turn, end: cap_low)) ->
      (cap_side := line(cap_low, cap_high)) -> round(r: chimney_round) (top := line(cap_high, head)) ->
      (down := line(head, foot)) -> close
    std.z angle(2deg) flank
    at_roof in flank
    construction centres := line(in_c, rim_c)
    turn in centres
  }
  in std.top {
    c := fix((0mm, 0mm)) point
    flue := radius(1.5mm) circle(center: c)
  }
  body := solid(std.solids.Revolution(side, about: middle))
  bore := solid(std.solids.Prism(face(flue), from: chimney_height - flue_deep, to: chimney_height + 1mm))
}
chimney_r := 2.8056mm
chimney_root := 1.6mm
chimney_round := 0.3mm
cap := 3mm
cap_r := 3.5mm
flue_deep := 11mm

// the steering wheel, on its own axis, z toward who steers: a disc, a ring sunk in it round its
// boss
component Wheel() gives (body: solid) {
  in std.top {
    hub := fix((0mm, 0mm)) point
    tyre := radius(wheel_r) circle(center: hub)
    dish := radius(wheel_r - 1.5mm) circle(center: hub)
    boss := radius(1.25mm) circle(center: hub)
  }
  body := solid(std.solids.Prism(face(tyre), from: -0.75mm, to: 0.75mm))
  hollow := solid(std.solids.Prism(face(dish, holes: boss), from: 0.25mm, to: 2mm))
  hollow cut body
}

component Cabin() gives (body: solid, open: solid, inside: solid) {
  // the plot, and a wall on each side of it
  in std.top {
    back_s := fix((0mm, -back_breadth / 2)) point
    front_s := fix((length, -front_breadth / 2)) point
    front_p := fix((length, front_breadth / 2)) point
    back_p := fix((0mm, back_breadth / 2)) point
    starboard_foot := line(back_s, front_s)
    front_foot := line(front_s, front_p)
    port_foot := line(front_p, back_p)
    back_foot := line(back_p, back_s)
    door_s := point hint((9, -7.5))
    door_p := point hint((9, 7.5))
    door_s in starboard_foot
    door_p in port_foot
    back_s distance(door_at) door_s
    back_p distance(door_at) door_p
    ground := Sheet()
  }
  starboard := Wall(starboard_foot, lean: upright)
  front := Wall(front_foot, lean: rake)
  port := Wall(port_foot, lean: upright)
  back := Wall(back_foot, lean: upright)

  // the roof on them, its underside through the head of the back wall, and where each corner of
  // the walls comes up to it
  in back.face_p {
    wall_head := point hint((back_breadth / 2, height))
    back_foot.p1 distance(height, along: back.face_p.v) wall_head
  }
  wall_head level(std.y) std.origin
  eaves := plane(v: hint(dir: std.y)) hint(origin: (0, 0, height))
  eaves.origin coincident wall_head
  eaves.v parallel(sense: same) std.y
  std.x angle(-pitch, about: std.y) eaves.u
  eaves.u perpendicular eaves.v
  in eaves {
    top_bs := point hint((0, -7.7))
    top_fs := point hint((21, -8.9))
    top_fp := point hint((21, 8.9))
    top_bp := point hint((0, 7.7))
    construction starboard_top := line(top_bs, top_fs)
    construction front_top := line(top_fs, top_fp)
    construction port_top := line(top_fp, top_bp)
    construction back_top := line(top_bp, top_bs)
    over_bs := point hint((-1, -8.6))
    over_fs := point hint((22, -9.9))
    over_fp := point hint((22, 9.9))
    over_bp := point hint((-1, 8.6))
    roof_plan := (over_s := line(over_bs, over_fs)) -> round(r: roof_corner)
      (over_f := line(over_fs, over_fp)) -> round(r: roof_corner)
      (over_p := line(over_fp, over_bp)) -> round(r: roof_corner)
      (over_b := line(over_bp, over_bs)) -> round(r: roof_corner) close
    over_s parallel starboard_top
    over_f parallel front_top
    over_p parallel port_top
    over_b parallel back_top
    starboard_top distance(overhang, side: right) over_s
    front_top distance(front_overhang, side: right) over_f
    port_top distance(overhang, side: right) over_p
    back_top distance(overhang, side: right) over_b
    lid := Sheet()
  }
  top_bs in back.face_p
  top_bs in starboard.face_p
  top_fs in starboard.face_p
  top_fs in front.face_p
  top_fp in front.face_p
  top_fp in port.face_p
  top_bp in port.face_p
  top_bp in back.face_p

  // the house, down into the deck and up into the roof, its corners rounded; the roof over it, and
  // the rounds under its eaves
  house := solid(std.solids.Prism(ground.all, from: -sunk, to: past))
  beneath := solid(std.solids.Prism(lid.all, from: -past, to: roof / 2))
  repeat w in [starboard.behind, front.behind, port.behind, back.behind] { w common house }
  beneath common house
  house.back.behind round(r: corner) house.starboard.behind
  house.back.behind round(r: corner) house.port.behind
  house.front.behind round(r: corner) house.starboard.behind
  house.front.behind round(r: corner) house.port.behind
  slab := solid(std.solids.Prism(roof_plan, from: 0mm, to: roof))
  slab.near round(r: roof_rim) slab
  covered := solid(house)
  slab union covered
  covered.house round(r: under_eaves) covered.slab.far
  roofed := solid(covered)
  roofed.covered.slab.far round(r: roof_rim) roofed.covered.slab

  // the console's face, aft of the front wall and along it
  dash := plane(u: hint(dir: back_foot), v: hint(dir: std.z)) hint(origin: (length - console, 0, 0))
  dash.u parallel(sense: opposite) front.face_p.u
  dash.v parallel(sense: same) front.face_p.v
  dash.origin raised(d: -console, along: front.face_p.normal) front_s
  in dash { behind_dash := Sheet() }

  // the room within the walls, up to its ceiling, and the console left standing in it
  crown := plane(v: hint(dir: std.y)) hint(origin: (0, 0, height + roof))
  crown aligned eaves
  crown.origin raised(d: roof, along: eaves.normal) wall_head
  ceiling := plane(v: hint(dir: std.y)) hint(origin: (0, 0, height + roof - cover))
  ceiling aligned std.top
  ceiling.origin raised(d: -cover, along: std.z) crown.origin
  in ceiling { headroom := Sheet() }
  room := solid(std.solids.Prism(headroom.all, from: -past, to: 0mm))
  repeat w in [starboard.room, front.room, port.room, back.room] { w common room }
  binnacle := solid(std.solids.Prism(behind_dash.all, from: -past, to: 0mm))
  under_shelf := solid(std.solids.Prism(ground.all, from: -past, to: shelf))
  under_shelf common binnacle
  binnacle cut room

  // a door on each side
  starboard_ends := Ends(starboard.face_p, starboard_foot, before: back.face_p, after: front.face_p)
  port_ends := Ends(port.face_p, port_foot, before: front.face_p, after: back.face_p)
  starboard_door := Door(starboard.face_p, door_s, first: starboard_ends.first, last: starboard_ends.last)
  port_door := Door(port.face_p, door_p, first: port_ends.first, last: port_ends.last)

  // the front window, from over the shelf to under the eaves, its opening level through the wall;
  // and the back one, round
  proud := plane(u: hint(dir: front_foot), v: hint(dir: std.z)) hint(origin: (front_s.x, front_s.y, 0))
  proud aligned front.face_p
  proud.origin raised(d: trim, along: front.face_p.normal) front_s
  in proud {
    sill := point hint((8, 14.7))
    head := point hint((8, 27.2))
    frame := Pane(sill, head, half: front_breadth / 2 - window_side)
    sill_in := point hint((8, 16.2))
    head_in := point hint((8, 25.7))
    sill_in above(d: trim_width) sill
    head_in below(d: trim_width) head
  }
  in front.face_p {
    shelf_line := point hint((8, 12))
    shelf_line level(std.y) std.origin
    std.origin distance(shelf, along: std.z) shelf_line
  }
  sill level(std.y) std.origin
  head level(std.y) std.origin
  shelf_line distance(window_foot, along: front.face_p.v) sill
  head distance(window_head, along: front.face_p.v) top_fs
  glazed := plane(u: hint(dir: std.y)) hint(origin: (length, 0, 0))
  glazed aligned std.side
  glazed.origin raised(d: length, along: std.x) std.origin
  in glazed {
    low := point hint((0, 16.2))
    high := point hint((0, 25.7))
    low level(std.y) std.origin
    high level(std.y) std.origin
    low level(std.z) sill_in
    high level(std.z) head_in
    glass := Pane(low, high, half: front_breadth / 2 - window_side - trim_width)
  }
  window := solid(std.solids.Prism(frame.outline, from: -root - trim, to: 0mm))
  view_out := solid(std.solids.Prism(glass.outline, from: -1.5 * wall, to: past / 4))
  in back.face_p {
    light := point hint((back_breadth / 2, light_rise))
    light level(std.y) std.origin
    back_foot.p1 distance(light_rise, along: back.face_p.v) light
    light_ring := radius(light_r + trim_width) circle(center: light)
    light_hole := radius(light_r) circle(center: light)
  }
  porthole := solid(std.solids.Prism(face(light_ring), from: -root, to: trim))
  view_aft := solid(std.solids.Prism(face(light_hole), from: -1.5 * wall, to: 2 * trim))

  // the chimney on the roof
  in crown {
    stack_at := point hint((3, 0))
    stack_at level(std.y) std.origin
    std.origin distance(chimney_at, along: std.x) stack_at
  }
  chimney := Chimney()
  chimney seats(turn: 0deg, up: std.z, east: std.x) stack_at

  // the wheel on the console, sunk in it by half
  in dash {
    lip := point hint((-8, 11.7))
    lip level(std.y) std.origin
    std.origin distance(shelf, along: std.z) lip
    hub := point hint((-8, 10.8))
    hub below(d: wheel_drop) lip
  }
  wheel := Wheel()
  wheel seats(turn: 0deg, up: dash.normal, east: dash.u) hub

  // the lettering on the back wall, inside
  lettered := plane(u: hint(dir: std.y)) hint(origin: (wall, 0, height - words_drop))
  lettered.u parallel(sense: opposite) back.face_p.u
  lettered.v parallel(sense: same) back.face_p.v
  lettered.origin level(std.y) std.origin
  lettered.origin distance(-wall, along: n) back.face_p
  in lettered {
    crease := point hint((0, words_drop))
    crease level(u) lettered
    crease level(std.z) ceiling.origin
    lettered.origin distance(words_drop, along: v) crease
    words := letters.Wall(from: -words_deep, to: 0.1mm)
  }

  body := solid(roofed)
  repeat s in [starboard_door.frame, port_door.frame, window, porthole, chimney.body] { s union body }
  open := solid(room)
  repeat s in [starboard_door.opening, port_door.opening, view_out, view_aft, chimney.bore, words.text] {
    s union open
  }
  over_deck := solid(std.solids.Prism(ground.all, from: 0mm, to: 2 * past))
  over_deck common open
  inside := solid(wheel.body)
}
