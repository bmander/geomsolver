// #3DBenchy's fittings, each drawn on its own frame and placed by what it stands on: the cargo box
// behind the cabin, the fishing rod's holder, and the plate its name is on.  `body` is what one
// adds to the boat, `open` what it opens in it
unit mm
use std
use std.place (aligned, raised)
use std.rounds (round)
use std.solids (cut, union, common)
use letters

box_length := 10.9984mm     // the cargo box, aft of the cabin's back wall,
box_breadth := 11.9968mm
box_height := 7mm           // over the deck,
knuckle := 5.273mm          // leaning out up to its knuckle and upright above
box_draft := 5deg
box_wall := 2.0006mm
box_front := 1.9948mm       // and its front wall, against the cabin
hold_deep := 2mm            // its hold's floor, under the deck
box_corner := 1.285mm
sunk := 0.5mm               // how far it goes down into the deck,
lap := 0.7mm                // and forward into the cabin's wall

// the cargo box: its frame's top the deck, its origin the foot of the wall it stands against, x
// forward
component CargoBox() gives (body: solid, open: solid) {
  rim := plane
  rim aligned std.top
  rim.origin raised(d: knuckle, along: std.z) std.origin
  in rim {
    repeat q in [
      (-box_length, -box_breadth / 2), (lap, -box_breadth / 2), (lap, box_breadth / 2),
      (-box_length, box_breadth / 2)
    ] { p := fix(q) point }
    starboard := line(p[0], p[1])
    fore := line(p[1], p[2])
    port := line(p[2], p[3])
    aft := line(p[3], p[0])
    plan := face(starboard, fore, port, aft)
  }
  in std.top {
    repeat q in [
      (box_wall - box_length, box_wall - box_breadth / 2), (-box_front, box_wall - box_breadth / 2),
      (-box_front, box_breadth / 2 - box_wall), (box_wall - box_length, box_breadth / 2 - box_wall)
    ] { h := fix(q) point }
    hold := face(h, -> close)
  }
  leaning := solid(std.solids.Drafted(plan, from: -knuckle - sunk, to: 0mm, draft: box_draft))
  coaming := solid(std.solids.Prism(plan, from: 0mm, to: box_height - knuckle))
  body := solid(leaning)
  coaming union body
  body.leaning.aft round(r: box_corner) body.leaning.starboard
  body.leaning.aft round(r: box_corner) body.leaning.port
  body.coaming.aft round(r: box_corner) body.coaming.starboard
  body.coaming.aft round(r: box_corner) body.coaming.port
  open := solid(std.solids.Prism(hold, from: -hold_deep, to: box_height + 1mm))
}

rod_length := 8mm
rod_r := 1.75mm
rod_bore := 1mm

// the rod's holder, on its own axis, its origin the middle of its head, z up it: a tube, its rim
// rounded
component RodHolder() gives (body: solid, open: solid) {
  in std.top {
    middle := fix((0mm, 0mm)) point
    outside := radius(rod_r) circle(center: middle)
    inside := radius(rod_bore) circle(center: middle)
  }
  body := solid(std.solids.Prism(face(outside), from: -rod_length, to: 0mm))
  body.near round(r: 0.1mm) body
  open := solid(std.solids.Prism(face(inside), from: -rod_length, to: 1mm))
}

plate_breadth := 14mm
plate_height := 3.0055mm
plate_corner := 0.5mm
plate_proud := 0.1mm        // how far it stands off what it is on, at its edges,
plate_crown := 0.0277mm     // and how much more along its middle
name_up := 0.772mm          // the name's foot, up the plate from its lower edge,
name_foot := 16.0531mm      // and where the lettering is drawn

// the name's plate, seen from inside: its frame's top what it lies on, its origin the middle of its
// lower edge, y up it and z into the boat; crowned outside, the name cut through it
component Nameplate() gives (body: solid) {
  in std.top {
    repeat q in [
      (-plate_breadth / 2, 0mm), (plate_breadth / 2, 0mm), (plate_breadth / 2, plate_height),
      (-plate_breadth / 2, plate_height)
    ] { p := fix(q) point }
    outline := (low := line(p[0], p[1])) -> round(r: plate_corner) (right_edge := line(p[1], p[2])) ->
      round(r: plate_corner) (top := line(p[2], p[3])) -> round(r: plate_corner)
      (left_edge := line(p[3], p[0])) -> round(r: plate_corner) close
  }
  in std.side {
    foot := fix((0mm, -plate_proud)) point
    head := fix((plate_height, -plate_proud)) point
    crown := fix((plate_height / 2, -plate_proud - plate_crown)) point
    back_head := fix((plate_height, 1mm)) point
    back_foot := fix((0mm, 1mm)) point
    face_c := point hint((plate_height / 2, 27))
    outside := arc(center: face_c, start: foot, end: head)
    crown in outside
    over := line(head, back_head)
    behind := line(back_head, back_foot)
    under := line(back_foot, foot)
    crowned := face(outside, over, behind, under)
  }
  letters_p := plane
  letters_p aligned std.top
  letters_p.origin raised(d: name_up - name_foot, along: std.y) std.origin
  in letters_p { name := letters.Name(from: -1mm, to: 1mm) }
  body := solid(std.solids.Prism(outline, from: -1mm, to: 0.5mm))
  faced := solid(std.solids.Prism(crowned, from: -plate_breadth, to: plate_breadth))
  faced common body
  name.text cut body
}
