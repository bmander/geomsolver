// #3DBenchy, the 3D printing test boat (Creative Tools; brep-bench's `integration/benchy`), as one
// would describe it: a hull; a cabin on its deck, with its doors, its windows, its chimney and the
// wheel inside; a cargo box behind the cabin and a rod holder at the stern; and its name on the
// transom.  Each part is drawn on its own frame in its own module and placed here by what it stands
// on: `body` is what it adds, `open` what it opens
unit mm
use std
use std.place (raised, seats)
use std.rounds (round)
use std.solids (cut, union)
use hull
use cabin
use fittings

cabin_at := -7mm            // the cabin's back wall along the deck, from midships
rod_in := 2.505mm           // the rod holder's axis inside the transom,
rod_up := 3.9748mm          // and its head over the deck
plate_low := 5.191mm        // the name's plate, from here to here up the transom
plate_high := 8.0018mm

vessel := hull.Hull()

house := cabin.Cabin()
stands := fix((cabin_at, 0mm, hull.deck)) point
house seats(turn: 0deg, up: std.z, east: std.x) stands

box := fittings.CargoBox()
box seats(turn: 0deg, up: std.z, east: std.x) stands

at_rod := hull.Astern(vessel.form, from: hull.deck, to: hull.deck + 1mm)
rod_head := point hint((-27, 0, 12.5))
rod_head distance(rod_in, along: n) at_rod.face_p
rod_head level(std.y) std.origin
stands distance(rod_up, along: std.z) rod_head
rod := fittings.RodHolder()
rod seats(turn: 0deg, up: at_rod.face_p.v, east: at_rod.face_p.u) rod_head

at_name := hull.Astern(vessel.form, from: plate_low, to: plate_high)
plate := fittings.Nameplate()
plate seats(turn: 0deg, up: at_name.face_p.normal, east: at_name.face_p.u) at_name.foot

// what stands on the hull, the rod holder's foot faired into it; what is opened in it all; and what
// is then set in the room and on the transom
fitted := solid(vessel.body)
repeat s in [house.body, box.body, rod.body, vessel.port_hawse.ring, vessel.starboard_hawse.ring] {
  s union fitted
}
footed := solid(fitted)
footed.fitted.rod.body round(r: 0.2mm) footed.fitted.vessel.body
opened := solid(footed)
repeat s in [vessel.open, house.open, box.open, rod.open] { s cut opened }
boat := solid(opened)
house.inside union boat
plate.body union boat
