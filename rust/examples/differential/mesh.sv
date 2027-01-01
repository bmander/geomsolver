// The differential gears' mesh, checked as it rolls: in the case's frame a spider turns on the pin
// and a side gear on the axle at their teeth's ratio, as they do while the car corners.  A spider's
// pitch is the mesh's whole cycle.  The claim says the teeth never close their backlash at
// any sample over it: the two are conjugate, both cut by the one crown gear.
unit mm
use std
use std.motion (turns)
use std.place (seats)
use differential.bevel (Spider, Side)
use differential.dims (bevel, spider_teeth, side_teeth, spider_back, spider_bore, side)

spider := Spider(t: spider_teeth, g: bevel, back: spider_back, bore: spider_bore)
spider seats(turn: 180deg / spider_teeth.N, up: std.x, east: std.z) std.origin
gear := Side(t: side_teeth, g: bevel, front: side.front,
  back: side.back, hub: side.hub, end: side.end, bore: side.bore)
gear seats(turn: 0deg, up: std.z, east: std.x) std.origin

param t: Angle over (0deg, 360deg / spider_teeth.N)
spider_turn := frame
spider_turn turns(1) std.x
fix(value == t) spider_turn
gear_turn := frame
gear_turn turns(1) std.z
fix(value == -spider_teeth.N / side_teeth.N * spider_turn.value) gear_turn
spider_at := spider.body at spider_turn
gear_at := gear.body at gear_turn
claim over t {
  spider_at clear(0.02mm) gear_at
}
