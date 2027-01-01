// The subframe as a frame of beams along its tubes' middles, under first gear's full torque: what
// the hand calculations in `dims.sv` leave out, the members sharing the load.  The body mounts are
// held pinned, where the car holds them in rubber, and each bend is a corner.
unit mm
use std
use rear_axle.layout (front_mount, rear_mount, body_front, body_rear, body_mount)
use rear_axle.subframe.dims (steel, main, limb, front, rear, side, arm, pull, roll, skew)
use rear_axle.subframe.parts (Place)

component second(r: Length, t: Length) := pi * (r^4 - (r - t)^4) / 4
component section(r: Length, t: Length) := pi * (r^2 - (r - t)^2)

// A member from `a` to `b`.  A beam is drawn in a plane, so each has its own, level across it.
component Member(a: Place, b: Place) {
  dx := b.x - a.x
  dy := b.y - a.y
  dz := b.z - a.z
  long := sqrt(dx^2 + dy^2 + dz^2)
  across := hypot(dx, dy)
  along_ := fix(origin == (a.x, a.y, a.z), dir == (dx / long, dy / long, dz / long)) axis
  level_ := fix(origin == (a.x, a.y, a.z), dir == (-dy / across, dx / across, 0)) axis
  own := fix(origin == (a.x, a.y, a.z)) plane
  own.u parallel(sense: same) along_
  own.v parallel(sense: same) level_
  in own {
    start := fix((0mm, 0mm)) point
    end := fix((long, 0mm)) point
    span := line(start, end)
  }
}

// One side's joints, `s` 1 on the left and -1 on the right.
component Joints(s: Scalar) {
  foot := {x: front.x, y: s * side.y, z: front.z}
  bend := {x: side.bend, y: s * side.y, z: front.z}
  top := {x: rear.x, y: s * side.top_y, z: rear.z}
  arm_foot := {x: front.x, y: s * arm.foot_y, z: front.z}
  knee := {x: arm.knee_x, y: s * arm.knee_y, z: body_mount.z}
  sleeve := {x: body_front.x, y: s * body_front.y, z: body_mount.z}
  // a front bush over the crossmember, on its bracket
  under := {x: front.x, y: s * front_mount.y, z: front.z}
  bush := {x: front_mount.x, y: s * front_mount.y, z: front_mount.z}
}
left := Joints(s: 1)
left_level := Member(left.foot, left.bend)
left_climb := Member(left.bend, left.top)
left_rise := Member(left.arm_foot, left.knee)
left_reach := Member(left.knee, left.sleeve)
left_bracket := Member(left.under, left.bush)
right := Joints(s: -1)
right_level := Member(right.foot, right.bend)
right_climb := Member(right.bend, right.top)
right_rise := Member(right.arm_foot, right.knee)
right_reach := Member(right.knee, right.sleeve)
right_bracket := Member(right.under, right.bush)
front_cross := Member({x: front.x, y: -arm.foot_y, z: front.z},
  {x: front.x, y: arm.foot_y, z: front.z})
rear_cross := Member({x: rear.x, y: -body_rear.y, z: rear.z},
  {x: rear.x, y: body_rear.y, z: rear.z})
lugs := Member({x: rear.x, y: rear_mount.y, z: rear.z},
  {x: rear_mount.x, y: rear_mount.y, z: rear_mount.z})

I_main := second(r: main.r, t: main.t)
I_limb := second(r: limb.r, t: limb.t)
mains := beam(front_cross.span, rear_cross.span, A: section(r: main.r, t: main.t),
  Iy: I_main, Iz: I_main, J: 2 * I_main, Sy: I_main / main.r, Sz: I_main / main.r) of steel
limbs := beam(left_level.span, left_climb.span, left_rise.span, left_reach.span,
  right_level.span, right_climb.span, right_rise.span, right_reach.span,
  A: section(r: limb.r, t: limb.t), Iy: I_limb, Iz: I_limb, J: 2 * I_limb, Sy: I_limb / limb.r,
  Sz: I_limb / limb.r) of steel
// The brackets and the lugs only carry the load in here: blocks, stiffer than the tubes.
blocks := beam(left_bracket.span, right_bracket.span, lugs.span, A: (40mm)^2, Iy: (40mm)^4 / 12,
  Iz: (40mm)^4 / 12, J: 0.14 * (40mm)^4) of steel

// Driving forward in first gear: the nose lifts, the tail bears down and the engine's own torque
// rolls the front pair.
scenario first_gear {
  pinned left_reach.end
  pinned right_reach.end
  pinned rear_cross.end
  pinned rear_cross.start
  load left_bracket.end (0N, 0N, pull / 2 - roll - skew)
  load right_bracket.end (0N, 0N, pull / 2 + roll + skew)
  load lugs.end (0N, 0N, -pull)
  // the differential pitched by both may turn half a degree, little beside what its bushes give
  claim deflection(right_bracket.end) <= 0.6mm
  claim deflection(lugs.end) <= 2.5mm
  claim safety(mains) >= 1.5
  claim safety(limbs) >= 1.5
}
// The same with what the links bring in from the road: 3.4 kN a mount along the car, half of it
// low, where the side members start and bend, and half high, straight at the sleeves; and
// 1.2 kN a mount across it, all of it low.
scenario pushed: first_gear {
  load left_level.start (1.7kN, 1.2kN, 0N)
  load left_level.end (1.7kN, 1.2kN, 0N)
  load right_level.start (1.7kN, 1.2kN, 0N)
  load right_level.end (1.7kN, 1.2kN, 0N)
  claim safety(mains) >= 1.5
  claim safety(limbs) >= 1.5
}
// Its first modes, the differential not on it.
scenario ringing {
  pinned left_reach.end
  pinned right_reach.end
  pinned rear_cross.end
  pinned rear_cross.start
  claim mode(limbs, 1) >= 100Hz
}
