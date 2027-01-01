# A car's rear axle

The [differential](../differential/README.md) and everything that connects to it, each a unit of its
own: the propeller shaft, the two half shafts, the wheel ends, the subframe and the mounts.

| file | what it is |
|---|---|
| `layout.sv` | where the units meet and the room each has: the one table they share |
| `ports.sv` | the interfaces that type a port |
| `skeleton.sv` | `Skeleton`: every joint as a port, drawn from the layout alone |
| `rear_axle.sv` | the axle: the differential and the five units on its ports, and what one bears on of another |
| `rear_axle.svd` | the whole on one sheet, a colour for each unit |

## How it is divided

A unit is a directory. Its `unit.sv` exports one component, which is given the ports it joins and
draws everything between them. No unit reads another's files: each reads the layout, the ports and
the differential's table. So each is drawn and tested on the skeleton, without the others.

Modules are named from the top, `rear_axle.propshaft.dims` and never `dims`. A name is resolved from
the document opened, not from the file that uses it, so two units' `dims` would be one file.

| directory | component | given |
|---|---|---|
| `propshaft/` | `Propshaft(rear: Flange, front: Flange)` | `skeleton.input`, `skeleton.gearbox` |
| `halfshaft/` | `HalfShaft(inner: Flange, outer: SquareFace)` | `skeleton.left` and `left_hub`, or `right` and `right_hub` |
| `wheel_end/` | `WheelEnd(hub: SquareFace, side: Scalar)` | `skeleton.left_hub` and `1`, or `right_hub` and `-1` |
| `subframe/` | `Subframe()` | the layout |
| `mounts/` | `Mounts()` | the layout |

## Each joint, and who draws what

What lies further from the differential brings the fasteners, unless it is said here.

| joint | one side | the other side |
|---|---|---|
| pinion flange | differential: flange with a 30 mm radius recess, 4 tapped M10 on 40 mm | propshaft: a flange whose spigot centres in the recess, and the 4 bolts. The pinion's nut stands 24 mm in radius and 17 mm proud of the face: clear it |
| gearbox flange | not drawn: its twin, as if the same nut stood in it | propshaft: as above |
| stub shaft flanges | differential: flange with a spigot of 30 mm radius, 3 mm proud, 6 tapped M10 on 47 mm | halfshaft: the inner joint's body, and the 6 bolts |
| half shaft in hub | halfshaft: shoulder, male spline (`es: -0.02mm`), thread and nut | wheel_end: bearing ring the shoulder bears on, hub with the spline's way, the seat and recess of the nut |
| wheel | wheel_end: hub, disc and the wheel's bolt holes | not drawn |
| front bushes | differential: rubber and sleeve | subframe: a boss and plate under each sleeve, `front_mount.grip` through, flat to `front_mount.eye_r`; mounts: the bolts, nuts, a washer as wide over each sleeve, and a stop ring over and under each eye |
| rear mount | differential: four tapped pads on the cover, its `rear_pad` | mounts: the bracket, its 4 bolts, its bush and its cross bolt; subframe: two lugs, `rear_mount.lug` thick |
| body mounts | subframe: four sleeves of `body_mount.bore_r` | mounts: the bushes, bolts and washers up to the car's underside, which is not drawn |
| links | subframe: the inner eyes' brackets; wheel_end: the outer eyes on the knuckle | the links are not drawn |

## The room each has

- **propshaft**: within `prop.tunnel` of the line between its two flanges' centres, from the pinion
  flange forward. A centre bearing's bracket may leave it upward only.
- **halfshaft**: within `half_shaft.joint_r` of its own line for `inner` from the stub shaft's flange
  and `outer` from the bearing's face, and within `bar_r` between them. Everyone else stays 15 mm
  clear of that, with the wheel anywhere in `wheel.travel` up or down. But the bearing and the knuckle
  close in on the joint at the hub: there the joint's body is within 30 mm of the wheel's axis for its
  last 12 mm, and 3 mm is enough.
- **wheel_end**: inside the rim, `wheel.rim_r` about the wheel's axis, and outboard of y = 640 mm.
- **subframe** and **mounts**: clear of the differential's housing by 8 mm but where they hold it,
  below `body_mount.car`, and more than 110 mm off the ground, which is `wheel.r` below the wheel's
  axis. The top links' brackets alone may reach z = 130 mm, within 30 mm of their eyes.
  The drain and fill plugs must come out downward and rearward.
