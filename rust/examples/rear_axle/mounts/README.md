# The rear axle's mounts

Everything in rubber between the car, its subframe and its differential, with every bolt: 48 bodies,
7.3 kg. `Mounts()` stands in the car's frame and takes its places from `layout.sv`.

| file | what it is |
|---|---|
| `dims.sv` | the design table: the loads, the rubber, the bolts, and the claims that check them |
| `parts.sv` | the bolts, nuts and washers, the stop ring and the two kinds of bush |
| `bracket.sv` | `Bracket`: the casting behind the differential |
| `unit.sv` | `Mounts`: each bush and bolt drawn once and placed, with what it claims |
| `mounts.sv` | the unit on the axle's skeleton, against plain shapes for what it bears on |
| `mounts.svd` | one sheet, and the parts' colours |

```
solventc rear_axle/mounts/dims.sv                                # the design table, in a second
solventc rear_axle/mounts/mounts.sv --lint                       # every claim judged
solventc rear_axle/mounts/mounts.sv --no-check --interference    # no two parts overlap
solventc rear_axle/mounts/mounts.svd --sheet arrangement --png sheet.png
```

Run these from `rust/examples/`. The last three take one to two minutes each.

## The design

**Behind.** A ductile iron bracket bolts to the cover's four pads with M12 10.9 bolts, 15.5 mm in
the iron. Its arm is a web between two flanges, and its eye holds a bush across the car. Slots over
and under the bush's core leave it soft at a cruise, and shut to a stop under torque. An M14 bolt
clamps the bush's core between the subframe's lugs. The fill plug still comes out to the rear,
under the arm.

**In front.** The bushes are the differential's own, and their bolts stand upright, so torque loads
them along the axis, where the rubber is softest. A urethane ring over and under each eye, 0.5 mm
off it, is the stop. The lower ring works against the subframe's boss. The upper one works against
a 9 mm steel washer as wide as the eye, which stands on the bush's sleeve under the bolt's head.
The bolts are M12 × 90, 8.8 and no stronger, since the sleeve they clamp is thin. Their nuts go on
from below, under the subframe's plate.

**To the car.** Each corner of the subframe hangs from a bush pressed up into its sleeve. An M14
bolt goes up through the core, 25 mm into the car. The rubber laps over the shell's flange and under
its foot, as the stops up and down, and slots fore and aft are the stops along the car. The large
washer under the core holds the subframe up if the rubber fails.

**In what order.** The bracket goes on the cover first, with its bush pressed in, while the
differential is on the bench. The lower stop rings are laid on the subframe's bosses, and the
differential is lowered in, the bracket's bush between the rear lugs, which are open upward. The
cross bolt goes through from the left. The upper rings, the wide washers and the front bolts go in
from above, and their nuts from below. The subframe, with everything on it, is then bolted up to the
car.

## The numbers

The loads are first gear at the engine's most and, across the car, a corner at half a g with a ton
on the axle. All of this is by hand formula, good to perhaps a quarter.

| mount | rubber | load | it moves | stiffness |
|---|---|---|---|---|
| rear | natural, 70 Shore A | 11.8 kN | 3.6 mm | 458 N/mm, then about 7000 on the stop |
| front right | the differential's, and urethane | 13.8 kN | 0.8 mm | 696 N/mm, then the ring |
| body, up | natural, 60 Shore A | 4.4 kN | 5.3 mm | 231 N/mm, then the stop |
| body, along | as above | 3.4 kN | 5.8 mm | 216 N/mm, then the stop |
| body, across | as above | 1.2 kN | 0.9 mm | 1330 N/mm |

The differential's nose lifts 0.7° at the most. The rubber is squeezed at most 26% and the urethane
11%, at 15 MPa. The bracket's arm is stressed to 34 MPa, and the wide washer over each front sleeve
to 154.

## What is assumed

- The subframe's lugs are flat to a radius of 14 mm about the cross bolt, and its plates under the
  front bushes to 12 mm about the nuts.
- The top end of each subframe sleeve is flat, its bore's corner broken 1 mm. The car is flat to a
  radius of 43 mm about each bolt.
- The urethane is 95 Shore A with a modulus of 45 MPa, a typical figure and not a maker's.

## What is not drawn as it is made

- Threads are plain cylinders, each at its major diameter.
- The bushes are drawn as moulded, unloaded, and without the shells' swaging.
- The bracket has no core marks, gate or casting number.
