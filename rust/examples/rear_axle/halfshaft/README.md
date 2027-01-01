# The half shafts

The bar from a stub shaft's flange to a wheel's hub, with a constant velocity joint at each end.
`HalfShaft(inner: Flange, outer: SquareFace)` serves both sides. It is drawn from its two ports and
the table alone, so the bar comes out 544 mm long on the left and 510 mm on the right.

| file | what it is |
|---|---|
| `dims.sv` | the design table: both joints, the splines, the bar, the boots, and what travel and torque leave |
| `parts.sv` | the joints' parts, each drawn from numbers alone |
| `boots.sv` | the two boots, and the bar |
| `unit.sv` | `HalfShaft`: every part in its place, and what it claims |
| `halfshaft.sv` | both sides on the axle's skeleton, with the stub shafts they are bolted to |
| `halfshaft.svd` | the parts' colours and one sheet |

Run these from `rust/examples/`:

```
solventc rear_axle/halfshaft/dims.sv
solventc rear_axle/halfshaft/halfshaft.sv
solventc rear_axle/halfshaft/halfshaft.sv --no-check --png cut.png --view right --section 'x=0'
solventc rear_axle/halfshaft/halfshaft.svd --sheet arrangement --png sheet.png
```

## The design

**The inner joint** is a cross groove joint: six balls of 20.638 mm on a 32 mm radius, in straight
tracks that lean 16° one way and the other in turn. It takes both the angle and the plunge, and the
plunge is rolling. It was chosen over a tripod because the flange is drilled for six M10 on 47 mm.
Here the bolts pass through the outer race between the balls, and their heads stand clear on the
outboard side. A tripod's tulip would stand where the heads have to be. The bolts are M10 x 70 with
10 mm in the flange. A head can be drawn straight out past the boot, with 0.6 mm to spare at its
clamp, and a 15 mm socket goes over it with the joint at its full angle.

**The outer joint** is a fixed Rzeppa joint: six balls of 22.225 mm on a 35 mm radius. The bell's
tracks are centred 4 mm to one side of the joint's centre and the inner race's 4 mm to the other.
The bell is drawn in to 28.5 mm before the hub, where the knuckle closes round it.

**The hub nut** is M24 x 2, drawn up to 150 kN; the hub's seat allows 250 kN. It stands over the
hub's 31.4 mm broached hole, so its collar is 8 mm thick. The stub's teeth end 2 mm short of the
seat.

**The bar** is 29 mm across with the hub's own spline at both ends. A DIN 471 ring holds the inner
race and a round snap ring the outer.

**Attitude.** The joints are drawn at their true angle, about 2.7°. Each cage's axis lies half way
between its members' axes, and each ball is where its track crosses the cage's plane.

## The numbers

On the right side, the shorter and so the worse, with the wheel 90 mm down:

| | used | limit | left |
|---|---|---|---|
| inner joint's angle | 12.8° | 18° | 5.2° |
| plunge outward | | | 4.4 mm |
| plunge inward, from rest | | | 8.1 mm |

At rest the inner race sits 4.4 mm inboard of the outer race's middle, so that droop ends with the
balls still clear of the cap. At the peak torque of 2152 N·m the balls' contact stress is 3200 MPa
in the inner joint and 3410 MPa in the outer, against the 4200 MPa of ISO 76. The bar's first
bending speed is 7 times the wheel's top speed.

Assumed, not taken from a maker: the tracks' conformity (1.04) and contact angle (40°), the balls'
and cages' clearances, and the boots' shape.

## What is not drawn as made

- The tracks are round with 0.1 mm of room. Real ones are gothic arches that touch the ball at two
  flanks.
- The boots are drawn in their bent position but not stretched: the folds keep their shape and the
  bend is taken in one zone of a ball at the joint. Grease and vents are left out.
- The snap ring bears on its race along a circle, which `touches` does not count as a contact, so
  there is no claim for it.
- The bolts are drawn without their thread, 10 mm across to the tip.
