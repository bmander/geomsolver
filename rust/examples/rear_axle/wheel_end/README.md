# The wheel end

The left or the right rear wheel end: a forged hub in a double row ball bearing, the bearing bolted
to a cast knuckle, a vented brake disc, a speed sensor and a splash shield. It is 51 bodies and about
16.7 kg. `WheelEnd(hub: SquareFace, side: Scalar)` stands on `skeleton.left_hub` with `side: 1`, or on
`skeleton.right_hub` with `side: -1`.

| file | what it is |
|---|---|
| `dims.sv` | the design table, with the claims that hold it to its duty |
| `parts.sv` | the hub, the disc and its screw, the bearing unit, the speed sensor, the bolts |
| `knuckle.sv` | the knuckle as cast and then machined, and the splash shield |
| `unit.sv` | `WheelEnd`: every part in place, and what it claims |
| `wheel_end.sv` | the left one by itself, on the skeleton's port |
| `wheel_end.svd` | the arrangement drawing, and the parts' colours |

Run from `rust/examples/`; each takes a minute or less, the check for overlaps about two:

```
solventc rear_axle/wheel_end/dims.sv
solventc rear_axle/wheel_end/wheel_end.sv --lint
solventc rear_axle/wheel_end/wheel_end.sv --no-check --no-diagnose --interference
solventc rear_axle/wheel_end/wheel_end.sv --png cut.png --view 0,90 --section 'z=-24mm'
solventc rear_axle/wheel_end/wheel_end.svd --sheet arrangement --png sheet.png
```

Every part is drawn about the wheel's axis, with its stations measured outboard from the port, the
face the half shaft's shoulder bears on. The hub's face is at 64 mm.

## The design

**Loads.** They are assumed, as the car's own are not known: 5 kN on a wheel, its middle 40 mm inboard
of the disc's hat, and 320 mm rolling radius.

**Bearing.** Two rows of fourteen 14 mm balls at 40 degrees, back to back, on a 73 mm pitch circle,
23.6 mm apart. Bore 45 mm, outside 96 mm, 46 mm long. This is a size of its own and no maker's: it has
the form of their second generation hub bearings. Four M10 bolts hold its flange to the knuckle, and
the half shaft's nut draws both inner rings up between the shaft's shoulder and the hub's.

- Each row is rated 42.8 kN by ISO 281, `C = 1.3 fc cos(a)^0.7 Z^(2/3) D^1.8`, with `fc` = 59.1.
- The life comes to 2.4 million km at 90 % reliability. That is for a mild spectrum: 94 % of the turns
  straight ahead, 6 % with this wheel outermost in a corner of 0.25 g, and nothing for potholes, kerbs
  or dirt. Seals and corrosion end a real one's life sooner.
- A 0.8 g corner puts 30.7 kN on a row whose static rating is 32.1 kN (ISO 76, `f0` = 15.26). The
  factor is 1.04: a driver meets that corner many times, and below 1 it dents the track.

**Hub.** 38MnVS6, its flange 152 mm across with five M14 threads on 60 mm. The neck behind the flange
reaches 148 MPa in the 0.8 g corner, against a yield of 550 MPa. The spline is broached right through to
the nut's recess, so the nut's collar bears outside it, on the floor from 15.7 to 22.5 mm in radius:
221 MPa at an assumed 150 kN. Friction at the wheel bolts' circle carries half the axle's torque.

**Disc.** 324 x 20 mm, 37 straight vanes, held by an M8 countersunk screw with the wheel off. One stop
from 200 km/h heats its cheeks by 145 K, if each rear disc takes 12 % of the car's energy.

**Knuckle.** Ductile iron EN-GJS-450-10, 5.4 kg: a ring round the bearing, four arms and the toe link's
arm, with the layout's five eyes bored 12.2 mm, and two lugs for the caliper on 125 mm, which seats at
21 mm outboard of the port. The low arms reach 145 MPa in the corner and the lugs 146 MPa under braking,
of a 310 MPa yield.

**What turns clears what stands.** The disc is 3.8 mm from the shield's rim, 1.3 mm or more from its
screws and 6 mm from the knuckle. The sensor looks across 0.8 mm at the encoder between the rows.

**Either side.** The knuckle, shield and sensor are drawn by `side` as each other's images. Nothing else
has a hand. The disc's screw is a half turn round on the right, as the hub may be.

**Room.** All of it is within 175 mm of the wheel's axis and outboard of y = 675 mm. The knuckle stands
17 mm from the half shaft's joint at 62 mm radius. The links' forks go round eyes 42 mm wide.

## Taking it apart

The sensor comes out forward once the caliper's bracket is off. The bearing's bolts are reached through
the four 20 mm holes in the hub's flange. A wheel bolt may stand no more than 3 mm proud of the back of
the flange, or it nears the bearing's bolts.

## What is not drawn as it is made

- The caliper, its bracket, the links, the wheel and its bolts are not drawn.
- The knuckle's arms have no draft: with it their long edges cannot be rounded past the bends. Where an
  arm meets its eye, and a lug, a pad or the toe arm the ring, the corner is sharp; a casting's is not.
- Threads are plain cylinders at the major diameter, in the hole as on the bolt.
- The balls are drawn 5 um off their tracks, so there is no preload, and the cages are plain rings.
- The seals are one section each, without spring or steel case. The sensor's cable is a stub.
- The bearing's bolts and the nut are locked by nothing drawn.
