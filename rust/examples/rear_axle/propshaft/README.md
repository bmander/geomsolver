# The propeller shaft

`Propshaft(rear: Flange, front: Flange)` carries the gearbox's turn to the pinion of the rear axle. It
is drawn from the two flanges it is given and from nothing else of the car, so a gearbox moved in
`layout.sv` takes the shaft with it.

| file | what it is |
|---|---|
| `dims.sv` | the design table, with the claims that size it |
| `joint.sv` | `Joint`: the cross, its four cups with needles, seals and rings; the ears and bores of a yoke |
| `parts.sv` | the yokes, the splined shafts, the tube, the centre bearing's hanger, the bolts |
| `unit.sv` | `Propshaft`: every part in place, and what it claims |
| `propshaft.sv` | the unit between the skeleton's two ports, with the two flanges it meets |
| `propshaft.svd` | the arrangement drawing, and the parts' colours |

```
solventc rear_axle/propshaft/dims.sv
solventc rear_axle/propshaft/propshaft.sv
solventc rear_axle/propshaft/propshaft.sv --no-check --no-diagnose --interference
solventc rear_axle/propshaft/propshaft.svd --sheet arrangement --png sheet.png
```

Run these from `rust/examples/`. The first takes seconds, the others two to four minutes.

## The design

Two pieces and three joints. The outer joints' centres are 50 mm off their flanges, past the nut that
stands in each. The middle joint is halfway between them and 2 mm above their line, so that its
needles roll and do not wear one place. That offset is `rise` in `dims.sv`; on the car it is set by
shimming the bracket from the floor. Each shaft is then 684 mm between joints.

- **Critical speed.** A 65 x 2 mm steel tube pinned at its ends whirls at
  `(pi / 2 L^2) sqrt(E I / (rho A))`. In one piece, over 1366 mm, that is 5750 rpm, under the 6200 rpm
  the shaft must reach. With a margin of 1.5 the formula allows 1074 mm; at 684 mm the margin is 3.7.
  The formula takes the shaft as plain tube and the centre bearing as rigid.
- **Phase.** The rear shaft's two yokes are in line and the front shaft's are a quarter turn apart. The
  joints are bent 2.26, 0.34 and 1.93 degrees, rear to front. What they leave uncancelled is what one
  joint at 1.14 degrees would; the limit taken is 1.53.
- **The joints.** Trunnions 16.8 mm across, with 23 needles of 2.5 mm in each cup, in the outside size
  of a Spicer 1310. At 1155 N·m each trunnion carries 18.3 kN and bends at 400 MPa. The needles last
  16 500 hours on a mean 300 N·m at 3000 rpm.
- **The rear shaft** slides 16 mm either way on a 1.5 x 25 spline, sealed by a 35 x 50 x 8 lip seal.
- **The front shaft** runs in a 6007 bearing beside the middle joint, a slinger on either side, in a
  rubber ring in a cast bracket. Two M8 bolts go up from that into the floor. The yoke comes off its
  spline by one M14 bolt, which draws it up on the bearing; the bolt is to pull 40 kN and no more.
- **The flanges.** Four M10 x 22 bolts of class 12.9 hold each by friction at 1272 N·m, a tenth over
  the duty: that rests on 53 kN in each bolt and a coefficient of 0.15 between dry faces. Were there no
  friction, the bolts would carry it in shear at 127 MPa.
  Each goes in, and takes a 13 mm ring spanner, between the yoke's ears.

It is 91 bodies, and about 13.8 kg with the hanger.

## What is not as it is made

- The spline teeth and the bearing are `std`'s, and its bearing has no cage and no seals.
- The balance weights stand where they would be welded. Their size comes from no balancing.
- Cups are pressed in bores drawn to the same size. The trunnions, the needles and their track touch
  without play, and the needles of a cup are one body.
- No grease nipple, and no locking on the M14 bolt. Threads are plain shanks.
- The car's floor is not drawn, so the two M8 bolts end in air.
- The joint's inner sizes, its 27 mm snap ring, the bolts' preload and the limits on the joints' angles
  are standard practice from memory, not checked against a catalogue.
