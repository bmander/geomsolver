# The subframe

One welded steel frame. It carries the differential on its two front bushes and its rear one, and
the inner ends of the five links each side. Four rubber mounts hang it from the car. It is drawn in
the car's own frame, from the axle's layout, and is one body of S420 steel, 24.8 kg.

`unit.sv` has `Subframe()`, which takes nothing. `subframe.sv` stands it on the skeleton with the
differential's own front bushes on their seats.

| file | what is in it |
|---|---|
| `dims.sv` | the design table, and the claims that size it |
| `parts.sv` | straight, bent and swaged tubes, and the plates |
| `frame.sv` | the left half, its image, the rear lugs, and the whole |
| `unit.sv` | `Subframe()` and the room it must leave |
| `loads.sv` | the tubes as a frame of beams, under first gear's torque |
| `subframe.svd` | the colours and one sheet |

## Design

- The front crossmember, 60 x 3.5, passes under the shaft's tunnel, its middle 144 mm below the
  axle. The rear one, 60 x 3.5, runs from sleeve to sleeve, swaged to 48 at its ends.
- The side members and the arms to the front sleeves are 48.3 x 3.2, bent to 100 and 65 mm. The side
  members pass level under the half shafts, then climb to the rear crossmember.
- Four outriggers, 40 x 3, and 5 mm plates carry the top links. Every link's eye goes between two
  cheeks, 42 mm apart.
- Each front bush stands on a boss on a 5 mm channel. Its bolt's nut is reached from below, past the
  crossmember, with a 23 mm socket that has 0.5 mm to spare.
- The rear bush goes between two 6 mm lugs, 64 mm apart.

## The numbers

First gear's full torque on the axle is held between the front bushes and the rear one, and the
pinion's rolls the front pair. By hand, against a yield of 420 MPa:

| part | stress, MPa | allowed |
|---|---|---|
| front crossmember | 97 | 210 |
| rear crossmember | 186 | 280 |
| arms to the front sleeves | 266 | 280 |
| front bushes' brackets | 87 | 210 |
| rear lugs | 203 | 280 |
| rear outriggers, 8 kN of cornering at the wheel (assumed) | 215 | 280 |

The frame of beams in `loads.sv` takes the whole of it at once. Yield over the worst stress is 1.72
in
the crossmembers, which is worse than the hand figure of 2.25, and 2.39 in the side members and
arms. The front bush moves 0.50 mm and the rear 2.21 mm. The limit on the rear one, 2.5 mm, is a
choice: half a degree of pitch. The first mode of the bare frame is 157 Hz. Its mounts are pinned,
not
rubber, and it says nothing of the welds or the plates, nor of fatigue.

Room, as claimed in `unit.sv`:

- 9.0 mm to an outline of the differential (8 needed). The outline is a simple one drawn here from
  its
  table, not the differential's own solid.
- 16.3 mm outside the shaft's tunnel.
- 24.4 mm or more to the half shafts, with the wheel 90 mm up, level and 90 mm down (15 needed).
  Their
  joints are assumed 100 mm long.

## Not drawn as it is made

- The frame is one body, without the joints between its tubes and plates. Its weld fillets are
  rounds.
- These joints are left sharp, where the kernel did not finish a round or left a sliver: the low
  front
  brackets, the front cheek of the low rear one, the toe brackets' feet, the front outriggers in
  their
  cheeks, the rear lugs, and the strips between the cheeks.
- The top links' eyes stand higher than the 95 mm the rest keeps under, so their cheeks reach 128
  and
  113 mm.
- The front cheek of the toe link and the top rear link's share a gap, and are 3 mm there.
- There is no paint drain, no locating hole and no bracket for pipes.
