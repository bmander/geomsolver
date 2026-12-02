# Shells, written in Solvent

`shell` is not a feature of the kernel. It is a word of the standard library
(`rust/lib/std/rounds.sv`, `use std.rounds (shell)`), written over things the language says anyway:

- `A shell(t: 2mm) B` keeps of the body `B`'s faces are of only what lies within `t` of one of its
  faces not among `A`'s: the body hollowed to walls `t` thick, open through `A`'s faces.
- `shell(t: 2mm) X` keeps what lies within `t` of everything outside `X`: a sealed hollow.

Its body is a cavity, `{ c | c inside B }` with each kept face's wall `{ p | p distance(<= t) w }`
cut from it, cut from the body. Like a round, it acts on the body after the body's other terms.

The field reads every shell point by point, and the kernel builds it exactly, held to that
reading, and exported by `solventc --step` and `--stl`: the cavity is the body as its other terms
make it, less what lies within `t` of each face kept — each face's wall swept in along its normal,
a tube within each concave edge, a ball within each concave corner, and past a wall's edge beside
an opening the tube about that edge — whatever surfaces its faces lie on (`brep::offset::hollow`).
Only a body shelled and rounded as well is left to the field, and an exact export says so.

Read them in this order:

| File | What it shows |
|---|---|
| `tray.sv` | **The word.** A box open at its top, `tray.near shell(t: wall) tray`. The cavity runs out through the rim and lies on none of the box's faces. Built exactly: 11712 mm³. |
| `float.sv` | **Sealed.** `shell(t: wall) float`: every face closed, a hollow inside no face reaches; the body is two shells. Built exactly: 8427 mm³. |
| `drawer.sv` | **Open through a side.** `drawer.north` is the side its section's `north` edge sweeps: the hollow runs out through it. Built exactly: 5184 mm³. |
| `step.sv` | **A reflex corner.** An L sealed: within its concave edge the cavity is rounded by an arc of radius `wall` about the edge, not met square. Built exactly: 3600 − 8 (160 − π) mm³. |
| `polygons.sv` | **Corners of other angles.** A hex box open at its top (inner faces at 120°) and a sealed right-triangular wedge (acute corners, the section scaled about its incentre). Both built exactly. |
| `enclosure.sv` | **Arcs, and something in the hollow.** A rounded enclosure: each corner's arc moved in about its centre, the inner faces tangent as the outer ones are. A screw post on the floor is added to the shelled body by naming it first (`case := solid(enclosure)`), so the shell does not hollow the post. Built exactly. |
| `cup.sv` | **A whole circle.** A cylinder open at its top: its section one circle, moved in to one of radius 18. Built exactly: 2928π mm³. |
| `hopper.sv` | **Walls meeting the opening at a slant.** A hopper whose wall leans in over its open top ends in a rounded lip: past the wall's edge a point is nearer the rim than the wall's plane. A flared tray's walls lean out, and run straight up through the opening. Both built exactly. |
| `pocketed.sv` | **What is cut is shelled with the body.** A tray with a pocket in its top, open at the top, and a plate with a bore, sealed: the cavity less each cut grown by `wall`, so a wall stands round the pocket and under its floor, rounded within its edges, and a tube of wall round the bore. Both built exactly. |
| `plinth.sv` | **A boss put on the body.** A union is not hollowed term by term: the cavity reaches up from the slab into the boss, rounded by `wall` within the boss's foot. Built exactly: 16500 less the slab's, the foot's 100 − 10π + 8/3 and the boss's cavities. |
| `chimney.sv` | **A boss open at its top.** `plinth.boss.near` left open: the hollow runs up through it. Built exactly. |
| `bosses.sv` | **Square and round.** A plate with a square boss and a round post, sealed: a quarter round along each edge of the square foot, one turned round the post's circle. Built exactly. |
| `can.sv` | **A turned body.** A rectangle turned about its own edge, sealed: the band moved in and the caps moved in to meet it. Built exactly: 3576π mm³. |
| `openings.sv` | **What lies past a wall's edge.** A boss standing on an opening keeps a quarter round about its foot below it; an L shelled thicker than half its arms leaves no hollow and stays whole; a pocket's faces left open let the hollow run out through it. Built exactly: 3248 − 8/3 + 62π/3, 9000 and 4128 mm³. |

`rust/gcs-core/tests/shell_examples.rs` holds each file to what its comments say: each exact
body's volume to its closed form to 1e-9, each refusal's words. `rust/gcs-cli/tests/cli.rs`
(`the_shells_export_and_measure_within_their_tolerance`) writes each exact body as STEP and STL
within 10 µm and measures it. `tests/shell.rs` holds the word's own cases, read point by point at
a lattice against their closed forms.
