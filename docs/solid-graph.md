# One solid graph, built by what its root needs (#1068)

The design is #1068's; the rules a change must hold are [generating.md](contract/generating.md)'s
("One solid graph, built by what its root needs") and the kernel's
[kernel.md](../rust/cad-kernel/contract/kernel.md)'s ("A recipe is built from its root"). This
file keeps the measurements the gates were read from.

All times are wall-clock seconds of one run on one machine (4 cores, the bench's release build of
its runner, `kernels/cad-kernel` at brep-bench 4f4cd16, pathed to this repository's kernel), each
entry run alone.

## G0: the 49 sweep entries both ways

brep-bench 4f4cd16's 49 entries that sweep (`swept/*`, `scale/*`), each built three ways: `cut_from`
at the membership bar the entry wrote before the door (its own), `cut_from` at the door's bar
(`door::bar`), and as 4f4cd16 writes it, `sweep` then `combined` (the door, then the Boolean). The
door's bar against the entry's own separates what the bar costs from what the road does: the
entries the road costs are those where the third column stands far above the second (the coil
spring 36 s against 3.1; the spheroid wheel, the drafted slot, the growing lead), the bar alone
the coil spring's 0.65 against 3.14. Volumes and areas of the three agree to the last column.

| entry | `cut_from`, its own bar: wall s / CPU s / faces | `cut_from`, the door's bar | `sweep` then `combined` | volume, area agree (rel.) |
|---|---|---|---|---|
| scale/box-screwed-inside-a-rod-a-hundred-times-larger | 5.82 / 18.5 / 23 | 6.15 / 19.7 / 23 | 5.53 / 18.3 / 23 | 0.0e+00 |
| scale/spline-bar-screwed-through-rod-ten-times-larger | 10.38 / 25.4 / 9 | 12.33 / 32.5 / 9 | 12.62 / 33.6 / 9 | 0.0e+00 |
| swept/ball-on-a-leaning-stem-swung-partway | 1.84 / 5.6 / 13 | 1.47 / 4.0 / 13 | 2.11 / 5.7 / 13 | 0.0e+00 |
| swept/bar-end-turned-into-a-floor | 0.51 / 0.9 / 10 | 0.50 / 0.9 / 10 | 1.30 / 3.7 / 9 | 0.0e+00 |
| swept/bar-plunged-aslant-into-plate | 0.12 / 0.2 / 15 | 0.14 / 0.2 / 15 | 0.14 / 0.3 / 15 | 0.0e+00 |
| swept/bar-swung-partway-into-ring-sector | 0.09 / 0.2 / 12 | 0.08 / 0.2 / 12 | 0.10 / 0.2 / 12 | 0.0e+00 |
| swept/bar-turned-facing-the-axis | 0.22 / 0.3 / 6 | 0.22 / 0.4 / 6 | 0.40 / 0.9 / 6 | 0.0e+00 |
| swept/box-screwed-inside-a-rod | 5.89 / 18.6 / 23 | 6.01 / 18.8 / 23 | 5.13 / 17.1 / 23 | 0.0e+00 |
| swept/box-screwed-inside-a-tilted-rod | 10.11 / 34.2 / 23 | 10.03 / 34.0 / 23 | 9.48 / 32.6 / 23 | 0.0e+00 |
| swept/bull-nose-along-a-looping-spline | 2.16 / 2.6 / 24 | 2.28 / 2.9 / 24 | 1.79 / 2.3 / 24 | 0.0e+00 |
| swept/bull-nose-carried-along-a-spline | 1.51 / 3.7 / 17 | 1.56 / 3.8 / 17 | 1.42 / 3.6 / 17 | 0.0e+00 |
| swept/bull-nose-pushed-in-at-a-lean | 3.30 / 3.8 / 14 | 3.45 / 4.1 / 14 | 2.78 / 3.6 / 14 | 0.0e+00 |
| swept/bull-nose-swung-partway-into-ring-sector | 2.04 / 4.6 / 15 | 1.78 / 3.1 / 15 | 1.92 / 3.6 / 15 | 0.0e+00 |
| swept/coil-spring-pushed-aslant-through-plate | 0.65 / 1.4 / 18 | 3.14 / 6.8 / 18 | 35.95 / 90.6 / 29 | 1.2e-11 |
| swept/core-drill-pushed-aslant-through-plate | 0.23 / 0.3 / 10 | 0.29 / 0.4 / 10 | 0.13 / 0.2 / 10 | 0.0e+00 |
| swept/creased-bar-turned-through-ring-sector | 1.04 / 2.1 / 9 | 0.98 / 2.1 / 9 | 2.74 / 6.7 / 8 | 0.0e+00 |
| swept/domed-mill-swung-partway-into-ring-sector | 0.31 / 0.6 / 13 | 0.26 / 0.5 / 13 | 0.40 / 0.9 / 11 | 0.0e+00 |
| swept/drafted-slot-screwed-through-rod | 3.79 / 10.1 / 16 | 3.71 / 10.6 / 16 | 19.43 / 70.3 / 14 | 3.4e-11 |
| swept/drill-pushed-through-plate | 0.59 / 0.8 / 7 | 0.66 / 0.9 / 7 | 0.58 / 0.7 / 7 | 0.0e+00 |
| swept/drill-swung-partway-into-ring-sector | 1.53 / 4.2 / 12 | 1.58 / 4.6 / 12 | 1.81 / 5.1 / 12 | 0.0e+00 |
| swept/drum-end-screwed-through-rod | 2.03 / 4.9 / 16 | 1.69 / 4.3 / 16 | 6.01 / 15.0 / 13 | 1.3e-10 |
| swept/drum-leaning-across-a-turn | 2.61 / 7.0 / 14 | 2.55 / 7.0 / 14 | 2.56 / 6.7 / 14 | 0.0e+00 |
| swept/drum-leaning-to-a-screw | 1.38 / 3.0 / 16 | 1.42 / 3.1 / 16 | 1.28 / 3.2 / 16 | 0.0e+00 |
| swept/drum-plunged-aslant-into-plate | 0.35 / 0.5 / 13 | 0.31 / 0.4 / 13 | 0.31 / 0.5 / 13 | 0.0e+00 |
| swept/drum-pushed-through-plate | 0.05 / 0.0 / 10 | 0.03 / 0.0 / 10 | 0.04 / 0.1 / 10 | 0.0e+00 |
| swept/drum-screwed-across-ring-sector | 1.34 / 3.7 / 11 | 1.45 / 4.0 / 11 | 1.73 / 4.4 / 11 | 0.0e+00 |
| swept/drum-swung-partway-into-ring-sector | 0.04 / 0.1 / 13 | 0.06 / 0.1 / 13 | 0.06 / 0.1 / 13 | 0.0e+00 |
| swept/end-mill-slid-across-block | 0.04 / 0.1 / 10 | 0.03 / 0.0 / 10 | 0.05 / 0.1 / 10 | 0.0e+00 |
| swept/end-mill-turned-about-a-line-through-its-end | 0.04 / 0.1 / 13 | 0.04 / 0.1 / 13 | 0.05 / 0.1 / 13 | 0.0e+00 |
| swept/flat-ring-swung-partway-into-ring-sector | 0.50 / 1.1 / 13 | 0.55 / 1.2 / 13 | 0.77 / 1.8 / 13 | 0.0e+00 |
| swept/frustum-screwed-across-ring-sector | 1.82 / 3.1 / 11 | 1.90 / 3.2 / 11 | 2.11 / 3.8 / 11 | 0.0e+00 |
| swept/half-drum-swung-partway-into-ring-sector | 0.05 / 0.1 / 11 | 0.04 / 0.1 / 11 | 0.05 / 0.1 / 11 | 0.0e+00 |
| swept/key-carried-along-a-spline | 0.42 / 0.7 / 19 | 0.42 / 0.7 / 19 | 0.30 / 0.6 / 19 | 0.0e+00 |
| swept/pin-swung-through-ring-sector | 0.35 / 1.0 / 10 | 0.32 / 0.9 / 10 | 0.33 / 1.0 / 10 | 0.0e+00 |
| swept/ring-pushed-in-past-its-fold | 5.75 / 6.4 / 22 | 5.81 / 6.4 / 22 | 6.16 / 7.0 / 22 | 0.0e+00 |
| swept/short-bar-screwed-through-rod | 4.83 / 15.6 / 16 | 4.82 / 15.6 / 16 | 7.20 / 23.0 / 16 | 0.0e+00 |
| swept/spheroid-wheel-screwed-through-rod | 1.18 / 2.7 / 7 | 1.98 / 5.1 / 7 | 20.73 / 74.9 / 6 | 1.4e-11 |
| swept/spline-bar-screwed-through-rod | 11.49 / 27.5 / 9 | 12.74 / 33.9 / 9 | 12.13 / 31.5 / 9 | 0.0e+00 |
| swept/square-bar-screwed-partway-up-rod | 3.99 / 12.7 / 11 | 4.11 / 13.2 / 11 | 6.32 / 20.7 / 11 | 0.0e+00 |
| swept/square-bar-screwed-through-rod | 5.53 / 17.8 / 14 | 5.42 / 17.3 / 14 | 9.48 / 30.8 / 14 | 0.0e+00 |
| swept/square-thread-at-a-growing-lead | 5.21 / 14.4 / 54 | 5.00 / 13.9 / 54 | 21.14 / 57.8 / 54 | 1.1e-11 |
| swept/square-thread-with-a-run-out | 6.55 / 20.7 / 13 | 6.78 / 21.6 / 13 | 10.76 / 33.7 / 13 | 0.0e+00 |
| swept/tilted-box-pushed-aslant-through-plate | 0.19 / 0.3 / 12 | 0.21 / 0.3 / 12 | 0.20 / 0.4 / 12 | 0.0e+00 |
| swept/torus-screwed-through-a-tilted-rod | 4.20 / 9.3 / 7 | 4.81 / 10.3 / 7 | 2.90 / 6.1 / 7 | 0.0e+00 |
| swept/torus-screwed-through-rod | 1.26 / 2.4 / 6 | 1.26 / 2.4 / 6 | 3.32 / 6.0 / 6 | 1.3e-11 |
| swept/torus-slid-through-rod | 0.09 / 0.1 / 4 | 0.18 / 0.2 / 4 | 0.32 / 0.7 / 4 | 0.0e+00 |
| swept/v-bit-engraving-stopped | 0.67 / 1.0 / 11 | 0.89 / 1.4 / 11 | 1.63 / 4.7 / 11 | 0.0e+00 |
| swept/v-wheel-screwed-through-rod | 2.01 / 3.6 / 10 | 2.00 / 3.4 / 10 | 2.90 / 7.5 / 7 | 5.2e-11 |
| swept/v-wheel-slid-across-block | 0.07 / 0.1 / 9 | 0.08 / 0.1 / 9 | 0.10 / 0.2 / 9 | 0.0e+00 |
| **total wall** | 116.2 | 123.5 | 226.7 | |

## G2: each entry as a recipe, planned and plain

Each entry built as 4f4cd16 writes it — `sweep` then `combined`, which is now a graph planned from
its root — in the planned mode and in the plain mode (`plan::in_mode`; no rule, the sweep whole
then the Boolean), with the rule the planned build took (`SOLVENT_PLAN_SAY`). **The gate: every
entry within 1.25× of `cut_from`'s time at the door's bar, and one set with the plain plan** —
volume and area (the largest relative difference of the two), and of 4000 points drawn in their
joint box by a fixed sequence, none on either boundary read in one and out of the other. Every
entry is one set; the largest ratio is 1.18 (`torus-slid-through-rod`, 0.22 s). An asterisk marks
an entry timed again alone on a quiet machine, its first run having shared it with a build.

| entry | rule | `cut_from` (door's bar) | planned | plain | planned / `cut_from` | volume, area | points apart |
|---|---|---|---|---|---|---|---|
| scale/box-screwed-inside-a-rod-a-hundred-times-larger | Arrangement | 6.15 | 5.14 | 4.41 | 0.84 | 0e+00 | 0 of 4000 |
| scale/spline-bar-screwed-through-rod-ten-times-larger | ReachTrim | 12.33 | 11.89 | 11.66 | 0.96 | 0e+00 | 0 of 4000 |
| swept/ball-on-a-leaning-stem-swung-partway | Arrangement | 1.47 | 1.36 | 1.97 | 0.93 | 0e+00 | 0 of 4000 |
| swept/bar-end-turned-into-a-floor | Arrangement | 0.50 | 0.47 | 1.29 | 0.94 | 0e+00 | 0 of 4000 |
| swept/bar-plunged-aslant-into-plate | Arrangement | 0.14 | 0.13 | 0.13 | 0.96 | 0e+00 | 0 of 4000 |
| swept/bar-swung-partway-into-ring-sector | Arrangement | 0.08 | 0.07 | 0.09 | 0.85 | 0e+00 | 0 of 4000 |
| swept/bar-turned-facing-the-axis | Arrangement | 0.22 | 0.17 | 0.29 | 0.78 | 0e+00 | 0 of 4000 |
| swept/box-screwed-inside-a-rod | Arrangement | 6.01 | 4.98 | 4.22 | 0.83 | 0e+00 | 0 of 4000 |
| swept/box-screwed-inside-a-tilted-rod | Arrangement | 10.03 | 9.66 | 8.11 | 0.96 | 0e+00 | 0 of 4000 |
| swept/bull-nose-along-a-looping-spline | Arrangement | 2.28 | 1.72 | 1.81 | 0.75 | 0e+00 | 0 of 4000 |
| swept/bull-nose-carried-along-a-spline | Arrangement | 1.56 | 1.61 | 1.37 | 1.03 | 0e+00 | 0 of 4000 |
| swept/bull-nose-pushed-in-at-a-lean | Arrangement | 3.45 | 3.14 | 2.75 | 0.91 | 0e+00 | 0 of 4000 |
| swept/bull-nose-swung-partway-into-ring-sector | Arrangement | 1.78 | 1.45 | 1.78 | 0.81 | 0e+00 | 0 of 4000 |
| swept/coil-spring-pushed-aslant-through-plate | Shadow | 3.14 | 3.00 | 33.31 | 0.96 | 1e-11 | 0 of 4000 |
| swept/core-drill-pushed-aslant-through-plate | Arrangement | 0.29 | 0.23 | 0.10 | 0.80 | 0e+00 | 0 of 4000 |
| swept/creased-bar-turned-through-ring-sector | Arrangement | 0.98 | 0.98 | 2.38 | 1.00 | 0e+00 | 0 of 4000 |
| swept/domed-mill-swung-partway-into-ring-sector | Arrangement | 0.26 | 0.29* | 0.38 | 1.11 | 0e+00 | 0 of 4000 |
| swept/drafted-slot-screwed-through-rod | Clip | 3.71 | 3.05 | 16.04 | 0.82 | 3e-11 | 0 of 4000 |
| swept/drill-pushed-through-plate | Arrangement | 0.66 | 0.54 | 0.47 | 0.83 | 0e+00 | 0 of 4000 |
| swept/drill-swung-partway-into-ring-sector | Arrangement | 1.58 | 1.51 | 1.84 | 0.95 | 0e+00 | 0 of 4000 |
| swept/drum-end-screwed-through-rod | Clip | 1.69 | 1.63 | 4.91 | 0.96 | 1e-10 | 0 of 4000 |
| swept/drum-leaning-across-a-turn | Arrangement | 2.55 | 2.40 | 2.37 | 0.94 | 0e+00 | 0 of 4000 |
| swept/drum-leaning-to-a-screw | ReachTrim | 1.42 | 1.25 | 1.14 | 0.88 | 0e+00 | 0 of 4000 |
| swept/drum-plunged-aslant-into-plate | Arrangement | 0.31 | 0.25 | 0.25 | 0.80 | 0e+00 | 0 of 4000 |
| swept/drum-pushed-through-plate | Arrangement | 0.03 | 0.02 | 0.04 | 0.85 | 0e+00 | 0 of 4000 |
| swept/drum-screwed-across-ring-sector | Arrangement | 1.45 | 1.29 | 1.62 | 0.89 | 0e+00 | 0 of 4000 |
| swept/drum-swung-partway-into-ring-sector | Arrangement | 0.06 | 0.04 | 0.04 | 0.66 | 0e+00 | 0 of 4000 |
| swept/end-mill-slid-across-block | Arrangement | 0.03 | 0.03 | 0.05 | 1.14 | 0e+00 | 0 of 4000 |
| swept/end-mill-turned-about-a-line-through-its-end | Arrangement | 0.04 | 0.04 | 0.05 | 0.95 | 0e+00 | 0 of 4000 |
| swept/flat-ring-swung-partway-into-ring-sector | Arrangement | 0.55 | 0.51 | 0.65 | 0.93 | 0e+00 | 0 of 4000 |
| swept/frustum-screwed-across-ring-sector | Arrangement | 1.90 | 1.84 | 2.00 | 0.97 | 0e+00 | 0 of 4000 |
| swept/half-drum-swung-partway-into-ring-sector | Arrangement | 0.04 | 0.05 | 0.05 | 1.07 | 0e+00 | 0 of 4000 |
| swept/key-carried-along-a-spline | Arrangement | 0.42 | 0.37 | 0.30 | 0.88 | 0e+00 | 0 of 4000 |
| swept/pin-swung-through-ring-sector | ReachTrim | 0.32 | 0.34 | 0.32 | 1.08 | 0e+00 | 0 of 4000 |
| swept/ring-pushed-in-past-its-fold | ReachTrim | 5.81 | 5.46 | 5.87 | 0.94 | 0e+00 | 0 of 4000 |
| swept/short-bar-screwed-through-rod | Arrangement | 4.82 | 4.24* | 7.47 | 0.88 | 0e+00 | 0 of 4000 |
| swept/spheroid-wheel-screwed-through-rod | Clip | 1.98 | 1.93 | 29.31 | 0.97 | 1e-11 | 0 of 4000 |
| swept/spline-bar-screwed-through-rod | ReachTrim | 12.74 | 11.38* | 17.14 | 0.89 | 0e+00 | 0 of 4000 |
| swept/square-bar-screwed-partway-up-rod | Arrangement | 4.11 | 3.53* | 9.02 | 0.86 | 0e+00 | 0 of 4000 |
| swept/square-bar-screwed-through-rod | Arrangement | 5.42 | 4.76* | 15.49 | 0.88 | 0e+00 | 0 of 4000 |
| swept/square-thread-at-a-growing-lead | Arrangement | 5.00 | 5.49* | 34.42 | 1.10 | 1e-11 | 0 of 4000 |
| swept/square-thread-with-a-run-out | Arrangement | 6.78 | 5.83* | 15.88 | 0.86 | 0e+00 | 0 of 4000 |
| swept/tilted-box-pushed-aslant-through-plate | Arrangement | 0.21 | 0.21* | 0.28 | 1.02 | 0e+00 | 0 of 4000 |
| swept/torus-screwed-through-a-tilted-rod | ReachTrim | 4.81 | 4.62* | 3.82 | 0.96 | 0e+00 | 0 of 4000 |
| swept/torus-screwed-through-rod | Clip | 1.26 | 1.45 | 4.27 | 1.15 | 1e-11 | 0 of 4000 |
| swept/torus-slid-through-rod | Arrangement | 0.18 | 0.22* | 0.41 | 1.18 | 0e+00 | 0 of 4000 |
| swept/v-bit-engraving-stopped | Arrangement | 0.89 | 0.88* | 2.42 | 1.00 | 0e+00 | 0 of 4000 |
| swept/v-wheel-screwed-through-rod | Clip | 2.00 | 2.19 | 3.48 | 1.10 | 5e-11 | 0 of 4000 |
| swept/v-wheel-slid-across-block | Arrangement | 0.08 | 0.07 | 0.12 | 0.88 | 0e+00 | 0 of 4000 |

**Each rule is measured faster than the plain plan on some case** (#880 P1): the arrangement on
`bar-end-turned-into-a-floor` (0.47 against 1.29) and `creased-bar-turned-through-ring-sector`
(0.98 against 2.38); the shadow on `coil-spring-pushed-aslant-through-plate` (3.0 against 33.3);
the clip on `spheroid-wheel-screwed-through-rod` (1.9 against 29.3) and
`drafted-slot-screwed-through-rod` (3.1 against 16.0); the reach trim on `spline-bar-screwed-through-rod`
(11.4 against 17.1) and `ring-pushed-in-past-its-fold` (5.5 against 5.9); the pieces, which no entry
reaches, on `solid_graph`'s ball-end mill plunged, run along a slot and drawn out (0.03 against 74).

## G3: the board

The board's times for G0's entries are the planned column above: the entries are 4f4cd16's as
written, compiled unchanged against this kernel (`swept::sweep` a handle, `boolean::combined` over
a B-rep and a handle).

## G4: a drawing's sweeps as nodes, its classes as the plan's rules

Each drawing's body exported (`export::exact`, no tolerance asked) as its graph built by its plan,
and in the plain plan (`plan::in_mode(Mode::Plain)`: the stock built from its nodes, each sweep by
the door at the node's bar, 2e-3 mm, then the Boolean), timed with admission and the blank, each
planned build run twice (the two agreeing to 0.03 s; the first given). One machine, 4 cores.

| drawing | rule | planned (s) | plain (s) | volume, planned / plain (mm³) | faces |
|---|---|---|---|---|---|
| the Wankel rotor (`fixtures::wankel`) | Envelope | 0.47 | refused: the door reads no candidate for the bore's pocket (`Curved`) | 1844829.486963 / — | 5 / — |
| a drum turned through a ring sector (`closed_characteristics::turned_drum`) | Region | 0.01 | 0.05 | 62.831853 / 62.831853 | 10 / 10 |
| the twist drill, one flute 10 mm (`fixtures::drill::reduced`) | Sheet | 0.31 | 8.58 | 560.199439 / 560.187421 | 6 / 8 |
| the twist drill as configured | Sheet | 2.10 | 19.40 | 1250.449396 / 1250.359772 | 11 / 15 |
| `generation/rack_cut_gear.sv`, 20 teeth | Sheet | 1.13 | 0.57 | 6830.950949 / 6830.952256 | 43 / 123 |
| `solid_sweeps/rack.sv`, one tooth space | Sheet | 0.23 | 0.25 | 9042.502714 / 9042.502789 | 4 / 8 |
| `punch.sv`'s drum aslant (the closed class) | the kernel's Arrangement | 0.24 | 0.24 | 656.192237 / 656.192237 | 10 / 10 |

**Each of the drawing's rules is measured faster than the plain plan on some case**: the envelope
where the door builds nothing, the region 5×, the sheet 28× on one flute and 9× on the drill as
configured. The two agree where both build to what the door's bar allows over the swept faces
(the drill's 2e-5 and 7e-5 of its volume, read at 2e-3 mm; the rest to 2e-7 or better). **The
20-tooth rack-cut gear is the case the sheet loses**: the door cuts its 20 placements whole in half
the time, into 123 faces where the sheet's sector, patterned, makes 43. The generated gears stay on
the sheet's rule as #1068 decides (inside the blank one clean sheet, and the sector and pattern its
mesh is read by); a precondition that hands a gear's placements to the door where it is the faster
is a measurement of its own, not taken here.

## G6: requests past sweeps, each measured first

None is built: no case in the library or on the bench shows its cost.

**A pattern of placed copies carried round.** `screwed_copies`' tube (12/9.5 × 10 mm) slotted by a
2 mm slab screwed at a 50 mm lead, cut at `n` placements turned evenly about its axis, each a
`Swept` node of the body's graph (G4), the arrangement taking each:

| copies | built (s) | faces |
|---|---|---|
| 1 | 2.11 | 12 |
| 2 | 4.41 | 19 |
| 4 | 9.85 | 33 |
| 8 | 19.48 | 64 |

The cost is one placement's, 2.4 s, a copy: a restricted build carried round would cost about one
sector's, whatever `n`. But every closed-class sweep a document in the library cuts is cut at one
placement (a census of every example's bodies through `admission::admit_body`: `punch`, `plunge`,
`slot`, the threads, `coin`, … each 1), and brep-bench's sweep entries are single cuts. The bodies
that cut many copies — `rack_cut_gear`'s and `gauged_gear`'s 20, `shaft_drive`'s 15 to 60, the
engine's pulleys (20, 40) and ring gear (110) — are all the generating class's, already built as one
sector patterned (`brep::sweep::sector`). The request waits for a closed-class drawing of copies.

**Consecutive toolpath moves** (#931). brep-bench 4f4cd16's five CNC entries, through the plan
(`cut_from` is the graph `blank − sweep`) against the kernel before #1068:

| entry | rule | planned (s) | before (s) |
|---|---|---|---|
| cnc/flat-end-mill-profile | Pieces | 0.12 | 0.25 |
| cnc/ball-end-surface-raster | Pieces | 36.40 | 38.42 |
| cnc/bull-nose-profile | Pieces | 0.38 | 0.39 |
| cnc/pocket-with-an-island | Pieces (three cutters) | 4.59 | 5.16 |
| cnc/five-axis-dome | refused `Curved` at one cutter | 0.64 | 0.69 |

Every toolpath the rules take is taken by the pieces rule, which already asks each move only of
what the moves before it left: a graph of one node a move would make the same cuts in the same
order. What stopped the five-axis dome there was a road (a curved cutter under a motion no road read), not
a request: it builds since #1155's radial passes, and a leaning mill's turn about a line its axis
meets has a road of its own (`pieces::leans`). #931's tangency band is the Boolean's.

**A `Family` or a grown body asked within a region.** In every example (a census of each solid's
recipe), every `Family` node (the lofts, the paths' tubes, the turbine blade) and every `Grown` node
(`house`'s rounded body, `tetrahedron_grown`) is a root or goes on a body; none is cut from one or
bounds one, so none is ever asked within a region.
