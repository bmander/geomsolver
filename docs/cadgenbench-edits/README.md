# The 32 editing tasks of CADGenBench, written by hand in Solvent (#993)

Each `.sv` here is one task of [CADGenBench](https://github.com/huggingface/cadgenbench), written
from the task's own words over its `input.step`, as a person would who has the file open and has
not seen the answer. The benchmark's answers are in a gated dataset and were not looked at. There is
no runner and nothing here is scored by the benchmark's scorer. To run one, put the task's
`input.step` beside the file:

```
solventc 205.sv --step out.step                 # 238 takes --solid lowered, 245 --solid taller, 211 --solid part, 209 --solid thick
```

All were run on one build: main at a4b9f2cde with #1533 (a pole's gap). **"Right"** means the change
in volume was worked out by hand from the file's own sizes and the result has it, by this kernel's
measure. Every file written was then opened in OCCT 8.0.1, which finds all valid but 215's and
202's, and 202's `input.step` is invalid there as it was given. Volumes are mm³.

**Out of date below here:** the counts and the table are of the old build. `write-up.md` has the new ones.

## Count

| | tasks |
|---|---|
| right | **15** — 202 204 205 206 208 212 218 224 225 229 230 231 243 245 247 |
| edit right, the file written is invalid in OCCT | **1** — 215 |
| part of it right | **2** — 207 214 |
| refused | **9** — 209 211 217 238 240 242 246 248 250 |
| can't be said | **5** — 201 203 241 244 249 |
| **wrong** | **0** |

Of the refusals: 6 are one message of the Boolean's ("a shell of the arrangement is kept on one side
of … and dropped on another"), 1 is another of its ("a cylinder's pieces end nowhere", which also
costs 207 its third boss), and 2 are files that do not read.

## Every task

| task | asked | result | |
|---|---|---|---|
| 201 | four pockets' walls in by 6 mm | can't be said | see below |
| 202 | an opening's rim up 10 mm | right | 4398374.118691; 4382320.580232 + π(40² − 33²)·10 |
| 203 | 7 impeller blades to 5 | can't be said | see below |
| 204 | two holes 20 mm apart to 30 mm | right | 4554.524515, unchanged as it must be. The file's holes are 24 mm apart, not 20 |
| 205 | two holes removed | right | 439535.734822 |
| 206 | three holes removed | right | 849835.736002; + 1696.460. Needs #1533 |
| 207 | three bosses shortened to 30 mm | two of three | the third: "a cylinder's pieces end nowhere". Needs #1533 |
| 208 | two chamfers to 3 mm rounds | right | 2110322.966526 |
| 209 | 2.5 mm thicker in +Z | refused | "a cylinder's pieces end nowhere" |
| 211 | the top face up 10 mm | refused | "a shell of the arrangement…", of a B-spline |
| 212 | a 2 mm round on a flange's rim | right | 1399163.497948 |
| 214 | the largest bore 5 mm smaller | part | 1891710.979696: the sleeve is right, its 2 mm round at the mouth is not made (flush faces stay two) |
| 215 | a 1 mm disc to 2 mm | right, file invalid | 55073.823415; a spline face's parameter curves run off its sheet where it closes to a point |
| 217 | the bore 2 mm wider | refused | the file does not read (E072) |
| 218 | a boss's round removed | right | 3416986.291878 |
| 224 | a groove filled | right | 76189.704246 |
| 225 | round-topped bosses 5 mm lower | right | 410187.178161; 439514.777969 − 5π(32.5331² + 28.4368²) = 410187.16, the radii to four places |
| 229 | a bore 15 mm to 10 mm | right | 400839.204119 against 400839.14076 (1.6e-7 of the body). Needs #1533 |
| 230 | three crank pins 76.2 mm to 60 mm | right | 3182918.975917 |
| 231 | two ribs 10 mm thicker | right | 643848.047835 |
| 238 | 55 mm thick to 50 mm | refused | see below |
| 240 | a boss 10 mm longer | refused | the file contradicts itself (E072: a face's outer loop turns against its sense) |
| 241 | a blend 18 mm to 14 mm | can't be said | see below |
| 242 | four bosses 100 mm to 120 mm long | refused | "a shell of the arrangement…", of a torus. Each ring alone is exact: 4123.340 |
| 243 | a threaded boss 1.5 mm to 3 mm | right | 297414.588177 |
| 244 | a 20 mm blend to 50 mm | can't be said | see below |
| 245 | an enclosure 5 mm taller by its three flanges | right | 124583.289131 against 124583.288062 |
| 246 | a hexagonal boss 1 mm lower | refused | "a shell of the arrangement…", of a torus |
| 247 | the central bore to 310 mm | right | 49909847.537327 against 49909847.537294, both its rounds laid again |
| 248 | a block 30 mm to 40 mm high | refused | "a shell of the arrangement…", of a B-spline. The block alone is exact: 160146.874853 |
| 249 | ribs 25 mm to 30 mm thick | can't be said | see below |
| 250 | a boss lengthened to be flush with a hole | refused | "a shell of the arrangement…", of a plane. The lengthening alone is exact: 4049.604 |

238 the short way, 2.5 mm cut off each side, builds (404518.278987), and then its 1 mm round is refused
("its section reaches across the seam where a face goes on tangent into another beside a straight
edge along a curved seam"). The long way keeps the caps and takes the middle out; its flat cut is
refused. `238-flat-cut.sv` is that cut alone. At z = ±25, ±24.5 and ±23.2 it builds; at ±23.75, ±23.5,
±22, ±21.5 and ±18 it is refused.

## What a drafter would want to say in the five

No spelling is proposed here.

* **201** — "These walls, 6 mm in, and the rounds along them stay as they are." Eight walls of the file
  move; their corner and floor rounds follow, same radii.
* **249** — "These two walls, 2.5 mm out each, everything that runs into them following." The same as
  201, with eleven rounds a side, some running out in free-form faces.
* **241** — "This blend is 14 mm, not 18." The blend is a free-form face between free-form walls: the
  old one has to go, and the walls run on to where they meet, before a new one can be laid.
* **244** — "This blend is 50 mm, not 20, and the 1 mm rounds along it are laid again." The same as 241,
  with three rounds standing on the blend, and only some edges of the corner rounded.
* **203** — "This feature is one of seven; make it one of five." Two spiral blades come off with the hub
  closed behind them, and the rest are placed a fifth of a turn apart. Each blade overlaps the next in
  bearing, so nothing simple that is drawn cuts one out.

## How often the three things left undone get in the way

| left undone | tasks |
|---|---|
| a round of the file removed or resized, the faces beside it run on | **2** cannot be said without it (241, 244); 201 and 249 want the near thing, a round that follows its wall. 218's was removed by filling the corner by hand |
| single edges chosen | **1** (244), and only after its old rounds are off |
| a face's radius read as a number | **0** need it. 230 would be shorter: its 8.1 mm is (76.2 − 60)/2 worked out by hand |

So what holds the tasks back most is the Boolean on files from other programs (seven of the nine
refusals, and one of 207's bosses), then faces of a file moved or removed with what touches them
following (all five that can't be said).

## The gates of #993 as they stand

| stage | gate | |
|---|---|---|
| 1 | every file the kernel writes reads back | not measured again here |
| 1 | all 32 `input.step` read to closed solids agreeing with OCCT | **not met**: 30 of 32 read; 217 and 240 are refused |
| 2 | a document that only names a file exports the same solid | **not met**: of the 30 that read, exported with nothing done to them, 25 are valid in OCCT, 202 is invalid as given, and **4 go in valid and come out invalid**: 211, 215, 238, 249 (five faces in all, below) |
| 3 | each brep-bench edit chooses its faces from the file, the same from another kernel's file | not measured here |
| 4 | brep-bench's edits all right (52 cases then, 60 now) | **not met**: 42 right, 16 refused (7 turned loops, 9 of splines), 2 wrong. Of the two, `rounded-block-top-moved-up` is put right by #1537 and `hemisphere-rim-round` is off by 3.4e-5 through a spline OCCT wrote |
| 5 | CADGenBench 203 and 204 | **half**: 204 right, 203 can't be said |
| 6 | a runner, scored by the benchmark's scorer | **not built**; this table is by hand |

The five faces of stage 2, by their centres, each with four edges:

| task | face |
|---|---|
| 211 | two spheres' faces, (−148.08, −70.57, −19.85) and (72.71, −85.42, −7.97) |
| 215 | a B-spline's, (−35.93, −8.41, −12.52), area 0.15 |
| 238 | a B-spline's, (66.67, −15.92, −11.17), area 4.7 |
| 249 | a cylinder's, (−124.87, 171.07, 19.80), area 3.0 |

## Taking a file's rounds out: what was tried

`cad_kernel::taken_out` (#1658) takes rounds out and closes the hole with the faces round them, each
run on. It was measured on the 27 benchmark files whose rounds the survey could read. A **run** is
every round of one size that touches, with the corner patches between: what a person points at.

| | runs, of 968 | their rounds, of 2,300 |
|---|---|---|
| `taken_out`, a spline neighbour run on straight | **79** | 171 |
| a round's neighbour rolled on by its own ball between its own two walls, other nets on round their own circles | **66** | 155 |

Of the refusals 131 are one corner piece repeated in part 202, with nothing to close against. In the
second row 8 runs gave no answer in the time allowed. The second row's code is the branch
`claude/issue-993-rounds-rolled-on`, not merged.

Counted by pieces it looks better than it is: 357 of 2,464 rounds came out with some set that held
them, but nine sets in ten were a piece of a longer round.

* **Why rolling on looked right.** Of 1,942 rounds refused, 790 stop first at a neighbour that is
  itself a round kept as a spline, which leaves its wall when it is run on straight.
* **Why it stalls.** Rolled on, more edges go on, and then do not meet, or meet in the wrong place.
  The likely reason, not shown: a neighbour of another size was rolled against the round being taken
  out, so without it that neighbour is another surface altogether, not the same one carried on.
* **The next road, and why it is not taken.** Take out every round that touches, whatever its size,
  back to the sharp solid, and roll the others again at their own radii. That needs the large groups
  to come out first, and they do worst: 8 of 134 runs of 10 to 29 faces, none of 13 of 30 or more.
