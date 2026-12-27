# CADGenBench's editing tasks: where #993 stands (draft)

**Measured in one build on 27 December: `main` at 066f4d23f with #1715 merged in.** #1715 was not on
`main` yet, so this is not a release's score; only 209 is known to need it.

The 32 tasks were written by hand in Solvent from the benchmark's own words. The benchmark's answers are
gated and were not looked at, and its scorer was not run. **"Right"** means the change in volume agrees
with one worked out by hand from the file's own sizes.

## Count

| | before | now |
|---|---|---|
| right | 15 | **25** |
| right, but the file written is invalid in OCCT | 1 (215) | 0 |
| part of it right | 2 (207, 214) | 0 |
| wrong: it builds, and is not what was asked | 0 | 0 |
| refused | 9 | 2 (211, 240) |
| can't be said in Solvent | 5 | 5 (201, 203, 241, 244, 249) |

"Before" is `main` at a4b9f2cde with #1533.

## What changed

| task | asked | before | now | by |
|---|---|---|---|---|
| 207 | three bosses shortened to 30 mm | two of three | right: −11,762.1229 against 3 · 32 · π(8² − 5²) = 11,762.1232 | #1626 |
| 209 | 2.5 mm thicker in +Z | refused | right: 25,593 upright lines each as long as they should be (below) | #1715, and its document |
| 214 | the largest bore 5 mm smaller | its 2 mm round not made | right: the round takes 250.10916 against 250.10908 | its document: the round is with the sleeve's own end, not the file's top |
| 215 | a 1 mm disc to 2 mm | right, file invalid | right, file valid | #1598 |
| 217 | the bore 2 mm wider | the file did not read | right: −1,476.548547 against 470π = 1,476.548547 | #1518 to read it, #1690 to cut it |
| 238 | 55 mm thick to 50 mm | refused | right: −16,656.30 against 16,656.06, the two slices taken out as OCCT measures them | #1626 |
| 242 | four bosses 100 mm to 120 mm | refused | right: +16,493.361432 against 40π(12.5² − 5²) = 16,493.361431 | #1702 |
| 246 | a hexagonal boss 1 mm lower | refused | right: −156.093088 against 156.093088 | #1560 |
| 248 | a block 30 mm to 40 mm high | refused | right: +64,650.99 against 64,651.0 ± 2.3 | #1626 |
| 250 | a boss lengthened to a hole | refused | right: +4,049.604367 against 4,049.604 | #1560 |

The other tasks give what they gave in the trial builds. The kernel now measures the files themselves a
little differently, so the hand figures of 208, 212, 215, 218, 224, 229, 230, 231, 243 and 247 **have still
not been worked again**. Every file written is valid in OCCT but 202's, whose own file is invalid as given.

**Next: 241.** #1812 (`walls sharp rounds`) lets it be said: the 18 mm blend taken off and laid again at
14 mm, valid in OCCT, +11,305.5 mm³. It is not counted above.

## Still refused

| task | why |
|---|---|
| 211 | two seams of the file cross the cutting plane too shallowly: "a cylinder's pieces do not close" |
| 240 | the file contradicts itself (E072: a face's outer loop turns against its sense). A named refusal, meant |

## The one that was wrong

**209.** Its first document united the part with itself lifted 2.5 mm. That is 2.5 mm thicker only where the
part is at least 2.5 mm thick: at its thin edges the lifted copy leaves a gap under it, and 107 of 25,593
upright lines through the result are too short. The document is now the part swept up 2.5 mm, which #1715
builds: 116,896.406 mm³, and none of those lines is off by more than 0.001 mm.

## What was found on the way

* **246 and 248 were wrong in the writing first.** 246's cut stood 19.5 nm off the plane it was meant for,
  a height typed to three places. 248's new corners were three rounds meeting mitred where the file's are
  balls, 31.07 mm³ too full; the rim is now rounded on the solid its upright rounds leave.
* **A valid file and a plausible volume did not show either 209 or 248.** Only the hand sum did.
