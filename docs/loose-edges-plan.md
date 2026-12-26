# Loose edges: a cut meets each one where the file left it

A plan for cutting bodies whose faces do not quite meet (#993), from CADGenBench 207, 211 and 246.
**Overtaken: step 1 is #1615, steps 2 to 6 are #1626**, whose text and contract say what was built: the
reach stops at a sine of 0.1, and a cut nearer along the edge is refused by name. What follows is the plan
as it stood before, its numbers from a throwaway branch. The code named is in `rust/cad-kernel/src/`.

## The problem

A STEP file's neighbouring faces may stand a little apart along the edge they share. The reader
measures that gap and the edge carries it as its tolerance: up to 0.153 mm in 211, 0.021 in 207.

A cut across such an edge ends in one place on the first face and in another on the second, and
the edge itself crosses at a third. Where the three do not become one corner, the outline is left open and
the Boolean refused: "a shell of the arrangement is kept on one side ... and dropped on another", or
"pieces end nowhere".

## The rule

> **A cut's lines end at the point where the edge itself crosses, from as far away as that edge was
> measured off its faces, and no farther.**

This is the kernel's rule already (#976, "A vertex reaches an edge as far as its own edges were
measured off"). These places beside it do not follow it yet:

| step | place | today | under the rule |
|---|---|---|---|
| 1 | `props::crossings` | an edge starting outside its sheet is measured as if its foot moved from the start | measured along the border until the foot moves |
| 2 | `boolean::crossings` | an edge's crossing lands anywhere within its looseness of the plane (2.5 µm off in 211) | placed exactly, where the edge does cross |
| 3 | `points_on` | reaches as far as the gap | the gap over the sine of the angle the surfaces meet at, as `on_meeting` does for the kernel's own tolerance |
| 4 | `traced_meeting_with` | a crossing off the surface starts no trace, so a face crossed only at loose edges gets no line | it starts one from its foot on both surfaces, unless a traced line passes within its reach |
| 5 | `pieces_of_face` | two line ends at one corner are one place within `NODE`, 1e-3 | also within what each end was measured off that corner |
| 6 | `measure_merged` | a cut edge keeps the file edge's measurement | measured again on the faces it now bounds |

## The bound

- The gap is the one the reader **measured** on that edge. It is no setting, and nothing looks farther
  because a neighbour is loose.
- An exact edge has no gap, and exact bodies are cut as before: the trial passes the kernel's fast
  suite (1,357 tests). Its slow tests have not been run.
- Step 3 divides by the sine. The trial stops at 0.0175, 57 times the gap, which would make 0.153 mm into
  8.7. **I recommend refusing by name below a sine of 0.1**, ten times the gap.
- Step 6 records the gap measured. The trial believes one of up to twice the file's gap: the edge's own,
  and that of the loosest file edge at either end, since a cut's edge runs off its sheet at such a corner.

## What was measured

211, cut by a plane at height z, with step 1 in. Main refuses all of these but 89.

| z | trial | above + below − whole, of 3,038,789 mm³ |
|---|---|---|
| 89 (built on main too) | builds, checks | −0.00001 |
| 80.4636 (the reported cut) | builds, checks | −0.00008 |
| 75 | builds, checks | −0.0006 |
| 70 | builds, checks | −0.0010 |
| 60 | builds, checks | 0.0008 |
| 65, 50, 30 | builds, checks | 0.0006, 0.0041, −0.0023 |
| 20 | builds, checks | −0.0226 |
| 10 | builds, checks | −0.0212 |
| 85, 40, 69.9, 70.1, 70.5 | refused, as today | |

Before step 1 these sums were off by up to 2.26 mm³. **That was the measuring, not the solids.**

- **246:** a box across its sliver, (−14, 42, 3) to (−10, 46, 6), builds and checks, cut and common. Two
  larger cuts, at z 4.5 and at y 43.7, are still refused. Its reported cut, away from the sliver, was a
  different fault with its own fix: two loose edges bounding one face merged as one.
- **207:** a rod inside a through-hole, touching nothing, builds with the body's volume unchanged, and so
  does its edit as a drawing.
- **209, 238 and 248:** their refused edits build. 238's flat cuts build and check at all eight heights tried, five
  of which main refuses.
- **Not cured:** 242's ring on a boss, refused with the same words as 211 was; a later step of 211's own
  edit ("a cylinder's pieces do not close"); and 250, whose result fails the check on a pole's edge.

## How a wrong join is caught

> **The pieces a face is cut into add up to the face.**

With step 1 this can be read closely enough to use. It would be checked in the Boolean, only on faces
where a loose corner was joined, and refused by name with the face and the edge. How much difference the gaps
at those corners can account for has still to be worked out.

## What stays refused

- a loose edge running nearly along the cut (the sine bound);
- a corner whose lines end farther off than its edges were measured;
- a cut inside a gap, crossing the edge where a face does not reach;
- pieces that do not add up.

## The smallest bodies the kernel makes

- **For 211:** a block 10 × 10 × 1, one edge bowed 0.01 mm off its faces, the rest exact.
- **For 246's sliver:** the same block with two edges there, bowed 0.015 and 0.007 mm apart.

I bowed the edge four ways and cut each body three ways: a notch in the middle of the edge, a notch at its end,
and right across the block. Main refuses all thirty commons and cuts. The trial builds all thirty,
each checks, and each pair adds up to the whole to rounding. These faces stand at right angles, so
they do not test step 3; that needs a leaning tool.

## Open

1. 85 traces one meeting twice. 40 and the heights beside 70 have not been looked at.
2. 242's ring and the later step of 211's edit.

The 0.02 mm³ at z 20 and 10 is step 1's fault again, not the cut's: on two faces a loose edge crosses its
sheet's border and back between two of the places the kernel samples it. It is 7e-9 of the body.

## The order

1. **Step 1**, a fault of its own: it is wrong on main without any cut.
2. **Step 2**, which widens nothing: it moves a point from near the plane onto it.
3. Steps 3 to 6 with the check on pieces, held to the small bodies. They work
   on one corner together, so I expect them to be one change.

This is a bug fix under an existing rule. The sine bound is the one number here
that is a choice.
