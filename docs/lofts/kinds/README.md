# Lofting a square to a circle: what #243's "mixed kinds" still needs

A study for the owner's decision. No code was written. Every result marked *run* comes from a small document solved with the build of #1666.

## The decision

**When a line edge is lofted to an arc edge, which surface is meant?** There are three natural answers, and they are different solids. For a 20 mm square, a Ø20 circle and a length of 30 mm:

| | how points are paired | volume | walls |
|---|---|---|---|
| 1. By place | equal fraction along each edge (an arc's by angle) | 10742.86 mm³ | not rational, so STEP would need a fitted surface |
| 2. By weights | the line is written with the arc's weights, then paired | 10777.25 mm³ | exact rational surfaces |
| 3. Flat triangles and cones | a plane touches both ends along every ruling | 11141.59 mm³ | exact planes and cones |

![The three solids, and their sections half way along](compare.png)

**They look different too.** 1 and 2 keep a crease at each corner all the way to the circle, and pull in between the corners. 3 has flat sides, and its corners blend into the round. 1 and 2 can hardly be told apart by eye.

The three documents are `by_place.sv` (an approximation in short cubic pieces, 10742.53 mm³), `by_weights.sv` and `by_planes.sv`.

**Recommendation: 2 for `std.stations.Ruled`, spelled as a sheet between the two edges (spelling B).** It is exact and needs no test of an edge's kind anywhere. It is also what `Ruled` says today: straight rails between corresponding points, each corner's rail an edge. 3 is what sheet metal wants, and probably what somebody expects who asks for a smooth transition. It has its own word, `std.panels.Developable`, which makes the sheet but not yet the closed solid (see the end).

#243 says a word that chooses by kind is needed. I found it isn't.

## What today's words say

- **Surface 3, as one running section** (*run*, 11141.6): `lofts/square_to_circle.sv`, a rounded square whose corner radius grows. It is written for this one shape, not for two given faces.
- **Surface 2, by hand** (*run*, 10777.247685 against 10777.247679 by quadrature): each line and arc is written as a cubic spline with `weights [1, (1 + 2 * cos(45deg)) / 3, (1 + 2 * cos(45deg)) / 3, 1]`, then joined corner to corner. Its STEP file writes with six faces.
- **The same, shorter** (*run*, same volume): `s0 := spline(ak0, bk0)` is the ruled sheet between two such splines, and `e0 := s0 at s` its section.
- **A weight that reads `s`** works (*run*). #243 says this can't be said yet; that part is out of date.
- **The first and last corner of any edge**, whatever its kind: `p coincident(t == 0) e` and `(t == 1)` (*run*).

## What they don't say

| tried | answer today |
|---|---|
| `Ruled(square, round)`, `round` of four arcs | E040: an arc has `start`, not `p1` |
| the same, `round` one circle | E080: 4 links and 1. Consistent with "correspondence is stated": the circle is cut into four arcs |
| a sheet between a line or spline and an arc | E103: each item must be a spline |
| a weight reading the arc's radius, length or angle | E107 or E103: weights are needed before the solve |
| a curve traced across a rail inside a running section, given the section's `s` | E101: the inner component "was not given" the number |
| two components of one name, one for lines and one for arcs | E071 |
| `when radius(e) > 0mm` to detect an arc | E101 on a line |

## Three spellings

In all three, the user writes what they write today: `body := solid({ p | some s: p in std.stations.Ruled(square, round).f at s })`.

### A. Trace the rail's point (surface 1)

```
component Between(a: path, b: path, h: Scalar, v: Scalar) {
  p := point
  q := point
  p coincident(t == v) a
  q coincident(t == v) b
  construction rail := line(p, q)
  m := point
  m coincident(t == h) rail
}
// in Ruled, per pair of edges:
side := trace(Between(ea, eb, h: s).m over v in (0, 1))
```

- **For:** no new form. It means just what it says, for every kind of edge.
- **Cost:** a trace inside a running section must accept that section's number. Walls between a line and an arc are not rational, so they are fitted to a tolerance, and an exact measure is lost.

### B. A sheet between two edges of any kind (surface 2, recommended)

```
// in Ruled, per pair of edges:
skin := spline(ea, eb)
in st.n { side := skin at s }
```

- **For:** the form exists. It only stops refusing lines and arcs. `std` stays free of kinds, and walls stay exact.
- **Cost:**
  - `flatten/sheets.rs` writes a line or an arc as a spline over the pair's shared weights.
  - An arc's weight comes from its *solved* angle, and weights are fixed before the solve today. This is the real work; I have not designed it.
  - Two lines must still give today's plain walls, names and numbers.
  - A line pairs with an arc of 180° at most: past that the line's point runs backwards first and the wall folds. (An earlier version of this study said 240°, which holds for two arcs.)
  - Faces that aren't parallel have no flat section on this surface where an arc is paired.
  - Two arcs of different angles, or an arc and a freely shaped spline, share no weights. Refuse them by name at first.
- **Against:** "written with the arc's weights" is a rule to learn, where A's "same fraction" is not. The two differ by 0.3% in volume here.

### C. Choose by the edge's kind

```
when ea is arc { … a weighted edge … }
when ea is line { … }
```

- **For:** general; other words could use it.
- **Cost:** a new test in the language, and still B's weight that reads an arc. `std` then spells out every pairing of kinds, and again for each kind added later.
- **Against:** it grows the language for something B does without it.

## Two problems found on the way

Closing `std.panels.Developable` into a solid with the two end faces (`shell := { q | q in panel or q in foot or q in top }`) would give surface 3 for any two faces. Today:

1. On `developable/square_to_round.sv`'s own shape (200 × 120 to Ø100) it is refused: "the faces do not close: an edge near [0.171, -50.007, 150] bounds one face".
2. On the 20 mm square to Ø20 above it had not finished after 250 s, when I stopped it.

I have not looked for the causes. They seem worth an issue of their own, whatever is decided here.

## Questions for the owner

1. Which surface should "loft these two faces" mean where kinds differ: 1, 2 or 3? (Recommended: 2.)
2. If 2, may `spline(line, arc)` be the spelling for the sheet between them? (Recommended: yes.)
