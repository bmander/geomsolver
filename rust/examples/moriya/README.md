# Moriya, a Stirling engine powered fan

A ten-inch fan turned by a hot-air engine, after James R. Senft's *Moriya* in *Steam and Stirling
Engines You Can Build* (ed. W. C. Fitt, Village Press, 1980), pp. 22–29. A flame under the hot end
heats the air shut in the displacer's cylinder and the fins at the other end cool it. The displacer,
a loose hollow piston, moves the air between them; a passage through the base takes the pressure to
the power piston beside it, whose crank stands a quarter turn behind on the one shaft.

`moriya.sv` is the assembly, `moriya.svd` the drawing (five sheets), `parts/` the parts:

| module | parts | made of |
|---|---|---|
| `parts/dims.sv` | the dimension table: every number, and where each comes from | |
| `parts/cylinder.sv` | top cover, gland, cold end, base, plug, hot end, gaskets, studs | aluminium; the gland bronze, the hot end steel |
| `parts/displacer.sv` | displacer (tube, end, cap, rod), its connecting rod and pin | aluminium, a steel rod |
| `parts/crank.sv` | crankshaft, power crank and pin, bearing stands, mounts, bearings, spacers | steel; the stands and mounts aluminium |
| `parts/power.sv` | power cylinder, piston, yoke, connecting rod | bronze, steel, aluminium |
| `parts/fan.sv` | blades, web, hub, nut; the guard | aluminium; the guard steel |
| `parts/legs.sv` | the front and rear leg stands | ½ × ½ × ⅛ steel angle |
| `parts/shapes.sv` | discs, tubes, slabs and holes the parts are made with | |

Each part file ends with a `preview { … }`: opened on its own, it draws a part of it.

The crank's angle is a parameter, `param t: Angle over (0deg, 360deg)`: two relations read it, one a
crank, and every other holds at every `t`. The timeline turns the engine, and
`solventc moriya.sv --interference --over t` checks every pair of its 53 solids round the
turn, which takes several minutes.

## The numbers

Every number not lettered in `parts/dims.sv` is a figure on the drawings or in the text. `[S]` marks
what is scaled off the general arrangement because no figure gives it (nut sizes, the hub inside the
displacer's end, the blades' corner radius, the cross pins' length); `[C]` marks what the drawings
leave to the builder (bought parts, the mount's chamfer, how much of a tab the twist is put into).

Senft's figures check each other, and the assembly claims that they do:

- the displacer has the same 1/16" left at both ends of its stroke;
- the piston's nut comes down level with the base at the bottom of its stroke and does not enter it;
- the guard's bushing and its lower bar reach the same plane, ⅜" ahead of the front stand and ⅛"
  ahead of the base, and its two bars fall on the stand's bolt and the middle of the base's edge;
- with the hub flush with the shaft's end, the fan's web is midway between the guard's two rings;
- the shaft's rear end is flush with the back of the power crank.

One set does not close. The legs are given a radius (7⅜"), a slope (60°), a height (6⅝"), a straight
top (1¼"), a straight foot (1⅞") and a spread (5⅞"), more than settle them; "many of the dimensions
… are redundant", Senft says. The first four are drawn, which puts the straight at 1.95" and the feet
5.80" across.

## What is not drawn

- **Threads** are cylinders at their nominal diameter, on the screw and in the hole alike.
- **Screws and rivets**: the holes are drawn and the 8-32 and 3-48 screws, the guard's bolt, the
  set screws and the rivets that go in them are not. Nor are the welds and the solder.
- **The bearings** are solid rings of a ¼ × ½ × 3⁄16 ball bearing's outside and bore.
- **Running fits**: the power piston and its cylinder are both ¾", the gland and its rod both ⅛".
- **The fan's twist** is a true twist of the sheet; the notches are cut square through the twisted
  tabs, where the maker cuts them flat and twists after.
- **The lamp** is a found jeweller's lamp in the article, and is not given.
- The hot end's 3/16" gasket was asbestos in 1980. Use a modern high-temperature gasket sheet.
