# Using geomsolver

How to drive the solver from outside the language: the `solventc` compiler, solid export, the
TypeScript binding and the web app. The language itself is in the
[primer](solvent-primer.md).

## Prebuilt `solventc`

Each release tag `v*` publishes `solventc` for x86-64 and arm64 Linux (static, musl: any
distribution), x86-64 and arm64 macOS, and x86-64 Windows, built by
[`.github/workflows/release.yml`](../.github/workflows/release.yml). Each archive holds the binary,
the licence, the README and the [primer](solvent-primer.md). To install one:

```sh
curl -fsSL https://raw.githubusercontent.com/bmander/geomsolver/main/scripts/install-solventc.sh | sh
SOLVENTC_VERSION=v0.1.0 SOLVENTC_DIR=/usr/local/bin sh install-solventc.sh   # a tag, a directory
solventc --version
```

The script checks the archive against the release's `SHA256SUMS`. Every archive is also at
`https://github.com/bmander/geomsolver/releases/latest/download/solventc-<target>.tar.gz`
(`.zip` for Windows). A released binary is the pure-Rust build: `--kernel occt` and OCCT's STEP
need `make solventc OCCT=1` from source.

To cut a release, push a tag: `git tag v0.1.0 && git push origin v0.1.0`.

## Building

You need Rust and Node, nothing else.

```sh
make            # build/libgcs.{so,dylib}: the native C ABI
make solventc   # build/solventc: the command-line compiler
make wasm       # web/src/wasm/gcs.wasm: the browser core (adds the wasm32 target if needed)
cd web && npm install
make test          # cargo and the web suite
make test-changed  # the tests a change can reach, and a smoke set (docs/testing.md)
make test-slow     # the slow tier as well
```

## `solventc`

```sh
build/solventc rust/examples/*.sv            # parse, elaborate, solve, diagnose, report
build/solventc --json rust/examples/gear.sv  # the same numbers, structured
build/solventc drawing.sv --where hinge      # the numbers under one name
build/solventc cover.sv --where gearbox      # a used STEP file's parts, by name and place
build/solventc drive.sv --where torque       # a value the document names, in its unit
build/solventc --set checks=1 bot.sv         # a top-level value, for this run only
build/solventc --components drawing.sv       # each component against the boundary contract
build/solventc --lint drawing.sv             # also its style, its unused components, its imports
build/solventc --no-check bot.sv             # its claims about solids left unjudged: no solid built
build/solventc --help                        # every option
```

The exit codes are `0` (elaborated and solved), `1` (did not parse or elaborate, or an output
was refused or left a solid out: a `--png` missing a solid is still written, each missing solid
named against it), `2` (did not solve, unless `--allow-unsolved`, whatever its solids do) and
`64` (the command line was wrong: an unknown option, an option missing its value, no document),
so you can check a document in CI.

`--set NAME=VALUE` (repeatable) reads VALUE where the document's top-level `NAME := …` writes
its own, for that run only: a switch flipped (`--set checks=1`, `--set shaped=0`) without a copy
of the file beside it. VALUE is an expression in the document's units (`--set travel=3mm`), the
report keeps the file's name and says each value given first (`set checks := 1 (the document
writes 0)`; `set` in `--json`), and it works with every output. A name inside a component, in a
`use`d module, or that is no value is refused with exit 64. A bare number is read in the unit of
the value it replaces (#940): `--set g_er=-6` over `g_er := 1"` is `-6"`, a length still, and over
a length worked out from others it is in the document's unit. Given a drawing, `--set` goes to every
model the drawing imports that binds the name, but where the drawing's own `with` gives that model
one ([Solvent drawings](solvent-drawing.md)).

A wrong command line says what was wrong and the synopsis, and points at `--help`; `--help` has
every option, examples and where the primer is. A diagnostic carries its span, for example
`gear.sv:31:14: error[E040]: …`. A solid that cannot be built from where a failed solve stopped is
said after the diagnosis, under `not built: the drawing did not solve`, as a note and not an error
of the document. The wording of the report is the core's, so the CLI and the app describe a
drawing the same way.

`--lint` adds warnings about how a document is written. `W201`–`W206` are the drift lint's: a pun (`teeth: teeth`) in a call, a
component call standing as a statement, a component that only states relations, a path reaching
through one instance into another, an `Int` read only by `when`, and a `group` handed on unread
([the contract](contract/language.md)). `W207` names a definition, or
something drawn at the document's root, that leaves which root it takes to its seeds. `W208` names a
solid said to be a part and used only as a tool, which no export writes: a cutter made `of` a
material, or one of several copies that cuts where another is a part. They are advisory and never change the exit code.

`--lint` also reads what the document's own drawing does not reach. Each file it imports from beside
it (not the library) is linted as a document of its own, and what is found there is said at the
`use`, with the file, line and column in front: `whole.sv:3:1: warning[W204]: kit.unit:12:16: …`.
And a component nothing draws is drawn once for the check, where a call may leave its inputs out, so
a file of parts is checked by its own `--lint` and not first by the assembly: a name it reads that
does not exist is the same error, and exit code 1, as where it is used. One that does not solve
alone is `W209`. A component that needs what only a call can give (a point, a count, a group) is
named in a note, `N082`, as not checked; give it one in the file's `preview { … }` and it is. It
takes as long as drawing those components does.

`--no-check` leaves the claims about solids (`clear`, `fits`, `inside`, a curve on a face) unjudged,
so a run builds no solid for one: the quick look at a layout whose full check builds every part.
Where their verdicts would be, the report says how many it left (`3 claims about solids not judged:
no solid was built to judge them, …`; `solidClaimsUnjudged` in `--json`), a curve stated on a face
on a line of its own: only an output that would carry it judges it. A claim over a set of faces
(`claim every b in part.faces: radius(b) >= 3mm`) is judged still where elaborating the document has
read the faces already, for then it builds nothing more; where it would build the solid, as for a
document taken compiled (`--compiled`, `--cache-dir`), it is left and counted on a line of its own
(`faceClaimsUnjudged` in `--json`, beside the `faceClaims` that were judged). `--no-diagnose`, which
solves and skips the diagnosis, leaves the claims about solids and the curves too and says so,
judges every claim over a set of faces, and leaves the claims over the geometry (`claim vertical
rail`), which the diagnosis judges (`2 claims over the geometry not judged: no diagnosis was made,
…`; `geometryClaimsUnjudged` in `--json`). A `--png` (or `--gltf`, or a faceted
`--stl`) builds what it draws, and says against its file each solid drawn from its material field or
its facets rather than its exact build, with the refusal an export would give (`` `keeper` is drawn
from its material field, not built: … ``): the file is written and the exit unchanged, but a quick
look is not a build. The claims over values and over the geometry build nothing and are judged still
under `--no-check`. An export (`--stl`, `--step-assembly`) judges the claims too unless told
`--no-check` or `--no-diagnose`, so a script that only writes files can say it.

### Models and drawings

A `.sv` file is a model: geometry, constraints, hints and claims. A `.svd` file imports models and
lays out sheets, views, dimensions and styles ([Solvent drawings](solvent-drawing.md)).

```sh
build/solventc rust/examples/vtwin/components/piston.sv
build/solventc rust/examples/vtwin/piston.svd --output piston.svg
build/solventc drawing.svd --sheet assembly --output assembly.svg
build/solventc drawing.svd --sheet assembly --png assembly.png --size 2000
```

A drawing's `--png` is that sheet on white, its longer side `--size` pixels (default 1200), so a
sheet can be looked at with no browser. It is lettered in a single-stroke hand of `solventc`'s own;
the SVG names the font.

`File ▸ Export SVG` in the sketcher writes the same file through the same function
(`gcs_core::svg`). `File ▸ Open drawing folder…` opens drawings together with the models they
depend on. A model opened on its own gets an automatic preview: each V-twin part's component file
has a `preview { … }` block that sets it up on the standard datums, and a `use` of that file leaves
the preview out.

## Solids and export

Each of these models has its editable parameters near the top and a companion `.svd` with three
views. Open them from `File ▸ Open examples…`, or render a sheet with
`build/solventc rust/examples/solid_flange.svd --output flange.svg`.

| Example | Shows |
| --- | --- |
| [Mounting flange](../rust/examples/solid_flange.sv) | a revolved stepped section, a bolt pattern of through cuts |
| [V-belt pulley](../rust/examples/solid_pulley.sv) | a full revolution, a revolved groove cut away |
| [Hollow duct elbow](../rust/examples/solid_elbow.sv) | a hollow section carried round a constrained arc |
| [Hollow reducer](../rust/examples/solid_loft.sv) | a hollow section run along a line, its size read from the station |
| [Pocketed tray](../rust/examples/solid_tray.sv) | named contours, a blind pocket, nested bodies, repeated bosses |
| [Indexed pattern](../rust/examples/solid_indexed_pattern.sv) | one cutter placed at the poses of a frame's turn |
| [Generating sweep](../rust/examples/solid_generating_sweep.sv) | material removed over a continuous motion |

```sh
build/solventc rust/examples/solid_flange.sv --solid flange --stl flange.stl
build/solventc rust/examples/solid_flange.sv --solid flange --step flange.step --stl flange.stl
build/solventc part.sv --step part.step --tolerance 0.01mm   # within a stated fabrication bar (swept cuts are held to 0.01mm unasked)
build/solventc part.sv --gltf part.glb                       # every face a named node
build/solventc bot.sv --step-assembly bot.step               # every part, as one STEP assembly
build/solventc kit.sv --flat out                             # each flat part's outline, as DXF
```

`--build` builds every body and writes no file: a check builds none, so a body its own statements
leave no material passes it, and is met first by the export that refuses it. The check says that it
built none, in a note (`notes` in `--json`). Each empty one is said with the statement that emptied
it (`` `body` (part.sv:16:1) is empty: `q common body` leaves no material ``), a cutter's too,
which would have cut nothing, a set `{ p | … }` whose bounds have no point in common, which a file
or a picture of the body says as well, and so is each that does not build. The exit is 1 where
there is one; `build` in `--json`.

`--parts` (#940) prints a cut list: each part — the objects of one binding one part, the copies of
one solid that a motion carries (`one.body at(under: lift) 7deg * i`) one part, and objects
called alike in their components with one box and one volume one part too — how many there are,
the box it is cut from (its length, width and thickness in the document's unit, square to its own
faces however it stands, so a rafter pitched at 25° is its board's length) and the objects that
are it; `cutList` in `--json`:

```
  cut list: 2 parts, 3 objects (length × width × thickness, in)
    2 × body: 96 × 3.5 × 1.5 — one.body, two.body
    1 × rafter.body: 72 × 3.5 × 1.5 — rafter.body
```

A line, arc, circle or spline the document states to lie on a face of a solid (`score in body.far`)
goes with the solid: in `--step` and `--step-assembly` a named curve of the part beside its B-rep, in
`--gltf` a line under the solid's node, `extras.mark` its name, and in `--flat` a layer of its part's
file. One not on its face refuses the file,
under `--no-check` too. A mark on a stock the part was cut from is not written, and the run says so.

`--step-assembly` writes every object of the document as one STEP file with a product structure,
for a CAD system to open as an assembly. Each object is a part. A sub-assembly is made for each
step of the objects' names, so `wheel.hub` is `hub` inside `wheel`. Objects of one binding (closed
instances of one definition with the same arguments, or the copies of a `ring`) are one part,
built once and placed where each instance stands, and so are the copies of one solid that a motion
carries (`one.body at(under: lift) 7deg * i`). A part a closed instance makes is written in
its instance's frame. A mirrored instance is a part of its own. `--solid NAME` after it narrows
the file to the objects under that name. The core's kernel writes it; `--kernel occt` writes one
solid at a time.

`solventc --diff OLD.step NEW.step` (#1056) says what differs between two STEP files, each a part or
an assembly, from this program or another: whether a rewrite of a model still makes the same thing.

```
bodies: 41 the same, 1 moved, 1 reshaped, 1 missing (mm)
  moved left.wheel: by (0, 12, 0), turned 5°
  reshaped deck: volume 81200 mm³, was 81350
  missing right.bracket: at (30, -14, 6), volume 912 mm³
```

* Two bodies are the same where they are one set of points to a micron, however their faces are
  split and whichever part of the file they are written as.
* Bodies are paired by name, then by place. One where it stood under another name is `renamed`;
  one of the same name and shape elsewhere is `moved`, by how far its centre of mass went and the
  least angle that turns it so; one of the same name and another shape, a reflection included, is
  `reshaped`; the rest are `missing` from the new file or `extra` in it. An assembly's body is
  named by the uses it is within (`left.wheel`).
* What a file holds beside its solids (loose surfaces, annotation) is not compared, and is listed.
  A file with a solid the reader does not read is refused, naming it.
* It exits `0` where nothing differs, `1` where something does and `2` where a file could not be
  read, as `diff` does. `--json` gives the same as JSON.

`--flat DIR` (#1393) writes each part cut from sheet as its exact flat outline, for a laser, a
waterjet or a router: one DXF file a part in `DIR`, which is made if it is not there.

```
  flat parts in out: 2 files, 3 objects (length × width × thickness, mm)
    2 × body: 60 × 40 × 3 — body.dxf — one.body, two.body; turned over: two.body
    1 × washer: 30 × 30 × 2 — washer.dxf — washer
```

* **Which parts.** A flat part is two parallel plane faces with every other face square to them.
  Where more than one pair will do (a plain board has three), it lies on the pair nearest
  together. A board drilled only in its edge is flat only the way the drill goes, so it is
  written on edge, and its line says `thicker than it is wide`. Any other part (pocketed,
  chamfered, drafted, bent, drilled both ways) is named with the reason, the flat ones are
  written still, and the exit is 1. `--solid NAME` after it narrows it to the objects under that
  name.
* **How many, and called what.** Parts are named and counted as `--parts` has them: one file a
  definition, the quantity printed. `--parts` counts as one the parts called alike with one box
  and one volume; where two such have different outlines (a hole moved along), each outline is a
  file of its own. A mirrored pair is one file, the outline turned over for the objects listed.
* **The file.** ASCII DXF of AutoCAD 2000, in the document's unit, `$INSUNITS` set to it. Outer
  contours are on layer `OUTER` (colour 7) and holes on `INNER` (colour 1), so inner cuts can go
  first. The outline is seen from the part's own top (else its front, else its right), turned so
  that its length runs along x with its corner at the origin. It is the part's true size: kerf and
  nesting are the cutting software's.
* **Marks.** A curve the document states on the part's face (`score in body.far`) is in the file:
  on layer `MARKS` (colour 5) where it lies on the face in view, and on `MARKS_FAR` (colour 3) where
  it lies on the face turned away, drawn where it is seen through the part, so mirror that layer to
  mark the sheet from behind. A file has either layer only where something is on it. Parts of one
  shape with different marks are files of their own, and so is each of a mirrored pair that is
  marked: turned over, the mark would be on the other face. A curve marked on the edge the part is
  cut along is on no layer and is named; one that is off its face stops the run.
* **Lines and curves.** A contour of lines and arcs is one closed `LWPOLYLINE`, its arcs true arcs
  (bulges); a round hole is a `CIRCLE`. A spline or an ellipse is never broken into chords: a
  whole ellipse is an `ELLIPSE`, and a contour with a spline or part of an ellipse in it is a run
  of `LINE`, `ARC`, `ELLIPSE` and `SPLINE` entities that meet end to end. A curve with no closed
  form (a trace) is a spline within 1e-6 mm of it, as in the STEP file, and the report says so.
* **File names.** The part's name, with a copy's index after a dash (`post[1].body` is
  `post-1.body.dxf`). Parts that would share a file are each named for their first object, then
  numbered; names differing only in case count as shared. A file of the same name is written
  over, and nothing else in `DIR` is touched, so a renamed part's old file stays until it is deleted.

`flat` in `--json` lists the parts, each with its file and how many `marks` and `marksFar` it has,
the parts refused with why, and the marks `unwritten` with why.

### Compiled and solved modules

Each `solventc` invocation exits when its work is done. The files it reads and writes
are the only state shared between builds. For example, compile a part, solve its
drawing, then export that solution in a third process.

```sh
build/solventc compile pad.sv -o pad.svo
build/solventc solve pad.svo -o pad.svs
build/solventc build pad.svs --progress --step-assembly pad.step
```

- **Compile** writes the module definitions, the original text, the dependencies'
  identity and the editable elaboration. It stops before the document solve.
  A component definition alone is a template. To solve an instance, supply its inputs
  in the model or its preview.
- **Solve** starts with the compiled sketch. Only a settled solution produces a
  `.svs` file. It carries the compiled section, solved sketch, branch choices, solver
  report and any static exact parts the kernel can store. An unsupported part takes
  its ordinary export path. The solved file can be used without its sibling `.svo`.
- **Build** takes a source, compiled or solved model and accepts the usual checks
  and exports. When using an object as the input, the embedded source is the
  snapshot being built. Keep the imports available beside it or supply them with
  `--module`. A change to an import or a `--set` value invalidates the bound result.

For an assembly that says `use pads (Pad)`, supply the compiled library explicitly.
The same definitions can then be instantiated at different parameter values.

```sh
build/solventc compile pads.sv -o pads.svo
build/solventc build bot.sv --module pads=pads.svo --step-assembly bot.step
build/solventc build bot.sv --cache-dir .solvent-cache --progress --step-assembly bot.step
```

Each `--module NAME=PATH` takes precedence over the source for that import.
A solved library can also supply exact parts built by its preview. Only matching
recipes are reused. Imports of that module are linked afresh. To keep the main source authoritative,
`solventc bot.sv --compiled bot.svs` tries the trusted file and falls back to the
source if it is missing, damaged or stale. The legacy check command can write an
editable object with `--compile bot.svo` and continue on to the solve.

**Automatic reuse** is enabled for `build` and `--step-assembly` with the default kernel
plan. It uses the `solventc` directory under `XDG_CACHE_HOME` (or `LOCALAPPDATA` on
Windows), falling back to `~/.cache/solventc`. Choose a directory with `--cache-dir`
or bypass automatic reads and writes with `--clean`. An unavailable cache leaves
the normal source build available. Use only trusted object files and cache
directories. Delete the cache to reclaim space.

Repeat an export with `--progress` to see which parts were reused. An edit still
expands the assembly, reusing compiled module declarations, local constraint
matching, eligible isolated poses, fillet and chamfer geometry and exact static
parts by content. The parent
solves coupled constraints. The export always uses the current names and placements.

**Web examples** are precompiled during the Pages build. With the current WASM
module, run `npm run build` in `web/`, then `npm run precompile` for the library or
`npm run precompile -- swept_torus.sv` for one example. The generated index in
`dist/examples/compiled.json` lists compiled and solved models and display surfaces
by content. The page loads only what the selected example needs. If the solution
is missing, the page can solve the compiled sketch. Each example gets 180 seconds
by default (`SOLVENT_EXAMPLE_SECONDS`). Missing stages run in the browser.

### Multiple outputs

One run can write many outputs. Each `--stl`, `--step`, `--step-assembly`, `--flat`, `--gltf` and
`--png` is an output of its own, and every one of them reads the run's single build of a solid.
So a part that takes minutes to shape is shaped once however many files are made of it:

```sh
build/solventc bot.sv --stl wheel.stl --solid wheel --stl frame.stl --solid frame \
    --png cut.png --hide frame --png iso.png --view isometric
```

`--section PLANE` cuts a picture by a plane, the side its normal points to taken away and the cut
face hatched: a view's word through the origin (`front` takes away what is nearer a front view's
eye; `top`, `right`, …), a model plane by its path (`std.top`, `bracket.mid`), or `AXIS=LENGTH`,
the plane square to a world axis at that length (`y=-12.47mm`, `z=0`) with what is nearer the
picture's eye taken away, so the cut faces it. `-PLANE` keeps the other side, `PLANE@LENGTH` moves
it along its normal, and `PLANE±LENGTH` (or `+-`) keeps a slab that thick either side of it, often
easier to read than a half-space in a dense assembly — a shaft in the gear stack below it, a rod
in its blind hole:

```sh
build/solventc rust/examples/solid_flange.sv --png half.png --section front \
    --png plate.png --section top@2mm --view isometric
build/solventc bot.sv --png cut.png --view front --section "y=-12.47mm±5mm" --hide frame
```

In the app, View ▸ Section (`⇧X`) cuts the workspace by the standard plane the eye faces; its bar chooses
another plane, slides the cut along the plane's normal and flips the side kept.

`--zoom NAMES` fits a picture to the objects named, each a name and everything under it, and still
draws the rest, as much of each as comes into it: a gearbox close up in the frame round it, where
`--hide` leaves objects out.

`--solid`, `--view`, `--size`, `--hide`, `--zoom` and `--section` qualify the output before them: `--solid` the last
output, the rest the last `--png`. Given before every output, they apply to each output that is
not told its own. An `--stl` and a `--step` with no `--solid` between them are one solid's. An
option that takes one value is refused when it is given twice, and so are two outputs to one file.

STEP and STL are built by the core's own B-rep kernel. The same code runs in the browser, so native
and browser exports are identical byte for byte. Building with `make solventc OCCT=1` (set
`OCCT_ROOT` for a custom prefix) adds Open CASCADE as an oracle: `--kernel occt`, and
`--verify-step full` to read the written STEP back. An export is checked before it replaces
anything: a failed check leaves the old files in place. Export needs a solved model; a document
with no `unit` line is in millimetres.

A placed solid takes one pose of a motion, and a swept solid takes all of them over an interval:

```solvent
repeat teeth as i {
  indexed := tool at(under: indexing) i * 360deg / teeth
  indexed cut body
}

removal := solid({ p | p inside(under: generating, over t in (-30deg, 30deg)) tool })
removal cut body
```

The swept bodies that can be exported exactly are covered in
[generating sweeps](generating-sweeps.md). The spiral bevel pair
([`rust/examples/spiral_bevel/`](../rust/examples/spiral_bevel/), with its own README) is the
largest case.

## TypeScript binding

The binding in [`web/src/core/`](../web/src/core/) is a thin proxy over the WebAssembly core.

```ts
import { initCore } from './core/wasm.js';
import { Sketch } from './core/model.js';
import { solve } from './core/system.js';
import * as C from './core/constraints.js';

await initCore();                       // loads gcs.wasm once
const sk = new Sketch();
const p = sk.point(0, 0), q = sk.point(12, 0);
sk.add(new C.Distance(p, q, 10));
solve(sk);
```

## The web app

The sketcher is live at [bmander.github.io/geomsolver](https://bmander.github.io/geomsolver/),
built from `main` by [`.github/workflows/pages.yml`](../.github/workflows/pages.yml). To run it
locally:

```sh
make wasm && cd web && npm install && npm run build && npm run serve   # http://localhost:8123/
```

`…/example/<slug>` opens a case from the library (`/example/pythagoras`, `/example/truss:50`) by
redirecting to `?example=<slug>`. The dev server does this itself, and on GitHub Pages (or any host
that serves `404.html` for a missing path) `web/404.html` does it in the page.
`?github=<owner>/<repo>` opens a GitHub repository's Solvent files as the project, the way File ▸
Open GitHub project… does (which puts the same parameter on the address, so it can be copied as
a link): `…/tree/<ref>/<folder>` a folder in it, `…/blob/<ref>/<file>.sv` a file, selected —
[`?github=bmander/radiatorbot/blob/main/hardware/radiatorbot.sv`](https://bmander.github.io/geomsolver/?github=bmander/radiatorbot/blob/main/hardware/radiatorbot.sv).
A public repository needs no token; a private one is opened from the dialog, with one. The app is static
files with relative paths, so any static host can serve `web/` after `npm run build`, from a
subdirectory as well as from a domain root.
