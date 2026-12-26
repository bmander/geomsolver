# Solvent Drawing (.svd)

Solvent models (`.sv`) specify geometry, constraints, solver hints, and geometric assertions.
Solvent Drawing files (`.svd`) describe presentations of solved models. Drawing edits cannot
change a model's solution. A component remains a scope containing statements; it has no
designated body or implicit geometric output.

```
model part from "components/piston.sv"
use "technical.svd"

sheet piston {
  size A4
  scale 2
  view front(part.pis.body) from front at (60mm, 150mm)
  view right(part.pis.body) from right at (140mm, 150mm)
  view top(part.pis.body) from top at (60mm, 65mm)
  dimensions in front
  label "Piston" at (20mm, 280mm)
}
```

The imported `technical.svd` can contain reusable styles:

```
style .hidden { dash: 4 3; color: #888888 }
style .section { width: 2 }
style .dimension { color: #000000 }
```

Run `build/solventc rust/examples/vtwin/piston.svd --output piston.svg`. A drawing with several
sheets requires `--sheet NAME`. SVG width and height are physical paper dimensions. The
browser's **File → Open drawing folder…** loads a local folder containing the drawing and
its model files, with subdirectories preserved. Directory projects have an expandable file pane
above the program editor, with its own scrolling and a draggable lower edge to resize it.
The pane lists both `.svd` and `.sv` files. Selecting a drawing shows its paper preview in the main workspace,
with sheet selection and SVG export; selecting a model shows the normal editable geometry view.
The source panel edits the selected file. Edits stay with each file when switching, and drawings
render from the updated model sources. **File → Save** downloads the selected source file.
In the drawing preview, scroll to zoom around the pointer and drag to pan. The **−**, **+**,
and **Fit sheet** buttons also control the view. With the preview focused, arrow keys pan,
**+ / −** zoom, and **0** fits the sheet. Each drawing sheet remembers its view while switching
files or rendering edits; exports retain the authored paper size and layout.

**File → Open examples…** lists file and directory entry points. V-twin is one directory example:
`rust/examples/vtwin/` contains `assembly.svd`, the six part drawings, their `.sv` models, and
shared definitions in `components/`. File examples open their named source, with dependencies
available in the file picker. The entry points live in `web/src/app/example-catalog.ts`.
Choosing an example updates `?example=NAME`; choosing a file adds `&file=PATH`, so refreshing or
sharing the URL reopens it. Browser Back and Forward follow example selections. A part's own slug,
such as `?example=vtwin_piston`, opens that part inside the V-twin directory. Explicit file URLs such as
`?example=rect_fillets.sv` open the editable model directly.
Example sources are included in the static web build;
the local demo server supplies fresh files when available. Parameterized URLs such as
`?example=rect_fillets:80:40:5` use the same drawing with the generated model parameters.

## Files and dependencies

`model ALIAS from "PATH"` imports the root model in a `.sv` file. The model's own `use`
statements resolve through the module system as they do anywhere. Model aliases are local to the drawing, and a
drawing can import multiple models. Repeated imports of the same canonical file share one
solved snapshot. Unsolved or invalid models produce a drawing diagnostic.

`model ALIAS from "PATH" at t = 90deg` shows a model that declares a parameter (`param t: Angle
over (0deg, 360deg)`) at an instant of it: the model is solved where it is drawn, followed along
`t`, and stood at 90° on the branch its march carries. The value is read in the model's own units
(`12mm` for a length, a bare number for a scalar) and written `t=90deg` it is one word. The same
file at two instants is two snapshots, so one sheet can show a mechanism in several positions:

```
model home from "four_bar.sv"
model quarter from "four_bar.sv" at t = 90deg
```

`model m from "mount.sv" with g_wf = 2in, g_er = -6` (#940) draws the file with those of its
top-level values given other values, as `solventc --set` gives them: each the text of a Solvent
expression, read where the model binds it, a bare number in the unit of the value it replaces
(`-6` over `g_er := 1"` is `-6"`), as far as the next `,`, `;` or statement. A value with an inch
mark is written quoted (`with g = "1' 6\""`), since `"` opens a string here. The same file with
other values is another snapshot, so one sheet can draw a part in two sizes. A name the model
does not bind at its top level is refused on the import.

`solventc mount.svd --set g_wf=2in` gives every model the drawing imports that binds `g_wf` the
value for the run, but where the import's own `with` gives that name one (the drawing's word for
that one model is the narrower); a name no imported model binds is refused. The report says what
each model was drawn with, `m: set g_wf := 2in (the document writes 1.5in)`.

An instant past where the march stopped (a singular instant: `400 is not reached`), a parameter
the model does not declare, or a value of another dimension is an error on the import. The
instant is presentation: it is never written into the model. The browser's timeline shows the
model being edited at an instant the same way, as view state.

`use "PATH"` imports styles, recursively. Such an import may contain other style imports but
cannot contain models or sheets. Imports resolve relative to their importing file. Cycles,
excessive nesting, missing files, and invalid source produce errors. Imported rules precede
the importing file's rules, in import order; sheet rules follow document rules.

The core performs no file I/O. `drawing::compile` takes a host loader returning a canonical
source identity and text. `drawing::render` instead takes already-solved models and source
maps, so an interactive caller can render several drawings without solving again. The native
and WebAssembly ABI accept a bundle of source texts and use the same compiler and SVG writer.

## Sheets and coordinates

`sheet NAME { ... }` declares a sheet. Names must be unique within the document.

* `size A4`, `size A3`, `size Letter`, or `size (WIDTH, HEIGHT)` specifies paper dimensions.
  Default: A4 portrait. Swap width and height for landscape.
* `scale NUMBER` specifies paper length / model length. Default: 1; each view may override it.
* Page lengths accept `mm`, `cm`, and `in`; bare page lengths mean millimetres.
* Page coordinates start at the upper left; x grows right and y grows down.
* `at (X, Y)` places the projected coordinate origin. It does not automatically center or fit
  the geometry. This makes aligned projections predictable.
* `at ANCHOR (X, Y)` (#940) places a point of the box round what the view draws instead —
  `topleft`, `top`, `topright`, `left`, `center`, `right`, `bottomleft`, `bottom` or
  `bottomright` — so a design change that moves the geometry against its origin (a tilt) does not
  slide one view into another. The box is the geometry's, not its annotations'.
* `scale fit (W, H)` (#940), in place of a number, is the largest scale at which what the view
  draws fits a W by H box on the paper, so a view stays on its sheet whatever the model's size.
* **A view that does not lie within its sheet is a warning**, D002 (#1373), at the view: which it
  is, how far past which edges it reaches, and the two rules above, which mend it. The sheet is
  drawn as written and the exit code is 0. What is held to the paper is the geometry the view
  shows, a `section` as cut and a `sketch` by its strokes; what a style hides with `display: none`
  is not, nor are stroke widths, dimensions and labels. Up to the edge is within.
* `format decimal N` writes a length the drawing works out — an extent, a `measure` — to N
  places (`87.99`); `format fraction 1/8` to the nearest eighth, `87 7/8"` in an inch model and
  `7' 3 7/8"` in a foot one (the fraction is an inch's there, and a metric figure carries no
  mark); `format reading`, the default, to six figures (`87.9895`). It is the sheet's, for every
  view on it. A dimension the model states is drawn as it is written (#940).
* A model's units are converted to paper millimetres; a model with no `unit` line is in
  millimetres.
* Stroke widths, dash lengths, and lettering use CSS pixels (96 per inch), independently of
  model scale. Sizes and scales must be finite and positive.

A model plane supplies geometric orientation and origin only; it has no place on paper. Page
position and scale come exclusively from the `.svd` file.

## Views and sections

```
view front(m.body) from front at (60mm, 150mm) scale 2
view iso(m.body) from isometric at (150mm, 150mm)
view auxiliary(m.body) from m.datum at (150mm, 220mm)
section cutaway(m.body) from front cut m.midplane at (60mm, 240mm)
sketch construction(m.linkage) at (60mm, 100mm)
sketch top(m) from m.std.top at (80mm, 90mm)
```

A sheet's and a view's names are the drawing's own, so any word may be one, those Solvent keeps for
itself among them: `view ring(m.body)`, `sheet section`, `dimensions in face` (#316). A model's
alias opens the paths into it, and is a name as a document's are: `model ring from …` is refused.

A solid view names an explicit solid, including an intermediate or cutter when desired.
It does not turn a component into a body. **A view of a scope holding objects** — the model by its
alias (`view side(m) from right`), a component's instance (`view bent(m.bent_c) from right`), a
member — projects every object under it in one picture (#940): an assembly's elevation, each part
dashed where another stands between it and the eye, a line two parts share drawn once. Each part
keeps its own classes and `data-path`, so a style for one part still finds it, and the parts stay
separate objects in `--step-assembly`. Its `dimensions` are the assembly's overall width and
height. A scope holding no object is refused.
**A view or a section of several**, each a solid or a scope, is one picture of them too, and of
nothing it does not name (#315): `section ga(m.axle.body, m.carrier.body, m.stator) from right cut
m.std.side at (210mm, 160mm)` is an assembly's general arrangement cut through its axis. All are of
one model. `from` accepts `front`, `back`, `right`, `left`,
`top`, `bottom`, `isometric`, or a model plane path; omitted, it means `front`. Projection uses Solvent's
world axes: the front plane has horizontal X and vertical Z. A section additionally names
a cutting plane and must be viewed parallel to it. Views retain source face paths, distinguish
hidden edges, and suppress tessellation seams.

**A section's cut faces are hatched** where a style says how (#315): `hatch: ANGLE PITCH`, the
lines' angle in degrees from the page's horizontal, counter-clockwise, and how far apart they stand
on the paper. `style .section { hatch: 45 2mm }` hatches every part cut, and a part's own rule its
own, so parts that touch read apart; an empty `hatch:` leaves one plain, as a draughtsman leaves a
shaft or a bolt:

```
style .section { hatch: 45 2mm }
style m.rotor { hatch: -45 1.5mm }
style m.axle { hatch: }
```

The lines are drawn in the part's colour at half its outline's weight, and are the page's: parts
hatched alike run on into each other. A face lying in the plane, which nothing cuts, is not hatched.

`isometric` is a drawing camera, with horizontal axis `(1, -1, 0)` and vertical axis
`(1, 1, 2)`, both normalized. It needs no model point, ground constraint, or plane. Keep
model planes for geometric relationships; choose presentation-only orientations in the drawing.

A `sketch` presents the model's existing 2D coordinates. Its target can be a model alias, a
component/member scope, or an individual entity. It draws one plane: `from` names a model plane
path, and omitted it means the model's `std.front`. Only the target's geometry drawn in that
plane is shown, in that plane's own coordinates, so each view of a multiview model is its own
`sketch` placed where the sheet wants it (`bracket.svd`). Geometry drawn in another plane that
lies in that one, facing the same way — a part drawn in a frame of its own, turned in the view, as
each moving part of the V-twin is — is shown too, where it stands. It has no arbitrary 3D viewing
direction.
Points and plane glyphs are hidden by default; styles can show them. A bare `.sv` still gets an
automatic editor preview without an authored drawing. The model canvas calls out every
dimensioned constraint, as an editor does (Options ▸ dimensions turns them off; editing one
then shows that dimension alone). That is the editor's, not the paper's: a `.sv` puts no
annotation on a sheet, and authored annotations are the drawing's `dimension`, `measure`, and
`dimensions` requests.

## Dimensions and annotations

```
dimensions in front
dimension m.width in construction at (0, 12)
measure distance(m.a, m.b) in front offset 6mm
label "Section A–A" at (20mm, 270mm)
```

`dimensions m.frame, m.post in VIEW` (#940) narrows a sketch's to the dimensions whose geometry
is all under one of the paths (a component's instance, a member, an entity), or that carry one
of the classes named (`.structural`), so a model with `coords` rows in every component can still
have one part's dimensions called out; a bare `dimensions in VIEW` beside it asks for all of
them again. A solid view's dimensions are its extents and take no such list.

`dimensions in VIEW` selects automatic annotations: overall projected extents and surviving
round-feature diameters for a solid, or constraint dimensions for a sketch. An extent reaches a
round outline's own edge, not the corners its tessellation happens to put nearest it. Solid measurements
refer to the target solid, including when its view is a section. Annotation layout reuses the
core callout engine. Individual constraints are hidden until selected; `dimension m.width`
selects the first of the model's top-level dimensions whose number is written `width` — `a
distance(width) b` over `param width := 60mm` (or `width := 60mm`). Requested dimensions
currently belong in sketch views, where their original dimension frame is meaningful. Their
optional `at (t, r)` uses that frame: model units for linear offsets, degrees for angular offsets.

`measure distance(A, B) in VIEW` reads two named points without adding a constraint, assertion,
or variable to the model. Entity fields and indexed members work, e.g. `m.bar.p1` and
`m.peg[2].p`. The value is the physical distance in model units. `offset` is a paper distance
from the measured line, default 6mm. A foreshortened or collapsed projection is refused rather
than labeled as a true-length dimension. Measurements must reference the view's model.

Missing names are errors, including references to deleted dimensions. Source line numbers,
statement offsets, and internal entity indices are never drawing references. A model's
constraint value remains in `.sv`; its displayed annotation and placement live in `.svd`.

## Styling

```
style .hidden { dash: 4 3; color: #888888 }
style .point { display: inline }
style m.linkage.axis { color: #999999; width: 0.5 }
style m.linkage { display: none }
```

A rule in a sheet may style one of its views alone: `style m.rod2 in end { color: #888888; dash:
6 3 }` ghosts rod 2 in the end view and leaves it drawn plainly in every other, as `dimensions in
VIEW` asks for one view's dimensions. The view must be one of the sheet's, and a rule outside a
sheet styles every view. A part makes everything it is (`docs/parts-plan.md` §5), so this is how
a drawing shows one of its views and not another.

Class selectors refer to renderer-provided roles, such as `.visible`, `.hidden`, `.section`,
`.dimension`, `.reference`, `.point`, `.closure`, and `.construction`. Geometry selectors name an entity or a
component/member scope. Explicit geometry selectors must resolve; a misspelling is an error.
Later rules override properties they state. Geometry-specific rules override implicit roles.

**A set a point is put on** (`k in S`, `l tangent S`) is drawn on a sketch as an ordinary visible
curve, where the point is drawn in the plane the sketch shows. A sketch of a scope draws the sets in
that scope; one of a set, `sketch v(m.S)`, draws it alone; and a set written where it is used comes
with its point. Its style is `.visible`'s and that of its name, which is every piece of it and its
`boundary(…)` too:

```
style m.S { display: none }
style m.rig.ball { color: #888888; dash: 6 3 }
```

A set that is a surface is on no sheet, and a style naming one is refused, saying so. These are a
sheet's inks: the workspace draws sets in its own.

Properties are `color` (#RGB, #RRGGBB, or #RRGGBBAA), `width`, `dash`, `hatch` (a section's cut
face, above), and `display` (`none`, `inline`, or `geometry`), and a part's `fill` (below). A semicolon separates
properties; an empty `dash:` means a solid stroke. Comments start with `//`; strings support
escaped quotes, backslashes, and `\n`.
Unknown statements, properties, invalid values, and duplicate model/sheet/view names are errors.

### A part's colour

```
style m.handle { fill: #e8a33d }
style m.valve.body { fill: #b5a642 }
```

`fill` (#RGB or #RRGGBB) is the colour of a **part**: the browser workspace shades it in that
colour and `solventc --step-assembly` writes it into the STEP file, so a CAD system opens the
assembly in the same colours. It is not a sheet's ink, so it is stated only in a rule outside
every sheet, on a model path — an object, a component or instance scope holding objects, or a
solid an object is made of — never on a class. Every placement of a part takes the colour: a rule
naming one instance of a component colours each instance of the same part, as instances of one
part are one colour in a CAD assembly. Later rules override earlier ones, imported rules
included. A `fill` naming no object is an error.

The workspace reads the colours of the drawing beside the model with the same stem
(`radiatorbot.svd` beside `radiatorbot.sv`), and only its colours: its sheets stay on paper.
`solventc` reads the same file, or the one `--drawing PATH` names. A part no rule colours keeps
its palette colour, chosen from what the part is and not from its numbers, so it stays the same
after an edit and a reload. `solventc --step`, which writes one part, writes the colour a rule gives it
and otherwise none. `rust/examples/plates/` is a case.

Construction geometry is hidden by default on sheets and remains visible in the model editor.
The role comes from the modifier `construction` in `.sv`; a drawing chooses its appearance without
changing its purpose. A centreline is a line the drawing names and dashes (`.centerline` was retired
with the modifier `centerline`, [0.354]):

```
style .construction { display: inline; color: #8a8a8a }
style m.ax { display: inline; dash: 12 3 2 3; width: 0.75 }
```

Private member names cannot be used as drawing paths, including style selectors. A sketch of the
whole model or a public component can still show its private geometry through this role selector.
Privacy alone does not control display.

## What stays in the model

`.sv` rejects `view`, `section`, `dimensions`, `style`, `class` clauses, and callout placements:
output requests and styling are the drawing's. A model keeps the planes its geometry needs, and
they carry no place on paper; spacing on the page is a drawing position. The V-twin's six part
drawings (`rust/examples/vtwin/*.svd`) show the separation.

Model serialization and editor reconciliation omit styles, classes, and callout placements,
while preserving the semantic geometry role `construction`.
No parser reads a model's presentation: `style`, `view`, `section` and `dimensions` are refused
where they stand and leave nothing in the tree, and `drawing::render` and `drawing::preview` ask
the sketch for pictures (`Sketch::derived`, `Sketch::set_sheet`). Low-level rendering APIs
keep their presentation structures as adapters, independently of the model language.
