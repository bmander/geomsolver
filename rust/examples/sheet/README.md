# Bent sheet

A part cut flat and bent is drawn as the drawing gives it: one flat outline with a line across it for
each bend. `std.sheet.Bend` is given the blank, a line and the two edges the line runs between, and
its `body` is the blank with that bend in it, which the next bend is given, those nearest what stays
first. With `bent: 0` the same
drawing is the flat pattern, and `solventc --flat` writes it. Issue #1552; the
[primer](../../../docs/solvent-primer.md) says how each argument reads. Every volume is a closed form
the file's comments give, held by `gcs-core/tests/bent_sheet.rs`.

| File | What it shows |
|---|---|
| `bracket.sv` | **Finished sizes, and the length to cut solved.** 60 over two flanges 25 high, a hole, and the bends' lines marked on the flat part. |
| `hook.sv` | **Bends on bends.** Three, the last curled back under the first, each line carried from the pattern onto the flange before it. |
| `step_and_hem.sv` | **One bend on what another bends**: up and then down, and an edge hemmed back 180°. |
| `tongue.sv` | **Reliefs, and a bend whose ends slant.** A tongue out of a wider plate, and one that tapers. |
| `bead.sv` | **A rib pressed into flat sheet**, up and down. Its volume is held by `gcs-core/tests/pressed_sheet.rs`. |
| `gusset.sv` | **A rib pressed across the inside of a bend**, held there too. |
| `chassis.sv` | **Several bends in one outline, and its mirror image.** A side flange, an ear, a tab in a window. |
| `wall_plate.sv` | **A whole part from its flat pattern.** Seven bends, five up and two down, with reliefs, rounds, holes and a keyhole. |
