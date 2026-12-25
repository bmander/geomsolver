# Bent sheet

A part cut flat and bent is drawn as the drawing gives it: one flat outline with a line across it for
each bend. `std.sheet.Bend` is given the blank, a line and the two edges the line runs between, and
its `body` is the blank with that bend in it, which the next bend is given. With `bent: 0` the same
drawing is the flat pattern, and `solventc --flat` writes it. Issue #1552; the
[primer](../../../docs/solvent-primer.md) says how each argument reads. Every volume is a closed form
the file's comments give, held by `gcs-core/tests/bent_sheet.rs`.

| File | What it shows |
|---|---|
| `bracket.sv` | **Finished sizes, and the length to cut solved.** 60 over two flanges 25 high, a hole, and the bends' lines marked on the flat part. |
| `step_and_hem.sv` | **One bend on what another bends**, the outer first: up and then down, and an edge hemmed back 180°. |
| `tongue.sv` | **Reliefs, and a bend whose ends slant.** A tongue out of a wider plate, and one that tapers. |
| `chassis.sv` | **Several bends in one outline, and its mirror image.** A side flange, an ear, a tab in a window. |
