// A wall plate for a small power supply, given as its flat pattern: seven bends, five up and two down.
// Two sides and two ears hold the supply, two feet stand it off the wall, and a tab bent up out of a
// window takes a hook through its keyhole.  Half of it is drawn, and its image.
//
// Beside each ear the plate is slit 8.5 deep, past where the ear's bend begins, so that nothing
// tears; the window is cut below the tab's bend for the same.
//
// Closed form: a bend of width `w` through `a` holds `a t² w (½ − k)` more than the sheet it is bent
// from, so the half holds `½π t² (½ − k) (90 + 30 + 30 + 14)` more bent than flat.
unit mm
use std
use std.solids
use std.solids (union)
use std.place (horizontal, vertical)
use std.sheet

steel := {t: 2mm, k: 0.4}
r := 2mm

// A corner of the pattern, `out` from the plate's middle line and `up` from its foot.
component Corner(o: point, out: Length, up: Length) gives (p: point) {
  in std.top {
    p := point hint((out, up))
    o distance(out, along: u) p
    o distance(up, along: v) p
  }
}

component Half(bent: Int = 1) {
  in std.top {
    o := point
    o coincident std.top.origin
    foot_a := Corner(o, out: 30mm, up: 0mm)
    foot_b := Corner(o, out: 30mm, up: -30mm)
    foot_c := Corner(o, out: 60mm, up: -30mm)
    foot_d := Corner(o, out: 60mm, up: 0mm)
    side_a := Corner(o, out: 80mm, up: 0mm)
    side_b := Corner(o, out: 80mm, up: 90mm)
    top_a := Corner(o, out: 60mm, up: 90mm)
    top_b := Corner(o, out: 60mm, up: 100mm)
    slit_a := Corner(o, out: 55mm, up: 100mm)
    slit_b := Corner(o, out: 55mm, up: 91.5mm)
    slit_c := Corner(o, out: 52mm, up: 91.5mm)
    ear_a := Corner(o, out: 52mm, up: 130mm)
    ear_b := Corner(o, out: 22mm, up: 130mm)
    slit_d := Corner(o, out: 22mm, up: 91.5mm)
    slit_e := Corner(o, out: 19mm, up: 91.5mm)
    slit_f := Corner(o, out: 19mm, up: 100mm)
    top_c := Corner(o, out: 0mm, up: 100mm)
    window_a := Corner(o, out: 0mm, up: 80mm)
    window_b := Corner(o, out: 18mm, up: 80mm)
    window_c := Corner(o, out: 18mm, up: 30mm)
    window_d := Corner(o, out: 14mm, up: 30mm)
    tab_a := Corner(o, out: 14mm, up: 74mm)
    tab_b := Corner(o, out: 0mm, up: 74mm)
    // the keyhole: 12 across, and a slot 6 wide up from it for the hook's neck
    neck := Corner(o, out: 0mm, up: 63mm)
    hook := Corner(o, out: 0mm, up: 52mm)
    key_a := point hint((0, 66))
    key_b := point hint((3, 63))
    key_c := point hint((3, 57.2))
    key_d := point hint((0, 46))
    key_a vertical o
    key_b horizontal neck.p
    key_d vertical o
    mid_a := point hint((53.5, 91.5))
    mid_b := point hint((20.5, 91.5))
    mid_c := point hint((16, 30))

    // up the outside of the half, and back down its middle
    outline := (low := line(o, foot_a.p)) -> (foot_in := line(foot_a.p, foot_b.p)) -> round(r: 5mm)
      (foot_end := line(foot_b.p, foot_c.p)) -> round(r: 5mm) (foot_out := line(foot_c.p, foot_d.p)) ->
      (side_low := line(foot_d.p, side_a.p)) -> round(r: 3mm) (side := line(side_a.p, side_b.p)) ->
      round(r: 3mm) (side_high := line(side_b.p, top_a.p)) -> (step_up := line(top_a.p, top_b.p)) ->
      (top_out := line(top_b.p, slit_a.p)) -> (slit_out := line(slit_a.p, slit_b.p)) -> tangent
      (slit_end := arc(center: mid_a, start: slit_b.p, end: slit_c.p, sense: cw)) ->
      (ear_out := line(slit_c.p, ear_a.p)) -> round(r: 6mm) (ear_end := line(ear_a.p, ear_b.p)) ->
      round(r: 6mm) (ear_in := line(ear_b.p, slit_d.p)) -> tangent
      (slit_foot := arc(center: mid_b, start: slit_d.p, end: slit_e.p, sense: cw)) ->
      (slit_in := line(slit_e.p, slit_f.p)) -> (top_in := line(slit_f.p, top_c.p)) ->
      (over_window := line(top_c.p, window_a.p)) -> (window_top := line(window_a.p, window_b.p)) ->
      round(r: 2mm) (window_side := line(window_b.p, window_c.p)) -> tangent
      (window_end := arc(center: mid_c, start: window_c.p, end: window_d.p, sense: cw)) ->
      (tab_side := line(window_d.p, tab_a.p)) -> round(r: 4mm) (tab_end := line(tab_a.p, tab_b.p)) ->
      (over_key := line(tab_b.p, key_a)) ->
      radius(3mm) (key_top := arc(center: neck.p, start: key_a, end: key_b, sense: cw)) ->
      vertical (key_side := line(key_b, key_c)) ->
      radius(6mm) (key_round := arc(center: hook.p, start: key_c, end: key_d, sense: cw)) ->
      (middle := line(key_d, o)) -> close

    ear_at := Corner(o, out: 37mm, up: 115mm)
    foot_at := Corner(o, out: 45mm, up: -19mm)
    ear_hole := radius(4mm) circle(center: ear_at.p)
    foot_hole := radius(3.5mm) circle(center: foot_at.p)

    // the bends' lines, each with what it bends on its right
    side_p := Corner(o, out: 66mm, up: 0mm)
    side_q := Corner(o, out: 66mm, up: 90mm)
    ear_p := Corner(o, out: 52mm, up: 97mm)
    ear_q := Corner(o, out: 22mm, up: 97mm)
    foot_p := Corner(o, out: 30mm, up: -5mm)
    foot_q := Corner(o, out: 60mm, up: -5mm)
    tab_p := Corner(o, out: 14mm, up: 36mm)
    tab_q := Corner(o, out: 0mm, up: 36mm)
    side_fold := line(side_p.p, side_q.p)
    ear_fold := line(ear_p.p, ear_q.p)
    foot_fold := line(foot_p.p, foot_q.p)
    tab_fold := line(tab_p.p, tab_q.p)
  }
  blank := solid(std.solids.Prism(face(outline, holes: ear_hole, foot_hole), from: -steel.t, to: 0mm))
  // `reach` keeps an ear from taking the plate's top edge beside it, and the tab what is past its window
  sides := std.sheet.Bend(blank, side_fold, side_low, side_high, angle: 90deg, r: r, of: steel, bent: bent)
  ears := std.sheet.Bend(sides.body, ear_fold, ear_out, ear_in, angle: 90deg, r: r, of: steel,
                         reach: 35mm, bent: bent)
  feet := std.sheet.Bend(ears.body, foot_fold, foot_in, foot_out, angle: 90deg, r: r, of: steel,
                         down: 1, bent: bent)
  tab := std.sheet.Bend(feet.body, tab_fold, tab_side, middle, angle: 90deg, r: r, of: steel,
                        reach: 40mm, bent: bent)

  construction other := tab.body mirrored(side)
  body := solid(tab.body)
  other union body
}

part := Half()
flat := Half(bent: 0)
