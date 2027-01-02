// **The hull**: its form faired from waterlines, the deck sunk in it, and the gunwale round it.
// Everything here is measured from the hull's own form or from its deck: widen the waterlines and
// the gunwale and the well go out with them; raise the deck and the sheer rises with it.
unit mm
use std
use std.place (seats, aligned, raised)
use std.rounds (round)
use std.solids (cut, union, common)
use letters

// -- the form ----------------------------------------------------------------------------------

// how far the waterlines are widened, one the boat as designed
beam := 1

// each waterline's height, and its port side's control points from the transom to the stem: the
// keel, the chine, the bilge, the waist, the shoulder and the sheer
waterlines := [
  {z: 0mm, at: [
    (-25mm, 6.5mm), (-16.6667mm, 7mm), (-6.9503mm, 7.583mm), (1.7017mm, 8.1021mm),
    (3.2739mm, 7.9057mm), (6.123mm, 7.1416mm), (7.4037mm, 6.5734mm), (9.7103mm, 5.1657mm),
    (10.7385mm, 4.3248mm), (12.5589mm, 2.3759mm), (13.3526mm, 1.2664mm), (14mm, 0mm)]},
  {z: 3.3126mm, at: [
    (-26.5778mm, 8.1974mm), (-18.0325mm, 8.9167mm), (-9.028mm, 9.6452mm), (1.0378mm, 10.5289mm),
    (3.0053mm, 10.3968mm), (6.7751mm, 9.5913mm), (8.5783mm, 8.9173mm), (11.9032mm, 7.0927mm),
    (13.4249mm, 5.9417mm), (16.0795mm, 3.2432mm), (17.2123mm, 1.6959mm), (18.1032mm, 0mm)]},
  {z: 9.8611mm, at: [
    (-29.6968mm, 11.553mm), (-20.7326mm, 12.7056mm), (-13.1354mm, 13.7218mm),
    (-0.2746mm, 15.3264mm), (2.4744mm, 15.3214mm), (8.064mm, 14.4341mm), (10.9001mm, 13.5508mm),
    (16.238mm, 10.902mm), (18.7355mm, 9.138mm), (23.0391mm, 4.9578mm), (24.8424mm, 2.5449mm),
    (26.2144mm, 0mm)]},
  {z: 19.9995mm, at: [
    (-30.0748mm, 13.1068mm), (-19.3327mm, 13.9865mm), (-9.056mm, 14.8302mm), (4.8956mm, 15.9701mm),
    (7.7345mm, 15.8089mm), (13.3223mm, 14.6503mm), (16.0694mm, 13.6522mm), (21.1789mm, 10.875mm),
    (23.5392mm, 9.0965mm), (27.6261mm, 4.9346mm), (29.3513mm, 2.5527mm), (30.684mm, 0mm)]},
  {z: 26.6694mm, at: [
    (-30.0249mm, 13.7025mm), (-19.3331mm, 14.2178mm), (-9.1013mm, 14.7116mm), (4.7809mm, 15.3798mm),
    (7.5896mm, 15.1603mm), (13.1236mm, 13.964mm), (15.8475mm, 12.9868mm), (20.9598mm, 10.3203mm),
    (23.3467mm, 8.6314mm), (27.5696mm, 4.6859mm), (29.4046mm, 2.4304mm), (30.8948mm, 0mm)]},
  {z: 30mm, at: [
    (-30mm, 14mm), (-19.3333mm, 14.3333mm), (-9.1239mm, 14.6524mm), (4.7236mm, 15.0851mm),
    (7.5173mm, 14.8365mm), (13.0245mm, 13.6213mm), (15.7367mm, 12.6545mm), (20.8505mm, 10.0433mm),
    (23.2506mm, 8.3992mm), (27.5415mm, 4.5618mm), (29.4311mm, 2.3694mm), (31mm, 0mm)]}
]

// one flank of the hull, the port one (`side` 1) or the starboard one (-1): the sheet faired up
// through its waterlines, and what stands between it and its chord from the transom's corner to
// the stem
component Flank(side: Scalar) gives (skin: spline, body: solid) {
  repeat row in waterlines {
    repeat q in row.at {
      pole := fix((q.x, side * beam * q.y, row.z)) point
    }
    waterline := spline(pole) knots [0, 0, 0, 0,
      0.5052094581, 0.5052094581, 0.6289070935, 0.6289070935, 0.752604729, 0.752604729, 0.8763023645, 0.8763023645, 1, 1, 1, 1]
  }
  skin := spline(waterline) knots [0, 0, 0, 0, 0.3388552646, 0.6698607583, 1, 1, 1, 1]
  param v: Scalar over (0, 1)
  lv := plane
  lv aligned std.top
  lv.origin in(t == v) skin.r0
  in lv {
    rail := skin at v
    chord := line(rail.k0, rail.k11)
    within := face(rail, chord)
  }
  body := solid({ p | some v: p in within at v })
}

// the hull's form: its port flank and that one's image, and at each height the level between them
// and the transom
component Form() gives (port: group, starboard: plane, body: solid) {
  port := Flank(side: 1)
  starboard := port.skin mirrored(front)
  param v: Scalar over (0, 1)
  lv := plane
  lv aligned std.top
  lv.origin in(t == v) port.skin.r0
  in lv {
    a := port.skin at v
    b := starboard at v
    transom := line(b.k0, a.k0)
    outline := face(a, b, transom)
  }
  body := solid({ p | some v: p in outline at v })
}

// the hull abreast of `at`, a point of the side view: its waterline at that height, and `skin`,
// where that crosses the station, looked for `near` abeam
component Abreast(flank: group, at: point, s: Scalar, near: Length = 12mm)
    gives (lv: plane, waterline: spline, skin: point) {
  lv := plane hint(origin: (0, 0, at.y))
  lv aligned std.top
  std.origin level(std.x) lv.origin
  std.origin level(std.y) lv.origin
  at level(std.z) lv.origin
  in lv {
    waterline := flank.skin at s
    skin := point hint((at.x, near))
  }
  at level(std.x) skin
  skin in waterline
}

// a flank's waterline `z` over the keel
component Level(flank: group, z: Length, s: Scalar) gives (waterline: spline) {
  lv := plane hint(origin: (0, 0, z))
  lv aligned std.top
  std.origin distance(z, along: std.z) lv.origin
  std.origin level(std.x) lv.origin
  std.origin level(std.y) lv.origin
  in lv {
    waterline := flank.skin at s
  }
}

// the transom of a hull's form between two heights: `face_p` lies along it, u to port, v up it and
// its normal into the boat, from its middle at `from`
component Astern(form: group, from: Length, to: Length) gives (foot: point, face_p: plane) {
  low := Level(form.port, z: from, s: hint(0.3))
  high := Level(form.port, z: to, s: hint(0.3))
  in std.front {
    foot := fix(y == from) point hint((-28, from))
    head := fix(y == to) point hint((-29, to))
    foot level(std.x) low.waterline.k0
    head level(std.x) high.waterline.k0
    chord := line(foot, head)
  }
  face_p := plane(u: hint(dir: std.y), v: hint(dir: std.z)) hint(origin: (-28, 0, from))
  face_p.u parallel(sense: same) std.y
  face_p.v parallel(sense: same) chord
  face_p.origin coincident foot
}

// -- the deck and the gunwale ------------------------------------------------------------------

well_foot := 1mm        // the round at the foot of the well's walls,
well_corner := 0.6mm    // and up its corners
// the round on the gunwale's rims: two of them share the ledge under it, so a larger one wants the
// ledge wider where it is narrowest, `stations.waist`
rail_round := 0.2mm
shell := 2mm            // the hull's sides and transom, inside the form
deck := 8.5mm           // the well's floor above the keel
ramp_foot := 6mm        // where the ramp leaves the floor, forward of midships
ramp_rise := 6mm        // what it climbs to the foredeck
ramp_angle := 54.7582deg
fore_angle := 16.6908deg

rail := 1.7mm           // the gunwale, from its underside to its top
waist_rail := 2.1427mm  // how high its top stands over the floor at its lowest,
ramp_rail := 4.3983mm   // square over the ramp,
bow_rail := 6.5776mm    // and square over the foredeck
sheer_low := -23.0812mm // where it is lowest,
sheer_r := 103.08mm     // and its sweep there

// how far the gunwale's wall stands off the hull, under its foot at each station
stations := {
  stern: 0.4597mm,
  quarter: {at: -25mm, off: 0.4143mm},
  waist: {at: -5mm, off: 0.35891mm},       // where the ledge is narrowest
  bow: {at: 22.275mm, off: 0.551mm},
  stem: 0.0645mm
}
widest_at := 6.2686mm   // its widest, forward of midships
takes_over := 0.2828mm  // the bow's wall takes over from the sides' this far aft of the brow

drain_r := 1mm          // the drain, low in the transom, and how far in it runs
drain_up := 1.6mm
drain_to := -20mm

past := 40mm            // how far a cut runs, past the boat on every side

// a hawse pipe, on its own axis: `mouth` its bore through the hull, whose skin it stands at the
// origin of, and `post`, what its ring is cut from, tapering in
hawse_r := 2mm
ring_r := 2.85mm

component Hawse() gives (mouth: solid, post: solid) {
  in std.top {
    middle := fix((0mm, 0mm)) point
    bore_rim := radius(hawse_r) circle(center: middle)
  }
  brow := plane
  brow aligned std.top
  brow.origin raised(d: 1mm, along: std.z) std.origin
  in brow {
    head := fix((0mm, 0mm)) point
    post_rim := radius(ring_r) circle(center: head)
  }
  mouth := solid(std.solids.Prism(face(bore_rim), from: -8mm, to: 4mm))
  post := solid(std.solids.Drafted(face(post_rim), from: -1.8mm, to: 0mm, draft: 5deg))
}

// a hawse pipe through a flank: out square to its waterline there but for a small turn aft, and
// dipping, the ring's face the flank's own shape stood `ring_proud` out along the pipe
// (over a flank of its own: over the hull's, the two are solved as one, and an edit of the sheer
// stirs the well)
hawse_at := (25.72mm, 20.63mm)
hawse_turn := 1.475deg
hawse_dip := 6.35deg
ring_proud := 0.3mm

component Moored(side: Scalar) gives (ring: solid, bore: solid) {
  flank := Flank(side: side)
  in std.front { station := fix(hawse_at) point }
  bow := Abreast(flank, station, s: hint(0.69), near: 6mm * side)
  in bow.lv {
    ahead := point hint((29.1, 2.4 * side))
    abeam := point hint((29.3, 9.6 * side))
    construction along := line(bow.skin, ahead)
    out := line(bow.skin, abeam)
    along tangent(at: bow.skin) bow.waterline
    along angle(side * (90deg + hawse_turn)) out
    length(5mm) along
    length(5mm) out
  }
  upright := plane(u: hint(dir: out), v: hint(dir: std.z)) hint(origin: (hawse_at.x, 6 * side, hawse_at.y))
  upright.origin coincident bow.skin
  upright.u parallel(sense: same) out
  upright.v parallel(sense: same) std.z
  in upright {
    mouth := fix((0mm, 0mm)) point
    outer := fix(x == 5mm) point hint((5, -0.6))
    way := line(mouth, outer)
    upright.u angle(-hawse_dip, about: upright.normal) way
  }
  pipe := Hawse()
  pipe seats(turn: 0deg, up: way, east: upright.normal) mouth
  proud := Flank(side: side)
  proud.std.top aligned std.top
  proud.std.origin raised(d: ring_proud, along: pipe.std.z) std.origin
  ring := solid(pipe.post)
  proud.body common ring
  bore := solid(pipe.mouth)
}

component Hull()
    gives (form: group, body: solid, port_hawse: group, starboard_hawse: group, open: solid) {
  form := Form()

  // the side view: the deck, and the gunwale over it
  in std.front {
    foot := fix((ramp_foot, deck)) point
    brow := point hint((10.2, 14.5))
    foot distance(ramp_rise, along: v) brow
    deck_aft := fix((-past, deck)) point
    deck_fore := fix(x == past) point hint((40, 23.4))
    sky_fore := fix((past, 2 * past)) point
    sky_aft := fix((-past, 2 * past)) point
    (floor := line(deck_aft, foot)) -> (ramp := line(foot, brow)) -> (ridge := round(r: 1mm))
      (foredeck := line(brow, deck_fore)) -> (clear_fore := line(deck_fore, sky_fore)) ->
      (clear_top := line(sky_fore, sky_aft)) -> (clear_aft := line(sky_aft, deck_aft))
    std.x angle(ramp_angle) ramp
    std.x angle(fore_angle) foredeck
    over_deck := face(floor, ramp, ridge, foredeck, clear_fore, clear_top, clear_aft)

    // its top: a sweep up from its lowest, up the ramp and along the foredeck
    lowest := fix((sheer_low, deck + waist_rail)) point
    swing := fix((sheer_low, deck + waist_rail + sheer_r)) point
    top_aft := fix(x == -past) point hint((-40, 12))
    top_knee := point hint((4.85, 14.5))
    top_brow := point hint((9.56, 21.16))
    top_fore := fix(x == past) point hint((40, 30.3))
    radius(sheer_r) (sweep := arc(center: swing, start: top_aft, end: top_knee)) -> (knee := round(r: 2mm))
      (rise := line(top_knee, top_brow)) -> (top_ridge := round(r: 2mm)) (reach := line(top_brow, top_fore))
    ramp parallel rise
    ramp distance(ramp_rail, side: left) rise
    foredeck parallel reach
    foredeck distance(bow_rail, side: left) reach

    // its underside, the whole of it one rail lower
    low_aft := fix(x == -past) point hint((-40, 10.3))
    low_knee := point hint((5.9, 13.03))
    low_brow := point hint((10.6, 19.7))
    low_fore := fix(x == past) point hint((40, 28.5))
    radius(sheer_r + rail) (low_sweep := arc(center: swing, start: low_aft, end: low_knee)) ->
      (low_round := round(r: 3mm)) (low_rise := line(low_knee, low_brow)) -> (low_ridge := round(r: 1.5mm))
      (low_reach := line(low_brow, low_fore))
    low_rise parallel rise
    low_rise distance(rail, side: left) rise
    low_reach parallel reach
    low_reach distance(rail, side: left) reach

    end_fore := line(low_fore, top_fore)
    end_aft := line(top_aft, low_aft)
    rail_side := face(low_sweep, low_round, low_rise, low_ridge, low_reach, end_fore, reach, top_ridge,
                      rise, knee, sweep, end_aft)
    up_fore := line(low_fore, sky_fore)
    up_aft := line(sky_aft, low_aft)
    over_rail := face(low_sweep, low_round, low_rise, low_ridge, low_reach, up_fore, clear_top, up_aft)

    // the stations its walls are set off the hull at, along its underside
    at_quarter := fix(x == stations.quarter.at) point hint((-25, 9))
    at_waist := fix(x == stations.waist.at) point hint((-5, 10.8))
    at_bow := fix(x == stations.bow.at) point hint((22.3, 23.2))
    at_quarter in low_sweep
    at_waist in low_sweep
    at_bow in low_reach
  }
  quarter := Abreast(form.port, at_quarter, s: hint(0.304))
  waist := Abreast(form.port, at_waist, s: hint(0.4))
  bow := Abreast(form.port, at_bow, s: hint(0.775))

  // the gunwale in plan: straight across the transom, each side hollow aft and full amidships
  in std.top {
    p_quarter := point hint((-25, 11.4))
    p_waist := point hint((-5, 14.2))
    quarter.skin distance(stations.quarter.off, along: std.y) p_quarter
    quarter.skin level(std.x) p_quarter
    waist.skin distance(stations.waist.off, along: std.y) p_waist
    waist.skin level(std.x) p_waist
    stern_p := point hint((-29.2, 11))
    quarter.waterline.k0 distance(-stations.stern, along: std.x) stern_p
    turn_p := point hint((-1, 14.85))
    past_p := fix(y == 0mm) point hint((38, 0))
    hollow_p := point hint((-58, 331))
    full_p := fix(x == widest_at) point hint((6.3, -25.5))
    stern_s := point hint((-29.2, -11))
    turn_s := point hint((-1, -14.85))
    hollow_s := point hint((-58, -331))
    full_s := point hint((6.3, 25.5))
    mid_aft := fix((-past, 0mm)) point
    mid_fore := fix((past, 0mm)) point
    construction midline := line(mid_aft, mid_fore)
    stern_s symmetry(midline) stern_p
    hollow_s symmetry(midline) hollow_p
    full_s level(std.x) full_p
    plan := (stern := line(stern_p, stern_s)) -> round(r: 2.12mm)
      (aft_s := arc(center: hollow_s, start: stern_s, end: turn_s, sense: cw)) ->
      (mid_s := arc(center: full_s, start: turn_s, end: past_p)) ->
      radius(41.015mm) (mid_p := arc(center: full_p, start: past_p, end: turn_p)) ->
      radius(320.93mm) (aft_p := arc(center: hollow_p, start: turn_p, end: stern_p, sense: cw)) ->
      round(r: 2.12mm) close
    construction turn := line(hollow_p, full_p)
    construction turning := line(hollow_s, full_s)
    turn_p in turn
    turn_s in turning
    p_quarter in aft_p
    p_waist in aft_p
    over_p := point hint((10.3, 15.3))  // where the bow's wall takes over
    over_p in mid_p
  }

  // and at the bow, in the plane of its underside: an arch from side to side round the stem
  arch := plane(v: hint(dir: std.y)) hint(origin: (10.6, 0, 19.7))
  arch.origin coincident low_brow
  arch.u parallel(sense: same) low_reach
  arch.v parallel(sense: same) std.y
  stem := point hint((30.8, 0, 25.76))
  stem in form.starboard.r11
  stem in arch
  in arch {
    b_over := fix(x == -takes_over) point hint((-0.3, 15.3))
    b_bow := point hint((12.2, 9.9))
    bow.skin distance(stations.bow.off, along: std.y) b_bow
    over_p level(std.x) b_over
    over_p level(std.y) b_over
    bow.skin level(std.x) b_bow
    nose := point hint((19, 0))
    nose level(v) arch
    stem distance(stations.stem - 2.3mm, along: arch.u) nose
    aft_c := point hint((-7, -18))
    widest := point hint((-7, 16))
    aft_c level(u) widest
    meet := point hint((20.75, 1.3))
    side_p := arc(center: aft_c, start: meet, end: widest)
    b_over in side_p
    b_bow in side_p
    construction lead := line(aft_c, nose)
    meet in lead
    fore_c := point hint((-7, 18))
    narrow := point hint((-7, -16))
    meet_s := point hint((20.75, -1.3))
    fore_c symmetry(arch.u) aft_c
    fore_c level(u) narrow
    construction lead_s := line(fore_c, nose)
    meet_s in lead_s
    side_s := arc(center: fore_c, start: narrow, end: meet_s)
    tip := radius(2.3mm) arc(center: nose, start: meet_s, end: meet)
    back_p := fix(x == -2 * past) point hint((-80, 16))
    back_s := fix(x == -2 * past) point hint((-80, -16))
    back_p level(v) widest
    back_s level(v) narrow
    run_p := line(widest, back_p)
    across := line(back_p, back_s)
    run_s := line(back_s, narrow)
    arch_plan := face(side_s, tip, side_p, run_p, across, run_s)
  }

  // the hull under the gunwale, its stem and the corners of its transom rounded, and the gunwale
  part := solid(form.body)
  part.form.body.a round(r: 2mm) part.form.body.b
  part.form.body.a round(r: 2mm) part.form.body.transom
  part.form.body.b round(r: 2mm) part.form.body.transom
  under := solid(part)
  over := solid(std.solids.Prism(over_rail, from: -past, to: past))
  over cut under
  side := solid(std.solids.Prism(rail_side, from: -past, to: past))
  outline := solid(std.solids.Prism(plan, from: 0mm, to: past))
  prow := solid(std.solids.Prism(arch_plan, from: -past, to: past))
  gunwale := solid(side)
  outline common gunwale
  prow common gunwale
  gunwale.outline round(r: rail_round) gunwale.side
  gunwale.prow round(r: rail_round) gunwale.side

  // the well: the form drawn in by the shell, over the deck
  inner := std.rounds.Grown(form.body, d: -shell)
  well := solid(inner.body)
  clear := solid(std.solids.Prism(over_deck, from: -past, to: past))
  clear common well

  // its floor's edges, rounded where the walls, the transom and the ramp come down to it, and then
  // the corners that stand up from it: the stem, the transom's, and where those rounds run into
  // these
  sole := well.clear.floor round(r: well_foot) well.inner.body.transom
  well.clear.floor round(r: well_foot) well.clear.ramp
  port_rim := well.clear round(r: well_foot) well.inner.body.a
  starboard_rim := well.clear round(r: well_foot) well.inner.body.b
  basin := solid(well)
  basin.well.inner.body.a round(r: well_corner) basin.well.inner.body.transom
  basin.well.inner.body.b round(r: well_corner) basin.well.inner.body.transom
  basin.well.inner.body.a round(r: well_corner) basin.well.inner.body.b
  basin.well.sole round(r: well_corner) basin.well.inner.body.a
  basin.well.sole round(r: well_corner) basin.well.inner.body.b
  basin.well.sole round(r: well_corner) basin.well.port_rim
  basin.well.sole round(r: well_corner) basin.well.starboard_rim

  // the two together, the well open in them
  decked := solid(under)
  gunwale union decked
  basin cut decked

  // the gunwale's lower rim outside, and inside
  rimmed := solid(decked)
  rimmed.decked.gunwale.side round(r: rail_round) rimmed.decked.under
  body := solid(rimmed)
  body.rimmed.decked.gunwale.side round(r: rail_round) body.rimmed.decked.basin

  // the chain runs out through a hawse pipe each side of the bow; the well drains through the
  // transom, and its name is engraved in the keel
  port_hawse := Moored(side: 1)
  starboard_hawse := Moored(side: -1)
  in std.side {
    drain_c := fix((0mm, drain_up)) point
    drain_rim := radius(drain_r) circle(center: drain_c)
  }
  drain := solid(std.solids.Prism(face(drain_rim), from: -past, to: drain_to))
  in std.top { keel_text := letters.Keel(from: -1mm, to: 0.3mm) }
  open := solid(port_hawse.bore)
  repeat s in [starboard_hawse.bore, drain, keel_text.text] { s union open }
}
