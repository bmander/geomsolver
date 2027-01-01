// The boots, and the bar they close on.  A boot bends with its joint, so it is drawn in two turned
// parts, each on its own side's axis: the collar on the joint's and the folds on the bar's.  Both
// have a zone of one ball about the joint's centre, where they run together at any angle.  In
// either, `std.origin` is that centre and `std.z` runs toward the middle of the bar.
unit mm
use std
use std.sets
use std.solids
use std.solids (cut, union)
use std.place (seats)
use std.rounds (round, chamfer)
use std.retaining (din471_28)
use rear_axle.halfshaft.parts (Splined)
use rear_axle.halfshaft.dims (fine, edge, cross, rest, fixed, nose, teeth, neck, snap, snap_at, bar,
          boot, inner_boot, outer_boot, bar_out)

interface BootSize { ball: Length, seat: Length, lip_r: Length, back: Length, lip: Length,
  out: Length, to: Angle, fold_from: Angle, fold_to: Angle, start: Length, end: Length,
  end_to: Length }

// What lies from `a` to `b` off `std.z`, as seen from the origin.
component Cone(a: Angle, b: Angle) {
  L := 90mm
  in std.front {
    o := fix((0mm, 0mm)) point
    p := fix((L * sin(a), L * cos(a))) point
    q := fix((L * sin(b), L * cos(b))) point
    near := line(o, p)
    end := line(p, q)
    back := line(q, o)
    f := face(near, end, back)
  }
  construction body := solid(std.solids.Revolution(f, about: std.z))
}

// What lies in the ball `ball` and the cylinder `r` about `std.z`, from `from` up.
component Plug(ball: Length, r: Length, from: Length) {
  construction globe := solid(std.sets.Ball(std.origin, r: ball))
  construction rod := solid(std.solids.Tube(std.z, at: std.origin, r: r, from: from,
    to: ball + 5mm))
  construction body := solid({ q | q in globe; q in rod })
}

// The collar on the joint, out to its zone of the ball.
component BootCollar(b: BootSize) {
  stock := Plug(ball: b.ball + boot.wall / 2, r: b.out, from: b.back)
  // what it holds: the joint's seat, the lip before it and the room inside the ball
  seat := Plug(ball: b.ball - boot.wall / 2, r: b.seat, from: b.back - 1mm)
  lip := Plug(ball: b.ball - boot.wall / 2, r: b.lip_r, from: b.lip)
  open_ := Cone(a: 0deg, b: b.to)
  body := solid(stock.body)
  seat.body cut body
  lip.body cut body
  open_.body cut body
}

// What lies inside a line through `folds` moved `off` outward, and on along the bar to `to`.
component Lathe(folds: group, n: Int, off: Length, from: Length, to: Length) {
  in std.front {
    repeat p in folds {
      q := fix((p.r + off, p.w)) point
    }
    low := fix((0mm, from)) point
    high := fix((0mm, to)) point
    last := fix(((bar.seat + bar_out) / 2 + off, to)) point
    bottom := line(low, q[0])
    repeat n - 1 as i {
      wall := line(q[i], q[i + 1])
    }
    neck_ := line(q[n - 1], last)
    top := line(last, high)
    f := face(bottom, wall, neck_, top, -> close)
  }
  body := solid(std.solids.Revolution(f, about: std.z))
  repeat n - 2 as i {
    body.wall[i] round(r: boot.bend) body.wall[i + 1]
  }
  body.wall[n - 2] round(r: boot.bend) body.neck_
}

// The folds, from their zone of the ball to the collar on the bar: a wall `boot.wall` and a fifth
// through, square to the axis, and thinner square to itself, as it is when it is blown.
component BootFolds(b: BootSize, folds: group, n: Int) {
  outside := Lathe(folds, n: n, off: 0.6 * boot.wall, from: b.start, to: b.end_to)
  inside := Lathe(folds, n: n, off: -0.6 * boot.wall, from: b.start, to: b.end_to + 1mm)
  wedge := Cone(a: b.fold_to, b: b.fold_from)
  construction globe := solid(std.sets.Ball(std.origin, r: b.ball + boot.wall / 2))
  construction within := solid(std.sets.Ball(std.origin, r: b.ball - boot.wall / 2))
  body := solid(outside.body)
  inside.body cut body
  within cut body
  construction zone := solid({ q | q in wedge.body; q in globe; q not in within })
  zone union body
}

// The bar, `L` from one race's middle to the other's: `std.origin` is the inner joint's, `std.z`
// runs to the outer's.  Either race stands against a shoulder; the inner is held by a ring to DIN
// 471 and the outer by the snap ring.  The boots' ends sit on lands, a rim beyond each.
component Bar(L: Length) {
  ring := {lo: -cross.race - din471_28.m, hi: -cross.race}        // the DIN ring's groove
  clip := {lo: snap_at - snap.wire / 2 - 0.1mm, hi: snap_at + snap.wire / 2 + 0.1mm}
  // (the inner boot's are from where the joint bends, which is outboard of its race)
  near := {seat: rest / 2 + inner_boot.end - 3mm, rim: rest / 2 + inner_boot.end_to + 0.2mm}
  away := {seat: outer_boot.end - 3mm, rim: outer_boot.end_to + 0.2mm}
  out := fixed.race + 3.5mm
  in std.front {
    sec := step(u: din471_28.d / 2) (nose_ := line) -> step(v: ring.lo) (land1 := line) ->
      step(u: din471_28.groove / 2) (holds := line) -> step(v: ring.hi) (floor := line) ->
      step(u: din471_28.d / 2) (g1 := line) -> step(v: 0.5mm - cross.race) (land2 := line) ->
      step(u: teeth.d / 2) (s1 := line) -> step(v: cross.race - 3mm) (toothed1 := line) ->
      step(u: neck) (s2 := line) -> step(v: cross.race) (neck1 := line) ->
      step(u: bar.shoulder) (stop1 := line) -> step(v: cross.race + bar.collar) (collar1 := line) ->
      step(u: bar.r, v: cross.race + bar.collar + 6mm) (cone1 := line) ->
      step(v: near.seat - 3mm) (run1 := line) -> step(u: bar.seat, v: near.seat) (up1 := line) ->
      step(v: near.rim) (seat1 := line) -> step(u: bar.rim) (rise1 := line) ->
      step(v: near.rim + 2.5mm) (rim1 := line) ->
      step(u: bar.r, v: near.rim + 6mm) (down1 := line) ->
      step(v: L - away.rim - 6mm) (middle := line) ->
      step(u: bar.rim, v: L - away.rim - 2.5mm) (down2 := line) ->
      step(v: L - away.rim) (rim2 := line) -> step(u: bar.seat) (rise2 := line) ->
      step(v: L - away.seat) (seat2 := line) ->
      step(u: bar.r, v: L - away.seat + 3mm) (up2 := line) ->
      step(v: L - fixed.race - bar.collar - 6mm) (run2 := line) ->
      step(u: bar.shoulder, v: L - fixed.race - bar.collar) (cone2 := line) ->
      step(v: L - fixed.race) (collar2 := line) -> step(u: neck) (stop2 := line) ->
      step(v: L - fixed.race + 3mm) (neck2 := line) -> step(u: teeth.d / 2) (s3 := line) ->
      step(v: L + clip.lo) (toothed2 := line) -> step(u: snap.floor) (c1 := line) ->
      step(v: L + clip.hi) (clip_floor := line) -> step(u: teeth.d / 2) (c2 := line) ->
      step(v: L + out) (toothed3 := line) -> step(u: 0mm) (end := line) ->
      step(v: -cross.race - nose) (axis_ := line) -> close
  }
  construction turned := solid(std.solids.Revolution(face(sec), about: std.z))
  turned.nose_ chamfer(d: edge) turned.land1
  turned.s1 chamfer(d: edge) turned.toothed1
  turned.neck1 round(r: 1mm) turned.stop1
  turned.stop1 chamfer(d: fine) turned.collar1
  turned.collar1 round(r: 3mm) turned.cone1
  turned.cone1 round(r: 10mm) turned.run1
  turned.run2 round(r: 10mm) turned.cone2
  turned.cone2 round(r: 3mm) turned.collar2
  turned.collar2 chamfer(d: fine) turned.stop2
  turned.stop2 round(r: 1mm) turned.neck2
  turned.toothed3 chamfer(d: edge) turned.end
  far := point
  std.origin distance(L, along: std.z) far
  far coincident std.z
  body := solid(turned)
  toothed := Splined(at: -1.25mm, L: 2 * cross.race - 3.5mm, through: 40mm)
  toothed.seat.pocket cut body
  away_toothed := Splined(at: 0mm, L: 2 * fixed.race + 7mm, through: 40mm)
  away_toothed seats(turn: 0deg, up: std.z, east: std.x) far
  away_toothed.seat.pocket cut body
}
