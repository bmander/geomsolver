// `std.place`: where points, lines and planes stand from one another, as relation words over
// the language's own dimensions.

// Two points at one height, and one above the other, in the view they are drawn in: the
// ordinate's zero along the view's `v` and along its `u` (§9.9).
a horizontal b := a level(v) b
a vertical b := a level(u) b

// A line level in its view, and one plumb in it: its ends at one height, or one above the other.
// `use std.place (horizontal, vertical)` reads each word both ways (§14.4).
horizontal l := l.p1 level(v) l.p2
vertical l := l.p1 level(u) l.p2

// Where one point stands from another in the view both are drawn in (§9.9, #103): `b offset(dx:
// 30, dy: 12) a` — `b` 30 to the right of `a` and 12 above it, each a dimension; and the four
// steps along one of the view's axes, `b right_of(d: 30) a` — `b` 30 to the right of `a`, level
// with it — `left_of`, `above` and `below`.
b offset(dx, dy) a := {
  a distance(dx, along: u) b
  a distance(dy, along: v) b
}
b right_of(d) a := {
  a distance(d, along: u) b
  a level(v) b
}
b left_of(d) a := {
  b distance(d, along: u) a
  a level(v) b
}
b above(d) a := {
  a distance(d, along: v) b
  a level(u) b
}
b below(d) a := {
  b distance(d, along: v) a
  a level(u) b
}

// Where a point stands in a plane's own frame, from its origin (§9.9, #103): `p coords(du: 20,
// dv: 5) P` — 20 along `P.u` and 5 along its `v` — and on one of its axes, `p on_u(d: 20) P`,
// `p on_v(d: 5) P`.
p coords(du, dv) P := {
  p distance(du, along: u) P
  p distance(dv, along: v) P
}
p on_u(d) P := {
  p distance(d, along: u) P
  p level(v) P
}
p on_v(d) P := {
  p level(u) P
  p distance(d, along: v) P
}

// Two lines crossed at an angle and a distance apart — two shafts, the angle between them and
// their common perpendicular, in space: `gax skew(theta: 90deg, e: 20mm) pax`.
a skew(theta, e) b := {
  a angle(theta) b
  a distance(e) b
}

// A line the length of another, turned from it by an angle — `ax turned(theta: 180deg) t.ax`
// is `t.ax` reversed, `turned(theta: 0deg)` a copy carried across.
a turned(theta) b := {
  b angle(theta) a
  a equal b
}

// A plane square to a line or an axis, its `v` along a direction (#250): `n square(up: std.z) g`
// — `n`'s `v` the way `up` runs, its `u` square to `up` and a quarter turn about it from `g`, so
// with `up` square to `g` its normal runs the way `g` does, wherever the plane starts from.  A
// plane's own axes are not held square to one another (§6.7), so it takes all three to say.  `up`
// square to `g` is the drawing's to keep: where it is not, the normal is `g`'s part square to `up`.
P square(up) l := {
  P.v parallel(sense: same) up
  P.u perpendicular up
  l angle(90deg, about: up) P.u
}

// How a plane lies from another ([0.238]), its place left to say — `fix(origin == (0mm, 0mm,
// 4mm))`, a point it stands on: `P aligned Q`, its axes along `Q`'s, a level or a wall moved over;
// `P leans(by: 4.5deg) Q`, that turned about its own `u`, right handed, a raked window; and `P
// faces(turn: 30deg, lean: 4.5deg) Q`, turned about `Q`'s `v` first, its `u` square to that, and
// leaned about its own `u` after — a wall at any heading.  `leans` is `faces` with no turn, and
// `aligned` either with nothing.
P aligned Q := {
  P.u parallel(sense: same) Q.u
  P.v parallel(sense: same) Q.v
}
P leans(by) Q := {
  P.u parallel(sense: same) Q.u
  P.v perpendicular P.u
  Q.v angle(by, about: Q.u) P.v
}
P faces(turn, lean) Q := {
  P.u perpendicular Q.v
  Q.u angle(turn, about: Q.v) P.u
  P.v perpendicular P.u
  Q.v angle(lean, about: P.u) P.v
}

// A part seated (#595): an instance drawn about its own origin, placed by a mate on its frame
// said once — its origin on `p`, its z running along `up` and its x turned `turn` from `east`
// about `up`, right handed: `gear seats(turn: 15deg, up: std.z, east: std.x) hub`.  The mate of
// 1.12 written out is these three relations on `g.std`.
g seats(turn, up, east) p := {
  g.std.origin coincident p
  g.std.z parallel(sense: same) up
  east angle(turn, about: up) g.std.x
}

// A part stood by two of its own axes (#1370): its origin on `p`, its z along `z` and its y along
// `y` — `shaft stands(z: throw, y: std.y) centre`, a crank whose length runs along the line `throw`
// and whose bore runs along the shaft, with no turn to work out.  By its z and its x it is `seats`
// with no turn, `up` and `east` the two.  `y` square to `z` is the drawing's to keep: where it is
// not, the part's y is `y`'s part square to `z`.
g stands(z, y) p := {
  g.std.origin coincident p
  g.std.z parallel(sense: same) z
  y angle(0deg, about: z) g.std.y
}

// A point raised from another (#595): `q` stands `d` from `p` along `along`, on the axis through
// `p` that runs that way — `q raised(d: 12mm, along: std.z) p`, a station above a point drawn in
// a plane, where a part's origin seats at its height.  An axis rather than a line from `p` to `q`,
// so the direction stays held at any `d`.
q raised(d, along) p := {
  private l := axis
  l parallel along
  p coincident l
  q coincident l
  p distance(d, along: along) q
}
