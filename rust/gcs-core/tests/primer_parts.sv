// What the primer's fragments leave out (`primer.rs`).  Each fragment, a fence tagged `sv part`, is
// read as a document of its own with the lines written here round it:
//
//   //// L           opens the lines for the fragment that has the line `L`, those before it
//   //// here        the fragment stands here, and what follows is after it
//   //// …           what its line of an ellipsis elides
//   //// each        it is a list of statements: each is read alone
//   //// each first  each is read alone, after the first
//   //// as in P     its statements are the document P's, which is read whole elsewhere
//   //// in the Formate pair   it is stated in the gear pair of `regular.rs`

//// fix(x == 0mm) e                       // e at (0, 10): DOF 0, well
use std
in std.front {
c := point
s := point hint((10, 0))
e := point hint((1, 9))
//// here
}
//// c in chord                    // c at (0, 0), from either side: DOF 0, well
use std
in std.front {
c := point hint((1, 3))
s := point hint((10, 0))
e := point hint((-10, 0))
//// here
}
//// r0 parallel(sense: opposite) r1       // e at (-10, 0), even seeded beside s: DOF 0, well
use std
in std.front {
c := point
s := point hint((10, 0))
e := point hint((9, 3))
//// here
}
//// alt_a := line(A, hint((15, 5)))            // one named end and one not
use std
in std.front {
A := point
//// here
}
//// l1 angle(l3, l4) l2
//// each
use std
use std.place (horizontal)
in std.front {
p1 := point
q1 := point hint((6, 0))
line1 := line(p1, q1)
c := circle(center: hint((60, 60))) hint(r: 25)
circle1 := circle(center: hint((3, 25))) hint(r: 25)
arc1 := arc(center: hint((200, 0)), start: hint((220, 0)), end: hint((200, 25)))
point1 := point hint((-37, 50))
point2 := point hint((43, 50))
o := point hint((0, 100))
l1 := line(o, hint((10, 100)))
l2 := line(o, hint((8, 105)))
l3 := line(o, hint((-10, 100)))
l4 := line(o, hint((-8, 105)))
//// here
}
//// t0 := Rung(l0, len: 50) in std.front
use std
use std.place (horizontal)
l0 := point in std.front
fix((0, 0)) l0
//// stroke := bore * 1.2              // a value
//// here
use std
in std.front {
o := point
l := line(o, hint((10, 0)))
m := line(o, hint((8, 5)))
}
//// phi := 20deg
use std
in std.front {
a := point
b := point hint((80, 0))
c := point hint((0, 50))
d := point hint((460, 50))
//// here
}
//// claim torque >= 20Nm                // judged before the solve (1.11)
//// th := flank(24mm)
use std
component Tooth(o: point, at: Angle) {
  claim at <= 90deg
}
base := 22mm
alpha := 20deg
space_half := 2deg
o := point in std.front
//// tip := point hint((40, 0))
use std
hub := point in std.front
//// eave distance(i * 7in, along: rafter) c
use std
in std.front {
eave := point
fix((0, 0)) eave
rafter := line(eave, hint((40in, 20in)))
length(44in) rafter
//// here
}
//// m[i + 1].body union magnets
use std
use std.solids (union)
poles := 6
theta := 20deg
component Datums() gives (o: point) {
  o := point in std.front
  fix((0, 0)) o
}
f := Datums()
component Magnet(theta: Angle) gives (body: solid) {
  in std.front {
    k := circle(center: hint((20, 0))) hint(r: 3)
    radius(3) k
    std.origin distance(20, along: u) k.center
    std.origin distance(0, along: v) k.center
    body := solid(std.solids.Prism(face(k), from: 0, to: 5))
  }
}
//// component Magnet(theta: Angle) gives (body: solid) {                 // hub_motor/motor/rotor.sv
use std
use std.place (horizontal)
Rm := 60mm
Rr := 63mm
L := 27mm
magnet_arc := 7deg
use std.solids
//// here
m := Magnet(theta: 20deg)
//// …
p1 := point hint((Rm, -3mm))
p2 := point hint((Rm, 3mm))
p3 := point hint((Rr, 3mm))
p4 := point hint((Rr, -3mm))
construction e1 := line(std.origin, p4)
construction e2 := line(std.origin, p3)
e1 angle(magnet_arc / 2) mc
mc angle(magnet_arc / 2) e2
p1 in e1
p2 in e2
std.origin distance(>= 0, along: mc) p1
std.origin distance(>= 0, along: mc) p2
inner := arc(center: std.origin, start: p1, end: p2) hint(r: Rm)
outer := arc(center: std.origin, start: p4, end: p3) hint(r: Rr)
radius(Rm) inner
radius(Rr) outer
side_r := line(p2, p3)
side_l := line(p4, p1)
//// aft := -std.x                              // a name for the opposite
unit mm
use std
q := point hint((1, 1, 1))
//// here
//// starboard := port mirrored(front)
use std
front := plane(u: std.x, v: std.z) hint(origin: (0, 0, 0))
fix(origin == (0, 0, 0)) front
repeat 4 as i {
  a := point hint((0, 5 + i, 4 * i))
  b := point hint((10, 7 + i, 4 * i))
  c := point hint((20, 7 + i, 4 * i))
  d := point hint((30, 5 + i, 4 * i))
  waterline := spline(a, b, c, d)
}
//// brace := line(left.nose, right.nose)
use std
side := plane(u: std.y, v: std.z)
fix(origin == (0, 0, 0)) side
component Panel(a: point, b: point) gives (nose: point) {
  nose := point
  nose midpoint line(a, b)
}
in std.front {
sill := point hint((10, 0))
plate := point hint((14, 30))
}
//// use engine.dims          // engine/dims.sv beside the document or an ancestor, else the library
//// q raised(d: 12mm, along: std.z) p                // q 12 up from p, on the axis through it
//// each
use std
use std.place (offset, right_of, coords, on_u, skew, turned, square, aligned, leans, faces, seats,
               stands, raised)
component Peg() {
  c := point in std.top
  fix((0, 0)) c
}
g := Peg()
n := plane
m := plane
P := plane
q := point
throw := axis hint(dir: (1, 0, 0))
in std.top {
  a := point
  b := point hint((30, 12))
  p := point hint((22, 6))
  o := point
  k := line(o, hint((20, 0)))
  l := line(hint((0, 5)), hint((-20, 8)))
}
//// here
//// cyl := Cylinder(fw: components.dims.fwA)
use std
components := {dims: {fwA: 20mm}}
use std.solids
component Cylinder(fw: Length) {
  c := circle(center: std.origin) hint(r: 40)
  radius(20mm + fw) c
}
//// p coincident c.p
use std
use std.curves
o := point in std.front
fix((0, 0)) o
x := point in std.front
fix((10mm, 0mm)) x
straight := line(o, x)
//// k := trace(Helix(o, xl, yl, zl, r: 5mm, lead: 3mm).p over u in (0deg, 720deg))
o := point
ex := point hint((1, 0, 0))
ey := point hint((0, 1, 0))
ez := point hint((0, 0, 1))
xl := line(o, ex)
yl := line(o, ey)
zl := line(o, ez)
//// spiral := trace(cl.p over s in (-100mm, 100mm))
use std
//// rope minimizes integral(p.y over p)   // ...and it hangs: its height along it least
use std
in std.front {
a := point
b := point hint((100, 0))
fix((0, 0)) a
fix((100, 0)) b
//// here
}
//// x in upper.span
use std
component Run(y: Length, z: Length) gives (span: line) {
  span := line(hint((0, y)), hint((80, z)))
  fix((0, y)) span.p1
  fix((80, z)) span.p2
}
upper := Run(y: 20, z: 10) in std.front
lower := Run(y: -20, z: -10) in std.front
in std.front {
  centres := line(hint((0, 0)), hint((80, 0)))
  fix((0, 0)) centres.p1
  fix((80, 0)) centres.p2
}
//// a distance(in: (1, 9), along: v) p
//// each
use std
P := plane
q := point in std.front
in std.front {
  p := point
  a := point hint((3, 5))
}
foot := point hint((3, 1, 2))
//// every t: s distance(>= 25mm) a    // the slider never nearer than 25mm, all the way round
use std
//// …
in std.front {
  a := fix((0, 0)) point
  b := point hint((10, 0))
  s := point hint((40, 0))
  e := fix((60, 0)) point
  rail := line(a, e)
  crank := line(a, b)
  rod := line(b, s)
  length(r) crank
  length(l) rod
  s in rail
  rail angle(t) crank
}
//// every q in path: q distance(<= 4mm) g      // the whole path within 4 of the line g
use std
use std.sets
in std.front {
o := fix((0, 0)) point
g := line(o, hint((30, 0)))
fix((30, 0)) g.p2
a := point hint((0, 6))
b := point hint((20, -3))
a distance(>= 15mm) b
path := std.sets.Segment(a, b)
ground := point hint((0, -1))
peg := fix((25, 2)) point
}
//// claim every q in path: q distance(<= 60mm) g
use std
use std.sets
in std.front {
o := fix((0, 0)) point
g := line(o, hint((30, 0)))
fix((30, 0)) g.p2
a := point hint((0, 6))
b := point hint((20, -3))
a distance(>= 15mm) b
path := std.sets.Segment(a, b)
peg := fix((25, 2)) point
}
//// here
//// joint in(t in (0, 1)) line(c_one, c_other)      // turning opposite ways
//// each
use std
in std.front {
  joint := point
  c_small := point hint((10, 1))
  c_large := point hint((30, 0))
  c_one := point hint((10, 0))
  c_other := point hint((-20, 1))
}
//// t angle(30deg, about: std.z) std.x    // or directed: the turn about std.z, one root
//// each first
use std
s := axis hint(dir: (0.8, 0.1, 0.5))
p := point hint((3, 1, 2))
x_axis := axis hint(dir: (0.9, 0.1, 0))
l1 := point hint((1, 2, 3))
l2 := point hint((5, 2, 4))
l := line(l1, l2)
//// n perpendicular a
use std
//// cyl.std.origin coincident piv
use std
use components.cylinder
piv := point in std.front
fix((0, 0)) piv
in std.front {
  end := point hint((5, 60))
  fix((5, 60)) end
  rod := line(piv, end)
}
pin := {plane: std.front}
z := 80mm
D := 90mm
//// g := Gear(teeth: 24)
use std
use std.place (raised, seats)
component Gear(teeth: Int) {
  c := point in std.top
  fix((0, 0)) c
  claim teeth >= 5
}
//// rails := [{x: 40mm, y: 0mm, a: 180deg}, {x: 0mm, y: 30mm, a: 270deg}]
use std
use std.place (seats)
component Rail() {
  c := point in std.side
  fix((0, 0)) c
}
o := point in std.top
fix((0, 0)) o
//// l tangent foot
use std
ax := axis
fix(dir == (0, 0, 1), origin == (0, 0, 0)) ax
l1 := point hint((4, 0, 0))
l2 := point hint((4, 9, 1))
l := line(l1, l2)
//// panel := solid({ p | some h: p in sec at(along: n) h; p in head; p not in foot })
use std
use std.sets
use std.shapes
in std.side {
  eave := point
  ridge := point hint((100, 60))
  fix((0, 0)) eave
  fix((100, 60)) ridge
  slope := line(eave, ridge)
}
in std.front {
  k := std.shapes.CenteredRectangle(std.origin, w: 80, h: 10)
  sec := face(k.loop)
}
//// sink cut strap
use std
use std.solids (cut)
up := axis hint(dir: (0, 0, 1), origin: (3, 2, 0))
fix(dir == (0, 0, 1), origin == (3, 2, 0)) up
in std.top {
  c := point
  fix((0, 0)) c
  k := circle(center: c) hint(r: 20)
  radius(20) k
}
strap := solid(std.solids.Prism(face(k), from: 0, to: 33))
//// same := solid(slab)
use std
use std.shapes
n := axis
fix(dir == (0, -1, 0), origin == (0, 0, 0)) n
in std.front {
  o := point
  fix((0, 0)) o
  k := std.shapes.CenteredRectangle(o, w: 60, h: 40)
  sec := face(k.loop)
}
//// hand := solid({ p | some t in (0deg, 90deg): p in sec at(under: ax) t })
use std
use std.shapes
use std.motion (turns)
in std.front {
  o := point
  fix((60, 0)) o
  k := std.shapes.CenteredRectangle(o, w: 20, h: 40)
  sec := face(k.loop)
  a := point
  b := point hint((0, 30))
  fix((0, 0)) a
  fix((0, 30)) b
  ax := line(a, b)
}
//// component Space() {
use std
use std.shapes
use std.motion (screws)
//// here
s := Space()
//// …
in std.top {
  c := point
  fix((20, 0)) c
  sq := std.shapes.CenteredRectangle(c, w: 6, h: 6)
}
in std.front {
  a := point
  b := point hint((0, 30))
  fix((0, 0)) a
  fix((0, 30)) b
  spindle := line(a, b)
}
//// loft := solid({ p | some q in square, r in octagon: p in std.sets.Segment(q, r) })   // joins nest
use std
use std.shapes
a := point hint((0, 0, 0))
b := point hint((10, 0, 0))
c := point hint((5, 8, 0))
d := point hint((5, 3, 9))
s0 := point hint((0, 0, 0))
s1 := point hint((10, 0, 0))
s2 := point hint((0, 10, 0))
s3 := point hint((10, 10, 0))
apex := point hint((0, -40, 0))
in std.front {
  o := point
  k := std.shapes.CenteredRectangle(o, w: 20, h: 20)
  base := face(k.loop)
  ring 8 about o {
    w := point hint((9, 0))
    o distance(9) w
    e := line(w, next.w)
  }
  octagon := face(e)
}
//// bore cut body
use std
use std.place (horizontal, vertical)
use std.solids (cut)
in std.front {
  a := point
  b := point hint((60, 0))
  c := point hint((60, 40))
  d := point hint((0, 40))
  fix((0, 0)) a
  loop := horizontal (ab := line(a, b)) -> vertical (bc := line(b, c)) ->
          horizontal (cd := line(c, d)) -> vertical (da := line(d, a)) -> close
  sec := face(loop)
  length(60) ab
  length(40) bc
//// here
}
//// peg[i] union pegs
use std
use std.solids (union)
in std.front {
//// here
}
//// …
c := point hint((20, 0))
std.origin distance(20) c
hole := circle(center: c)
radius(3) hole
//// boss union body
use std
use std.solids (cut, union)
in std.front {
  o := point
  fix((0, 0)) o
  k := circle(center: o) hint(r: 40)
  rim := circle(center: o) hint(r: 20)
  stud := circle(center: o) hint(r: 8)
  radius(40) k
  radius(20) rim
  radius(8) stud
  sec := face(k)
  rim_f := face(rim)
  stud_f := face(stud)
}
//// big := std.sets.Ball(c, r: 5)
use std
c := point
fix((0, 0, 0)) c
up := axis
fix(dir == (0, 0, 1), origin == (0, 0, 0)) up
top := point
fix((0, 0, 20)) top
lid := std.sets.HalfSpace(top, std.z, d: 0mm)
//// b := Holder() in f                        // on f's origin and axes, moving as f does
use std
use bracket
side := plane(u: std.y, v: std.z)
fix(origin == (0, 0, 0)) side
f := frame
fix(dir == (1, 0, 0)) f.u
fix(dir == (0, 1, 0)) f.v
fix(origin == (90, 0, 0)) f
//// wall round(r: 1mm) part                                      // its rims
use std
use std.rounds (round)
use bracket
//// // the hole filled: outside the wall's side, within the two ends'
use std
use std.solids (cut, union)
use bracket
part := solid(bracket)
p := point
fix((26mm, 15mm, 10mm)) p
on := point
fix((2mm, 2mm, 20mm)) on
wall := { a | a in part.faces; p in a }
top := { a | a in part.faces; on in a }
ends := { a | a in part.faces; a perpendicular std.z }
sides := { a | a in part.faces; a not in wall; a not in ends }
//// panel := std.panels.Developable(lower, upper)                     // the set: what the panel is
in std.top {
  o := point
  fix((0, 0)) o
  lower := circle(center: o) hint(r: 50)
  radius(50mm) lower
}
top_p := std.top at(along: std.z) 100mm
in top_p {
  q := point
  fix((0, 0)) q
  upper := circle(center: q) hint(r: 30)
  radius(30mm) upper
}
s := point hint((50, 0, 0))
fix((50, 0, 0)) s
blank := std.top at(along: std.x) 400mm
in blank {
  corner := point
  fix((0, 0)) corner
  far := point
  fix((10, 0)) far
  edge := line(corner, far)
}
//// disc := solid(std.solids.Prism(face(rim), from: -5mm, to: 0mm)) of steel
use std
use std.solids
//// iron := material(E: 110GPa, nu: 0.26, tension: 200MPa, compression: 700MPa, fails: mohr)
//// b0 := solid(std.solids.Prism(f0, from: -20, to: 0))
use std
use std.solids
use std.shapes
in std.top {
  o := point
  fix((10, 10)) o
  k := std.shapes.CenteredRectangle(o, w: 60, h: 40)
  f0 := face(k.loop)
}
//// q in boundary(body.sec.bc.side)              // on the wall the section's edge bc sweeps
use std
use std.shapes
use std.stations
component Section(c: point, size: Length) gives (profile: face) {
  outer := std.shapes.CenteredRectangle(c, w: size, h: size)
  profile := face(outer.loop)
}
component Reducer(g: line, up: axis, s: Scalar) gives (sec: group) {
  st := std.stations.On(g, up: up, s: s)
  sec := Section(st.n.origin, size: 24mm - 12mm * s) in st.n
}
in std.top {
  entry := point
  exit := point hint((0mm, 40mm))
  fix((0, 0)) entry
  fix((0mm, 40mm)) exit
  guide := line(entry, exit)
}
param s: Scalar over (0, 1)
body := solid({ p | some s: p in Reducer(guide, std.z).sec.profile at s })
v1 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (0, 40, 0))
//// v1 tangent(at: v1.origin) boundary(body.sec.bc.side)
use std
use std.shapes
use std.stations
component Section(c: point, size: Length) gives (profile: face) {
  outer := std.shapes.CenteredRectangle(c, w: size, h: size)
  profile := face(outer.loop)
}
component Reducer(g: line, up: axis, s: Scalar) gives (sec: group) {
  st := std.stations.On(g, up: up, s: s)
  sec := Section(st.n.origin, size: 24mm - 12mm * s) in st.n
}
in std.top {
  entry := point
  exit := point hint((0mm, 40mm))
  fix((0, 0)) entry
  fix((0mm, 40mm)) exit
  guide := line(entry, exit)
}
param s: Scalar over (0, 1)
body := solid({ p | some s: p in Reducer(guide, std.z).sec.profile at s })
v1 := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (12, 20, 3))
//// q := point hint((41mm, 35mm, 0mm))           // beside the third
use std
use std.place (horizontal, vertical)
use std.stations
use std.shapes
component Tube(g: path, up: axis, r: Length, s: Scalar) gives (f: face) {
  st := std.stations.On(g, up: up, s: s)
  k := std.shapes.CenteredRectangle(st.n.origin, w: 2 * r, h: r) in st.n
  f := face(k.loop)
}
in std.top {
  a := point
  b := point hint((20, 0))
  c1 := point hint((20, 25))
  d := point hint((45, 25))
  e := point hint((45, 45))
  c2 := point hint((20, 45))
  f := point hint((20, 70))
  g := point hint((0, 70))
  fix((0mm, 0mm)) a
  route := horizontal (l0 := line(a, b)) -> tangent (k1 := arc(center: c1)) ->
    tangent vertical (l2 := line(d, e)) -> tangent (k3 := arc(center: c2)) ->
    tangent horizontal (l4 := line(f, g))
  length(20mm) l0
  length(20mm) l2
  length(20mm) l4
  radius(25mm) k1
  radius(25mm) k3
}
param s: Scalar over (0, 5)
pipe := solid({ p | some s: p in Tube(route, std.z, r: 4mm).f at s })
//// score in plate.far                            // a mark on the part: it goes with it
use std
use std.shapes
use std.solids
in std.front {
  o := point
  fix((0, 0)) o
  k := std.shapes.CenteredRectangle(o, w: 60, h: 40)
  m := point hint((-20, 5))
  e := point hint((20, 5))
  fix((-20, 5)) m
  fix((20, 5)) e
  score := line(m, e)
}
sec := face(k.loop)
plate := solid(std.solids.Prism(sec, from: 0, to: 5))
//// block.near round(r: 2mm) block       // every edge where the near face meets another of block's
use std
use std.shapes
use std.solids (cut, union)
use std.rounds (round, chamfer)
in std.front {
  o := point
  fix((0, 0)) o
  k := std.shapes.CenteredRectangle(o, w: 60, h: 40)
  outline := face(k.loop)
  i := std.shapes.CenteredRectangle(o, w: 30, h: 20)
  mid := face(i.loop)
}
slab := solid(std.solids.Prism(outline, from: -12, to: 0))
pocket := solid(std.solids.Prism(mid, from: -5, to: 0))
dish := solid(slab)
pocket cut dish
plate := solid(std.solids.Prism(outline, from: -12, to: 0))
boss := solid(std.solids.Prism(mid, from: -2, to: 8))
pad := solid(plate)
boss union pad
//// round(r: 5mm) sides
use std
use std.solids
use std.shapes
use std.rounds (round, chamfer)
in std.top {
  o := point
  fix((0, 0)) o
  k := std.shapes.CenteredRectangle(o, w: 60, h: 40)
}
box := solid(std.solids.Prism(face(k.loop), from: 0, to: 20))
//// round(r: 1.5mm) whole                    // every edge: the side's round goes round the step's fill
use std
use std.shapes
use std.solids (cut, union)
use std.rounds (round)
in std.top {
  o := point
  fix((0, 0)) o
  k := std.shapes.CenteredRectangle(o, w: 100, h: 60)
  c1 := point
  fix((50, 0)) c1
  k1 := std.shapes.CenteredRectangle(c1, w: 30, h: 80)
  c2 := point
  fix((5, 0)) c2
  k2 := std.shapes.CenteredRectangle(c2, w: 24, h: 24)
  c3 := point
  fix((-30, 0)) c3
  k3 := std.shapes.CenteredRectangle(c3, w: 20, h: 24)
}
stock := solid(std.solids.Prism(face(k.loop), from: 0, to: 30))
step := solid(std.solids.Prism(face(k1.loop), from: 20, to: 40))
pocket := solid(std.solids.Prism(face(k2.loop), from: 20, to: 40))
boss := solid(std.solids.Prism(face(k3.loop), from: 25, to: 40))
part := solid(stock)
step cut part
pocket cut part
boss union part
//// tray.top shell(t: 2mm) tray      // hollowed to walls 2 thick, open through the top
use std
use std.solids
use std.rounds (shell)
in std.front {
  a := point
  b := point hint((60, 0))
  c := point hint((60, 20))
  d := point hint((0, 20))
  fix((0, 0)) a
  fix((60, 0)) b
  fix((60, 20)) c
  fix((0, 20)) d
  bottom := line(a, b)
  right := line(b, c)
  top := line(c, d)
  left := line(d, a)
  sec := face(bottom, right, top, left)
}
tray := solid(std.solids.Prism(sec, from: -40, to: 0))
float := solid(std.solids.Prism(sec, from: -40, to: 0))
//// tip.part.block.south round(r: 8mm) tip.part.block.east   // and rounded anew
unit mm
use std
use std.solids
use std.rounds (round, sharp)
in std.top {
  a := point
  b := point
  c := point
  d := point
  fix((0, 0)) a
  fix((40, 0)) b
  fix((40, 30)) c
  fix((0, 30)) d
  south := line(a, b)
  east := line(b, c)
  north := line(c, d)
  west := line(d, a)
  sec := face(south, east, north, west)
}
block := solid(std.solids.Prism(sec, from: 0, to: 20))
block.south round(r: 5mm) block.east
part := solid(block)
on_blend := point
fix((40 - 5 * (1 - 1 / sqrt(2)), 5 * (1 - 1 / sqrt(2)), 10)) on_blend
//// claim mode(plate, 1) >= 120Hz          // judged, never solved for
use std
use std.place (horizontal, vertical)
use std.shapes
use std.solids
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
use std.motion
param d: Length hint(30mm)
in std.front {
  a := point
  b := point hint((100, 0))
  tip := point hint((100, 30))
  e := point hint((0, 30))
  fix((0, 0)) a
  south := line(a, b)
  east := line(b, tip)
  north := line(tip, e)
  west := line(e, a)
  horizontal south
  vertical east
  horizontal north
  vertical west
  length(100mm) south
  length(30mm) east
}
down := axis
fix(dir == (0, 0, -1), origin == (0, 0, 0)) down
plate := solid(std.solids.Prism(face(south, east, north, west), from: -10mm, to: 0mm)) of steel
//// arm := beam(span, A: b * h, Iy: h * b^3 / 12, Iz: b * h^3 / 12, J: 0.229 * h * b^3,
use std
//// water := std.sets.HalfSpace(keel, std.z, d: T)
use std
use std.solids
use std.sets
use std.shapes
use std.measures (volume, centroid, moment)
L := 200mm
B := 60mm
in std.side {
  keel := point
  fix((0, 0)) keel
  mid := point
  fix((0mm, 50mm)) mid
  k := std.shapes.CenteredRectangle(mid, w: B, h: 100mm)
}
hull := solid(std.solids.Prism(face(k.loop), from: -L / 2, to: L / 2))
c0 := point hint((-10, 0, 40))
c1 := point hint((10, 0, 40))
fix((-10mm, 0mm, 40mm)) c0
fix((10mm, 0mm, 40mm)) c1
centreline := line(c0, c1)
//// integral(density(p) over p in boat) == 1000kg / 1m^3 * integral(1 over p in immersed)
use std
use std.solids
use std.sets
use std.shapes
param T: Length hint(30mm)
oak := material(E: 10GPa, nu: 0.3, rho: 400kg / 1m^3)
in std.side {
  keel := point
  fix((0, 0)) keel
  mid := point
  fix((0mm, 50mm)) mid
  k := std.shapes.CenteredRectangle(mid, w: 60mm, h: 100mm)
}
boat := solid(std.solids.Prism(face(k.loop), from: -100mm, to: 100mm)) of oak
water := std.sets.HalfSpace(keel, std.z, d: T)
immersed := solid({ p | p in boat; p in water })
//// plane stress plate
use std
use std.solids
//// …
o := point
m := point
s := point hint((0, 10))
fix((0, 0)) o
fix((10mm, 0mm)) m
fix((0mm, 10mm)) s
e := point
c := point
d := point
fix((40mm, 0mm)) e
fix((40mm, 40mm)) c
fix((0mm, 40mm)) d
cut_x := line(m, e)
pulled := line(e, c)
side := line(c, d)
cut_y := line(d, s)
//// claim buckling(strut) >= 2.5                 // the least factor on the loads
use std
use std.solids
//// …
a := point
c := point
d := point
e := point
fix((0, 0)) a
fix((10mm, 0mm)) c
fix((10mm, 200mm)) d
fix((0mm, 200mm)) e
//// crown turns(1) crown_axis            // turns about a line, a radian a radian of the roll
use std
use std.motion (turns, screws, slides, spins)
in std.front {
  o := point
  fix((0, 0)) o
  a := point
  fix((0, 30)) a
  crown_axis := line(o, a)
  b := point
  fix((30, 0)) b
  blank_axis := line(o, b)
  c := point
  fix((30, 30)) c
  hole_axis := line(b, c)
  spindle := line(a, c)
}
//// pinion_turn rolls(at: pitch, along: std.front.normal) wheel_turn    // −R/r, from the radii
use std
use std.motion (turns, rolls)
in std.front {
  pitch := point
  fix((30, 0)) pitch
}
spindle := axis
fix(dir == (0, -1, 0), origin == (0, 0, 0)) spindle
pinion_axis := axis
fix(dir == (0, -1, 0), origin == (40, 0, 0)) pinion_axis
wheel_turn := frame
pinion_turn := frame
//// placed := tool at(under: ax) 90deg             // the tool turned so
use std
use std.solids
use std.shapes
in std.front {
  o := point
  fix((0, 0)) o
  up := point
  fix((0, 30)) up
  ax := line(o, up)
  c := point
  fix((40, 0)) c
  k := std.shapes.CenteredRectangle(c, w: 10, h: 10)
}
x := point
fix((10, 5, 5)) x
X := point hint((5, -10, 5))
tool := solid(std.solids.Prism(face(k.loop), from: -5, to: 5))
//// repeat 150 as i { course := one.body at(along: std.z) 7mm * i }   // one brick, 150 courses
use std
use std.solids
use std.shapes
component Brick() gives (body: solid) {
  o := point in std.top
  fix((0, 0)) o
  k := std.shapes.CenteredRectangle(o, w: 20, h: 10) in std.top
  body := solid(std.solids.Prism(face(k.loop), from: 0, to: 6))
}
one := Brick()
in std.front {
  x := point
  fix((5, 5)) x
  a := point
  b := point
  fix((0, 0)) a
  fix((30, 40)) b
  rafter := line(a, b)
}
//// planet spins(-3) c                                  // its axis where it is drawn, at rest
use std
use std.motion (spins)
in std.top {
  o := point
  fix((0, 0)) o
}
X := point hint((10, 17, 0))
//// n := std.front at(under: screw) 140deg          // a frame: the plane carried, origin and axes
use std
use std.solids
use std.shapes
use std.motion (screws, turns)
screw := frame
screw screws(12mm) std.z
indexing := frame
indexing turns(1) std.z
o := point in std.top
fix((0, 0)) o
k := std.shapes.CenteredRectangle(o, w: 20, h: 10) in std.top
tool := solid(std.solids.Prism(face(k.loop), from: 0, to: 6))
brick := solid(std.solids.Prism(face(k.loop), from: 0, to: 6))
x := point
fix((10, 5, 5)) x
P := point hint((4, 10, 6))
//// pinion_flank tangent(at: M) along                     // a line (or a plane) touching it there
unit mm
use std
use std.sets
use std.motion (turns)
pinion_teeth := 24
gear_teeth := 48
module := 2mm
pressure := 20deg
tilt := 5deg
cutter_radius := 40mm
rg := module * gear_teeth / 2
rp := module * pinion_teeth / 2
g0 := point hint((0, 0, 0))
g1 := point hint((0, 0, 10))
fix((0, 0, 0)) g0
fix((0mm, 0mm, 10mm)) g1
gear_ax := line(g0, g1)
p0 := point hint((0, 72, 0))
p1 := point hint((10, 72, 0))
fix((0mm, rg + rp, 0mm)) p0
fix((10mm, rg + rp, 0mm)) p1
pinion_ax := line(p0, p1)
gear_turn := frame
gear_turn turns(-pinion_teeth / gear_teeth) gear_ax
pinion_turn := frame
pinion_turn turns(1) pinion_ax
M := point hint((0, 48, 0))
fix((0mm, rg, 0mm)) M
toward := point hint((30, 48, -30))
fix((30mm, rg, -30mm)) toward
across := line(M, toward)
C := point hint((28, 48, -28))
C in across
M distance(cutter_radius) C
normal_plane := plane(u: across, v: std.y)
top := point hint((27, 58, -27))
top in normal_plane
C distance(10mm) top
mill_ax := line(C, top)
mill_ax angle(tilt) std.y
apex := point hint((35, -60, -35))
apex in mill_ax
spine := line(apex, C)
n := point hint((7, 58, -7))
normal := line(M, n)
M distance(10mm) n
normal angle(90deg - pressure) std.y
a1 := point hint((7, 48, 7))
along := line(M, a1)
M distance(10mm) a1
section := plane(u: across, v: normal)
in section {
  centre := point hint((0, 30))
  profile := circle(center: centre) hint(r: 30)
}
//// n := base at screw          // `Helix`'s station: base where the screw stands
use std
use std.motion (screws)
pitch := 20mm
turns := 1.5
s := 0.25
base := std.top at(along: std.z) 5mm
//// fix(value == r * a.value / 1rad) rack          // a length: the arc rolled off a wheel of radius r
use std
use std.motion (turns, slides)
r := 20mm
in std.front {
  o := point
  p := point
  q := point
  x := point
  fix((0, 0)) o
  fix((0, 30)) p
  fix((40, 0)) q
  fix((40, 30)) x
  l := line(o, p)
  m := line(q, x)
  path := line(o, q)
}
//// c on_u(d: r) std.front                // the front plane as the screw carries it
use std
use std.shapes
use std.place (on_u)
use std.motion (screws)
pitch := 6mm
turns := 2
r := 20mm
size := 3mm
//// component Upright(pl: plane) {
use std
use std.solids
use std.place (coords)
use std.motion (spins)
param t: Angle over (0deg, 360deg)
in std.top {
  o := point
  o coords(du: 0mm, dv: 0mm) std.top
}
//// here
//// b2 := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))         // or outside the block
use std
use std.solids
use std.place (coords)
use std.motion (spins)
param t: Angle over (0deg, 360deg)
in std.top {
  o := point
  o coords(du: 0mm, dv: 0mm) std.top
}
//// here
//// planet spins pin                                  // the carrier's pin, where the carrier stands
use std
use std.solids
use std.place (coords)
use std.motion (spins)
in std.top {
  o := point
  fix((0, 0)) o
}
//// spun := part at spin                              // `part` drawn at rest, turned on its pin
use std
use std.solids
use std.shapes
use std.motion (spins)
param t: Angle over (0deg, 360deg)
in std.top {
  o := point
  pin0 := point
  fix((0, 0)) o
  fix((20, 0)) pin0
  k := std.shapes.CenteredRectangle(pin0, w: 8, h: 6)
}
part := solid(std.solids.Prism(face(k.loop), from: 0, to: 6))
//// route := bend -> tangent line(k1, k2)             // `bend` an arc ending at `k1`
use std
use std.solids
use std.shapes
use std.stations
in std.top {
  c := point
  k0 := point hint((30, 0))
  k1 := point hint((0, 30))
  k2 := point hint((-40, 30))
  fix((0, 0)) c
  fix((30, 0)) k0
  fix((0, 30)) k1
  bend := arc(center: c, start: k0, end: k1)
}
in std.side {
  w := point
  fix((0, 0)) w
  bit := std.shapes.CenteredRectangle(w, w: 4, h: 4)
}
cutter := solid(std.solids.Prism(face(bit.loop), from: -1, to: 1))
//// roller := r0 at follower                       // where the law puts it at the held `t`
use std
use std.solids
use std.motion (slides, spins)
in std.front {
  o := point
  a := point
  r0 := point
  fix((0, 0)) o
  fix((10, 0)) a
  fix((20, 0)) r0
  stem := line(o, a)
  b0 := point
  b1 := point
  fix((20, -3)) b0
  fix((20, 3)) b1
  chord := line(b0, b1)
  half := arc(center: r0, start: b0, end: b1)
}
ball := solid(std.solids.Revolution(face(half, chord), about: chord))
cam := frame
cam spins(1) o
//// Z distance(23mm) std.origin                        // found where it has risen 3 mm
use std
use std.motion (slides, spins)
param t: Angle over (0deg, 360deg)
in std.front {
  o := point
  a := point
  r0 := point
  fix((0, 0)) o
  fix((10, 0)) a
  fix((20, 0)) r0
  stem := line(o, a)
}
follower := frame
follower slides stem
fix(value == 5mm * (1 - cos(t))) follower
cam := frame
cam spins(1) o
fix(value == t) cam
//// tube := envelope(skin over t, under: follower, seen_from: cam)
use std
use std.solids
use std.motion (slides, spins)
param t: Angle over (0deg, 360deg)
in std.front {
  o := point
  a := point
  r0 := point
  fix((0, 0)) o
  fix((10, 0)) a
  fix((20, 0)) r0
  stem := line(o, a)
}
follower := frame
follower slides stem
fix(value == 5mm * (1 - cos(t))) follower
cam := frame
cam spins(1) o
in std.front {
  lo := point hint((17, 0))
  hi := point hint((23, 0))
  lo in stem
  hi in stem
  sleeve := arc(center: r0, start: lo, end: hi)
  axle := line(lo, hi)
}
bulb := solid(std.solids.Revolution(face(sleeve, axle), about: axle))
skin := surface(bulb, sleeve)
P := point hint((23, 0, 0))
//// held := ball at(under: coupler.axes) 90deg         // at an instant: the one parameter declared here
//// here
use std
use std.place (vertical)
use std.solids
use std.shapes
use std.motion (turns)
in std.front {
  a := point
  d := point
  b := point hint((10, 0))
  c := point hint((40, 25))
  fix((0, 0)) a
  fix((40, 0)) d
  ground := line(a, d)
  crank := line(a, b)
  bar := line(b, c)
  rocker := line(d, c)
  length(10) crank
  length(35) bar
  length(25) rocker
  ground angle(t) crank
  m := point
  m midpoint bar
  lo := point hint((22, 11))
  hi := point hint((22, 14))
  chord := line(lo, hi)
  vertical chord
  m midpoint chord
  half := arc(center: m, start: lo, end: hi)
  radius(1.5) half
  roller := circle(center: m) hint(r: 1.5)
  radius(1.5) roller
}
ball := solid(std.solids.Revolution(face(half, chord), about: chord))
//// rocking := std.Turned(d, c) in std.front         // a frame on the rocker
param t: Angle over (0deg, 360deg)
use std
use std.place (vertical)
use std.solids
use std.shapes
use std.motion (turns)
in std.front {
  a := point
  d := point
  b := point hint((10, 0))
  c := point hint((40, 25))
  fix((0, 0)) a
  fix((40, 0)) d
  ground := line(a, d)
  crank := line(a, b)
  bar := line(b, c)
  rocker := line(d, c)
  length(10) crank
  length(35) bar
  length(25) rocker
  ground angle(t) crank
  m := point
  m midpoint bar
  lo := point hint((22, 11))
  hi := point hint((22, 14))
  chord := line(lo, hi)
  vertical chord
  m midpoint chord
  half := arc(center: m, start: lo, end: hi)
  radius(1.5) half
  roller := circle(center: m) hint(r: 1.5)
  radius(1.5) roller
}
ball := solid(std.solids.Revolution(face(half, chord), about: chord))
coupler := std.Turned(b, c) in std.front
//// rate(X over t) distance(v, along: l)                  // its speed along l, a length a radian
//// each first
use std
use std.motion (turns)
g0 := point
g1 := point
fix((0, 0, 0)) g0
fix((0, 0, 10)) g1
p0 := point
p1 := point
fix((0, 72, 0)) p0
fix((10, 72, 0)) p1
gear_ax := line(g0, g1)
pinion_ax := line(p0, p1)
gear_turn := frame
gear_turn turns(-0.5) gear_ax
pinion_turn := frame
pinion_turn turns(1) pinion_ax
x := point
fix((0, 48, 0)) x
X := point hint((0, 48, 0))
e0 := point
e1 := point hint((18, 40, 21))
fix((0, 40, 0)) e0
e0 distance(30) e1
l := line(e0, e1)
param v: Length
//// R in(lag == 0.07) bearing                     // the phase the gear lags 0.07° at
unit mm
use std
use std.sets
use std.motion (turns)
pinion_teeth := 24
gear_teeth := 48
module := 2mm
pressure := 20deg
tilt := 5deg
cutter_radius := 40mm
grown := 1.25
roll := 1.005
rg := module * gear_teeth / 2
rp := module * pinion_teeth / 2
g0 := point hint((0, 0, 0))
g1 := point hint((0, 0, 10))
fix((0, 0, 0)) g0
fix((0mm, 0mm, 10mm)) g1
gear_ax := line(g0, g1)
p0 := point hint((0, 72, 0))
p1 := point hint((10, 72, 0))
fix((0mm, rg + rp, 0mm)) p0
fix((10mm, rg + rp, 0mm)) p1
pinion_ax := line(p0, p1)
gear_turn := frame
gear_turn turns(-pinion_teeth / gear_teeth) gear_ax
pinion_turn := frame
pinion_turn turns(1) pinion_ax
M := point hint((0, 48, 0))
fix((0mm, rg, 0mm)) M
toward := point hint((30, 48, -30))
fix((30mm, rg, -30mm)) toward
across := line(M, toward)
C := point hint((28, 48, -28))
C in across
M distance(cutter_radius) C
normal_plane := plane(u: across, v: std.y)
top := point hint((27, 58, -27))
top in normal_plane
C distance(10mm) top
mill_ax := line(C, top)
mill_ax angle(tilt) std.y
apex := point hint((35, -96, -35))
apex in mill_ax
spine := line(apex, C)
flank := std.sets.Cone(spine, half: pressure - tilt)
M in boundary(flank)
generator := line(M, apex)
cut_apex := point hint((44, -132, -44))
cut_apex in(t == grown) generator
cut_top := point hint((44, -122, -44))
cut_spine := line(cut_apex, cut_top)
cut_spine parallel spine
cut_apex distance(10mm) cut_top
cutter := std.sets.Cone(cut_spine, half: pressure - tilt)
cutting_turn := frame
cutting_turn turns(-roll * pinion_teeth / gear_teeth) gear_ax
pinion_flank := envelope(boundary(cutter) over t in (-40deg, 40deg), under: cutting_turn,
                         seen_from: pinion_turn)
Q := point hint((0, 48, 0))
R := point hint((0, 48, 0))
//// path_q angle(2deg) std.x                              // R's phase, a cutter's number, …
unit mm
use std
use std.sets
use std.motion (turns)
pinion_teeth := 24
gear_teeth := 48
module := 2mm
pressure := 20deg
tilt := 5deg
cutter_radius := 40mm
grown := 1.25
roll := 1.005
rg := module * gear_teeth / 2
rp := module * pinion_teeth / 2
g0 := point hint((0, 0, 0))
g1 := point hint((0, 0, 10))
fix((0, 0, 0)) g0
fix((0mm, 0mm, 10mm)) g1
gear_ax := line(g0, g1)
p0 := point hint((0, 72, 0))
p1 := point hint((10, 72, 0))
fix((0mm, rg + rp, 0mm)) p0
fix((10mm, rg + rp, 0mm)) p1
pinion_ax := line(p0, p1)
gear_turn := frame
gear_turn turns(-pinion_teeth / gear_teeth) gear_ax
pinion_turn := frame
pinion_turn turns(1) pinion_ax
M := point hint((0, 48, 0))
fix((0mm, rg, 0mm)) M
toward := point hint((30, 48, -30))
fix((30mm, rg, -30mm)) toward
across := line(M, toward)
C := point hint((28, 48, -28))
C in across
M distance(cutter_radius) C
normal_plane := plane(u: across, v: std.y)
top := point hint((27, 58, -27))
top in normal_plane
C distance(10mm) top
mill_ax := line(C, top)
mill_ax angle(tilt) std.y
apex := point hint((35, -96, -35))
apex in mill_ax
spine := line(apex, C)
flank := std.sets.Cone(spine, half: pressure - tilt)
M in boundary(flank)
generator := line(M, apex)
cut_apex := point hint((44, -132, -44))
cut_apex in(t == grown) generator
cut_top := point hint((44, -122, -44))
cut_spine := line(cut_apex, cut_top)
cut_spine parallel spine
cut_apex distance(10mm) cut_top
cutter := std.sets.Cone(cut_spine, half: pressure - tilt)
cutting_turn := frame
cutting_turn turns(-roll * pinion_teeth / gear_teeth) gear_ax
pinion_flank := envelope(boundary(cutter) over t in (-40deg, 40deg), under: cutting_turn,
                         seen_from: pinion_turn)
Q := point hint((0, 48, 0))
bearing := meshing(pinion_flank, boundary(flank) over t in (-15deg, 15deg), under: gear_turn,
                   seen_from: pinion_turn)
Q in bearing
//// lengthwise := line(M, L)                              // the face mill's circle at M
use std
use std.sets
use std.motion (turns)
g0 := point hint((0, 0, 0))
g1 := point hint((0, 0, 10))
fix((0, 0, 0)) g0
fix((0mm, 0mm, 10mm)) g1
gear_ax := line(g0, g1)
p0 := point hint((0, 72, 0))
p1 := point hint((10, 72, 0))
fix((0mm, 72mm, 0mm)) p0
fix((10mm, 72mm, 0mm)) p1
pinion_ax := line(p0, p1)
gear_turn := frame
gear_turn turns(-0.5) gear_ax
pinion_turn := frame
pinion_turn turns(1) pinion_ax
M := point hint((0, 48, 0))
fix((0mm, 48mm, 0mm)) M
C := point hint((28.28, 48, -28.28))
fix((28.2842712mm, 48mm, -28.2842712mm)) C
top := point hint((27, 58, -27))
fix((27.6679mm, 57.9619mm, -27.6679mm)) top
mill_ax := line(C, top)
apex := point hint((35, -60, -35))
apex in mill_ax
spine := line(apex, C)
flank := std.sets.Cone(spine, half: 15deg)
M in boundary(flank)
L := point hint((10, 48, 10))
fix((10mm, 48mm, 10mm)) L
pinion_flank := envelope(boundary(flank) over t in (-40deg, 40deg), under: gear_turn,
                         seen_from: pinion_turn)
Q := point hint((0, 48, 0))
R := point hint((0, 48, 0))
//// left := motor.cover.Cover(boss_to: disc_face, boss_r: disc_r, spoke_phase: 0deg,
//// as in rust/examples/hub_motor/hub_motor.sv
//// right_bb := std.bearings.Held(std.bearings.b6804, ring: std.retaining.din471_20,
//// as in rust/examples/shaft_drive/drive.sv
//// pinion_flank regular(>= 0.3, by: gear_tooth.crown) pinion_blank.material
//// in the Formate pair
//// two := std.sheet.Bend(one.body, left_fold, back, front, angle: 90deg, r: 3mm, of: steel)
unit mm
use std
use std.solids
use std.place (horizontal, vertical)
use std.sheet
in std.top {
  p1 := point hint((-50, -20))
  p2 := point hint((50, -20))
  p3 := point hint((50, 20))
  p4 := point hint((-50, 20))
  outline := horizontal (front := line(p1, p2)) -> vertical (right := line(p2, p3)) ->
             horizontal (back := line(p3, p4)) -> vertical (left := line(p4, p1)) -> close
  construction diagonal := line(p1, p3)
  std.top.origin midpoint diagonal
  front distance(40mm) back
  hole := radius(4mm) circle(center: std.top.origin)
  a := point hint((28, -20))
  b := point hint((28, 20))
  c := point hint((-28, 20))
  d := point hint((-28, -20))
  a in front
  b in back
  c in back
  d in front
  right_fold := vertical line(a, b)
  left_fold := vertical line(c, d)
}
//// here
two.far_corner distance(25mm, along: two.out) p1
//// bead := std.sheet.Bead(blank, rib, depth: 2mm, punch: 2mm, die: 2mm, of: steel)
unit mm
use std
use std.solids
use std.sheet
steel := {t: 2mm, k: 0.44}
in std.top {
  p1 := fix((-60, -20)) point
  p2 := fix((60, -20)) point
  p3 := fix((60, 20)) point
  p4 := fix((-60, 20)) point
  front := line(p1, p2)
  right := line(p2, p3)
  back := line(p3, p4)
  left := line(p4, p1)
  a := fix((0, -20)) point
  b := fix((0, 20)) point
  mid := fix((0, 0)) point
  fold := line(a, b)
  ra := fix((-45, -8)) point
  rb := fix((-25, 8)) point
  rib := line(ra, rb)
}
blank := solid(std.solids.Prism(face(front, right, back, left), from: -steel.t, to: 0mm))
one := std.sheet.Bend(blank, fold, front, back, angle: 90deg, r: 3mm, of: steel)
//// here
//// up := std.sheet.Bend(blank, first, back, rim, angle: 90deg, r: 3mm, of: steel)
unit mm
use std
use std.solids
use std.place (horizontal, vertical)
use std.sheet
steel := {t: 2mm, k: 0.44}
in std.top {
  p0 := point hint((0, 0))
  p1 := point hint((20, 0))
  p2 := point hint((20, 80))
  p3 := point hint((0, 80))
  p0 coincident std.top.origin
  horizontal (tip := line(p0, p1)) -> vertical (rim := line(p1, p2)) ->
    horizontal (root := line(p2, p3)) -> vertical (back := line(p3, p0)) -> close
  length(20mm) tip
  length(80mm) rim
  a0 := point hint((0, 52))
  b0 := point hint((20, 52))
  a1 := point hint((0, 35))
  b1 := point hint((20, 35))
  a0 in back
  b0 in rim
  a1 in back
  b1 in rim
  p0 distance(52mm, along: v) a0
  p0 distance(35mm, along: v) a1
  first := horizontal line(a0, b0)
  second := horizontal line(a1, b1)
}
blank := solid(std.solids.Prism(face(tip, rim, root, back), from: -steel.t, to: 0mm))
//// here
//// use gearbox                          // gearbox.step: a housing, two bolts, an input shaft of a gear and a key
//// here
//// claim clear pump                // every two of the instance's bodies
use std
use std.solids
param t: Angle over (0deg, 90deg)
component Pump(at: point) {
  rim := radius(5mm) circle(center: at)
  body := solid(std.solids.Prism(face(rim), from: 0mm, to: 5mm))
}
in std.front {
  a := fix((0, 0)) point
  b := fix((20, 0)) point
  c := fix((40, 0)) point
  lid_r := radius(5mm) circle(center: b)
  base_r := radius(5mm) circle(center: c)
}
pump := Pump(a)
lid := solid(std.solids.Prism(face(lid_r), from: 0mm, to: 5mm))
base := solid(std.solids.Prism(face(base_r), from: 0mm, to: 5mm))
//// a distance(<= 40mm) c             // the solve finds a drawing where it holds
unit mm
use std
in std.front {
a := fix((0, 0)) point
c := point hint((50, 30))
}
//// here
