// A pocketed enclosure with four standoffs. Nested bodies preserve the order:
// hollow the shell first, then add the bosses inside the pocket.
unit mm
use std
use std.solids (cut, union)
use std.place (horizontal, vertical)
width := 72mm
height := 48mm
depth := 16mm
wall := 3mm
boss_radius := 5mm
screw_radius := 2mm
boss_height := 8mm

component Rectangle(center: point, w: Length, h: Length) gives (profile: path) {
  a := point hint((center.x - w / 2, center.y - h / 2))
  b := point hint((center.x + w / 2, center.y - h / 2))
  c := point hint((center.x + w / 2, center.y + h / 2))
  d := point hint((center.x - w / 2, center.y + h / 2))
  profile := horizontal (ab := line(a, b)) -> vertical (bc := line(b, c)) ->
            horizontal (cd := line(c, d)) -> vertical (da := line(d, a)) -> close
  length(w) ab
  length(h) bc
  diagonal := line(a, c)
  center midpoint diagonal
}
in std.front {
  outer := Rectangle(std.origin, w: width, h: height)
  inner := Rectangle(std.origin, w: width - 2 * wall, h: height - 2 * wall)
  shell := solid(std.solids.Prism(outer.profile, from: -depth, to: 0))
  pocket := solid(std.solids.Prism(inner.profile, from: -(depth - wall), to: 0))
  pocket cut shell
  body := solid(shell)

  // Boss centers follow an inset rectangle: each boss clears the pocket walls by 2mm.
  centers := Rectangle(std.origin, w: width - 2 * (wall + boss_radius + 2mm),
                                h: height - 2 * (wall + boss_radius + 2mm))
}
component Standoff(c: point, r: Length, screw_r: Length, base_depth: Length, h: Length)
    gives (boss: solid) {
  rim := circle(center: c)
  screw := circle(center: c)
  radius(r) rim
  radius(screw_r) screw
  // Annular bosses leave blind screw holes; the floor stays intact underneath.
  boss := solid(std.solids.Prism(face(rim, holes: screw), from: base_depth, to: base_depth + h))
}
// One at each corner of the inset rectangle, rather than at independently calculated coordinates.
in std.front {
  repeat e in centers.profile {
    standoff := Standoff(e.p1, r: boss_radius, screw_r: screw_radius, base_depth: -depth + wall, h: boss_height)
    standoff.boss union body
  }
}
