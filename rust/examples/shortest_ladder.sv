unit m
use std
use std.place (horizontal, vertical)

// The shortest ladder that reaches a house over a garden wall. What is stated is the wall, where
// it stands, and that the ladder is the least that will do; its length and its lean are found.

param L: Length hint(6m)          // how long the ladder is
least L

in std.front {
  corner := point                 // where the house meets the ground
  far := point hint((5, 0))
  eaves := point hint((0, 6))
  ground := line(corner, far)
  house := line(corner, eaves)
  fix((0, 0)) corner
  horizontal ground
  vertical house
  length(5m) ground
  length(6m) house

  base := point hint((1.2, 0))
  coping := point hint((1.2, 2.4))
  wall := line(base, coping)
  base coincident ground
  vertical wall
  base distance(1.2m) corner
  length(2.4m) wall

  foot := point hint((3.6, 0))
  top := point hint((0, 3.6))
  ladder := line(foot, top)
  foot coincident ground
  top coincident house
  coping coincident ladder
  length(L) ladder

  // As it starts to slide, foot along the ground and top down the house, the ladder turns about
  // `pivot`. It is least where the coping lets it turn without growing: straight across from it.
  construction pivot := point hint((3.1, 3.9))
  construction plumb := line(foot, pivot)
  construction level := line(top, pivot)
  vertical plumb
  horizontal level
  construction reach := line(pivot, coping)
  claim reach perpendicular ladder
}
