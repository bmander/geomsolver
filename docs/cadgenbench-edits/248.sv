unit mm
use std
use std.solids (cut, union)
use std.rounds (round)
use input
part := solid(input)
in std.top {
  a := point
  fix((-96.3091528886mm, 100.6324783101mm)) a
  b := point
  fix((-31.3091528886mm, 213.2157808019mm)) b
  c := point
  fix((-74.6104230777mm, 238.2157808019mm)) c
  d := point
  fix((-139.6104230779mm, 125.6324783101mm)) d
  foot := face(a, b, c, d, -> close)
}
block := solid(std.solids.Prism(foot, from: -55.5749015766mm, to: -30.5749015766mm))
block.close0 round(r: 5mm) block.close1
block.close1 round(r: 5mm) block.close2
block.close2 round(r: 5mm) block.close3
block.close3 round(r: 5mm) block.close0
// (the rim on the block its upright edges already left round, so a ball fills each corner as the file's do)
turned := solid(block)
turned.block.far round(r: 5mm) turned
turned union part
