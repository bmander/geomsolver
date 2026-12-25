unit mm
use std
use std.solids
front := plane(u: std.x, v: std.z) hint(origin: (0, 0, 0))
fix(origin == (0, 0, 0)) front
resultfp0 := point in front
fix((0, 0)) resultfp0
resultfp1 := point in front
fix((10, 0)) resultfp1
resultfp2 := point in front
fix((10, 10)) resultfp2
resultfp3 := point in front
fix((0, 10)) resultfp3
resultf := face(resultfp0, resultfp1, resultfp2, resultfp3, -> close)
result := solid(std.solids.Prism(resultf, from: -1mm, to: 0mm))
