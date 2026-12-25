unit mm
use std
use std.solids (union)
in std.front {
stockfp0 := point
fix((0, 0)) stockfp0
stockfp1 := point
fix((10, 0)) stockfp1
stockfp2 := point
fix((10, 10)) stockfp2
stockfp3 := point
fix((0, 10)) stockfp3
}
stockf := face(stockfp0, stockfp1, stockfp2, stockfp3, -> close)
stock := solid(std.solids.Prism(stockf, from: -1mm, to: 0mm))
in std.front {
bossfp0 := point
fix((2, 2)) bossfp0
bossfp1 := point
fix((5, 2)) bossfp1
bossfp2 := point
fix((5, 5)) bossfp2
bossfp3 := point
fix((2, 5)) bossfp3
}
bossf := face(bossfp0, bossfp1, bossfp2, bossfp3, -> close)
boss := solid(std.solids.Prism(bossf, from: 1mm, to: 2mm))
result := solid(stock)
boss union result
slice := plane hint(origin: (0, -0.5mm, 0))
fix(origin == (0, -0.5mm, 0)) slice
fix(dir == (1, 0, 0)) slice.u
fix(dir == (0, 0, 1)) slice.v
