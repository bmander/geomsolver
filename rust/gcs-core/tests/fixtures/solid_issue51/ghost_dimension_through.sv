unit mm
use std
use std.solids (cut)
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
fp := point
fix((20, 20)) fp
fc := circle(center: fp) hint(r: 2)
radius(2mm) fc
}
f := face(fc)
tool := solid(std.solids.Prism(f, from: -1mm, to: 0))
result := solid(stock)
tool cut result
