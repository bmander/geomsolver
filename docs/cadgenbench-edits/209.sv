unit mm
use std
use std.solids (cut, union)
use input
use std.motion (slides)
part := solid(input)
// the part and itself 2.5 higher, less than it is thick (4)
lift := frame
lift slides(360mm) std.z
up := input at(under: lift) 2.5deg
up union part
