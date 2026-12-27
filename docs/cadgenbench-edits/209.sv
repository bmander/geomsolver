unit mm
use std
use input
use std.motion (slides)
lift := frame
lift slides(360mm) std.z
thick := solid({ p | some t in (0deg, 2.5deg): p in input at(under: lift) t })
