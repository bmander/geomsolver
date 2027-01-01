// The housing as the foundry makes it: the casting before it is machined and, beside it, its cores.
// The main core's box opens along the axle.  The gallery's and the sump way's have boxes of their
// own, opening up and down, and are set into it before the mould is closed.
unit mm
use std
use std.solids
use differential.housing (Housing)

construction housing := Housing()
rough := solid(housing.cast)
construction gallery := housing.loose.gallery at(along: std.z) 260mm
construction sump_way := housing.loose.sump_way at(along: std.z) 260mm
gallery_core := solid(gallery)
sump_core := solid(sump_way)
