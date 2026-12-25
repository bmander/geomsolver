// A cable between two posts in space, stated as what it is: a curve 13 m long that hangs as low
// as it can. Its ends stand in space, so the curve does, and it finds the plane it hangs in: the
// upright one through both posts, where it is a catenary.
//
// The integral runs along the cable, `p.z` the height of its point. The lamp is held to the cable
// and nowhere on it: drag it along. The cord hangs from it, plumb.
unit m
use std

foot := point
head := point
fix((0, 0, 0)) foot
fix((0, 0, 5)) head
base := point
top := point
fix((6, 8, 0)) base
fix((6, 8, 7)) top
near := line(foot, head)
far := line(base, top)

cable := curve(head, top)
length(13m) cable
cable minimizes integral(p.z over p)

lamp := point hint(x: 3, y: 4, z: 1)
lamp coincident cable
shade := point hint(x: 3, y: 4, z: 0.5)
cord := line(lamp, shade)
length(0.5m) cord
cord parallel near
