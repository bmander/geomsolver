// A torus tumbled through space: it turns about an upright axis beside it while being watched
// from a frame that turns about a tilted axis, and the body is everything it passes through
// between -`roll` and +`roll`. Change a number and apply (⌘↵) to watch it refine again; ⌘B shows
// it in the glass box. Keep `tube` below `ring`, so the torus has a hole.
unit mm
use std
use std.solids
use std.place (above, coords, on_u, on_v)
use std.motion (turns)

ring := 1mm        // the torus's centre circle
tube := 0.5mm      // the torus's tube
roll := 75deg      // how far it tumbles each way

// The torus: a circle turned about an upright axis `ring` away from its centre.
in std.front {
  ta := point
  tb := point
  fix((3, 1)) ta
  fix((3, 3)) tb
  taxis := line(ta, tb)
  tc := point hint((3mm + ring, 2))
  tc distance(ring, along: u) ta
  tc distance(2mm, along: v) std.front
  section_c := circle(center: tc)
  radius(tube) section_c
  construction torus := solid(std.solids.Revolution(face(section_c), about: taxis))

  // The motion: a quarter turn about an upright axis for every turn of a frame about a tilted one.
  hub := point hint((2, 0))
  hub on_u(d: 2mm) std.front
  hub_up := point hint((2, 5))
  hub_up above(d: 5mm) hub
  construction cradle := line(hub, hub_up)
}
spin := frame
spin turns(0.25) cradle
rise := axis hint(dir: (0, 1, 1))
fix(dir == (0, sqrt(0.5), sqrt(0.5))) rise
tilted := plane(u: std.x, v: rise)
fix(origin == (0, 0, 0)) tilted
in tilted {
  k0 := point hint((0, 0.7071))
  k1 := point hint((5, 0.7071))
  k0 on_v(d: 0.7071mm) tilted
  k1 coords(du: 5mm, dv: 0.7071mm) tilted
  construction kaxis := line(k0, k1)
}
observer := frame
observer turns(1) kaxis
tumbled := solid({ p | some t in (-roll, roll): p in torus at(under: spin, seen_from: observer) t })
