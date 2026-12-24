// Hoberman's sphere, as three of his rings on the three planes through its middle: each ring opens
// by itself, and the hinges two of them share make the three open as one.  Every bar is drawn, so
// it is a drawing of some four hundred numbers with one freedom among them.
unit mm
use std

n := 16               // scissors round each ring, a multiple of four: the rings cross on hinges
reach := 20mm         // a bar, from its pivot to either end
bend := 360deg / n    // what each bar turns by at its pivot

// the two halves of a rigid bar, from its pivot to its hinges, bent there
first bent(arm, by) second := {
  length(arm) first
  length(arm) second
  first angle(by) second
}

// the rings, front, top and side, a scissor of each at a time
cycle n as i {
  in_at := (62mm * cos(i * bend), 62mm * sin(i * bend))
  out_at := (77mm * cos(i * bend), 77mm * sin(i * bend))
  mid_at := (68mm * cos((i + 0.5) * bend), 68mm * sin((i + 0.5) * bend))

  fi := point hint((in_at.x, in_at.y)) in std.front
  fo := point hint((out_at.x, out_at.y)) in std.front
  fm := point hint((mid_at.x, mid_at.y)) in std.front
  fi_a := line(fi, fm)
  fi_b := line(fm, next.fo)
  fi_a bent(arm: reach, by: bend) fi_b
  fo_a := line(fo, fm)
  fo_b := line(fm, next.fi)
  fo_a bent(arm: reach, by: bend) fo_b

  ti := point hint((in_at.x, in_at.y)) in std.top
  to := point hint((out_at.x, out_at.y)) in std.top
  tm := point hint((mid_at.x, mid_at.y)) in std.top
  ti_a := line(ti, tm)
  ti_b := line(tm, next.to)
  ti_a bent(arm: reach, by: bend) ti_b
  to_a := line(to, tm)
  to_b := line(tm, next.ti)
  to_a bent(arm: reach, by: bend) to_b

  si := point hint((in_at.x, in_at.y)) in std.side
  so := point hint((out_at.x, out_at.y)) in std.side
  sm := point hint((mid_at.x, mid_at.y)) in std.side
  si_a := line(si, sm)
  si_b := line(sm, next.so)
  si_a bent(arm: reach, by: bend) si_b
  so_a := line(so, sm)
  so_b := line(sm, next.si)
  so_a bent(arm: reach, by: bend) so_b
}

// where two rings cross they share the spoke's two hinges, at both ends of the common diameter:
// front and top along x, top and side along y, front and side along z
quarter := n / 4
repeat 2 as k {
  fi[2 * k * quarter] coincident ti[2 * k * quarter]
  fo[2 * k * quarter] coincident to[2 * k * quarter]
  ti[(2 * k + 1) * quarter] coincident si[2 * k * quarter]
  to[(2 * k + 1) * quarter] coincident so[2 * k * quarter]
  fi[(2 * k + 1) * quarter] coincident si[(2 * k + 1) * quarter]
  fo[(2 * k + 1) * quarter] coincident so[(2 * k + 1) * quarter]
}
