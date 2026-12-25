// NAFEMS FV2, the pin-ended double cross (#510): eight arms 5 m long and 125 mm square, joined
// rigidly at one middle, 45 degrees apart, and pinned at their far ends, vibrating in their plane.
// Its published frequencies are 11.336 Hz, 17.709 Hz seven times over, 45.345 Hz and 57.390 Hz
// seven times over, and the case is there for the repeats: an eigensolver that misses one of a
// ring of like modes skips a claim here.  Each is a beam's closed form.  Where the middle turns,
// every arm bends as if pinned at both ends, (n pi)^2; where it stands still, as if built in there
// and pinned at the other end, the roots of tan x = tanh x.  In two of each seven the middle moves
// and the arms stretch, which the published values leave out and a frame reads: 0.2% and 0.6%
// lower.
//
// A pin holds a point and leaves its turns free.  Holding each arm's line across the front keeps
// the vibration in it.  The benchmark gives no Poisson's ratio, and nothing here twists: 0.3 is
// stated because a frame's shear modulus is read of it.
unit mm
use std

R := 5000mm
w := 125mm
fv2 := material(E: 200GPa, nu: 0.3, rho: 8000kg / 1m^3)
// the benchmark's frequencies
f1 := 11.336Hz
f2 := 17.709Hz
f9 := 45.345Hz
f10 := 57.390Hz

in std.front {
  o := point
  fix((0mm, 0mm)) o
  repeat 8 as i {
    end := point hint((R * cos(45deg * i), R * sin(45deg * i)))
    arm := line(o, end)
    length(R) arm
  }
  end[0] level(v) o
  repeat 7 as i {
    arm[i] angle(45deg) arm[i + 1]
  }
}
cross := beam(arm[0], arm[1], arm[2], arm[3], arm[4], arm[5], arm[6], arm[7],
              A: w^2, Iy: w^4 / 12, Iz: w^4 / 12, J: 0.1406 * w^4) of fv2

scenario fv2_modes {
  pinned end[0]
  pinned end[1]
  pinned end[2]
  pinned end[3]
  pinned end[4]
  pinned end[5]
  pinned end[6]
  pinned end[7]
  pinned arm[0] along: std.y
  pinned arm[1] along: std.y
  pinned arm[2] along: std.y
  pinned arm[3] along: std.y
  pinned arm[4] along: std.y
  pinned arm[5] along: std.y
  pinned arm[6] along: std.y
  pinned arm[7] along: std.y
  claim mode(cross, 1) >= 0.99 * f1
  claim mode(cross, 1) <= 1.01 * f1
  claim mode(cross, 2) >= 0.99 * f2
  claim mode(cross, 2) <= 1.01 * f2
  claim mode(cross, 3) >= 0.99 * f2
  claim mode(cross, 3) <= 1.01 * f2
  claim mode(cross, 4) >= 0.99 * f2
  claim mode(cross, 4) <= 1.01 * f2
  claim mode(cross, 5) >= 0.99 * f2
  claim mode(cross, 5) <= 1.01 * f2
  claim mode(cross, 6) >= 0.99 * f2
  claim mode(cross, 6) <= 1.01 * f2
  claim mode(cross, 7) >= 0.99 * f2
  claim mode(cross, 7) <= 1.01 * f2
  claim mode(cross, 8) >= 0.99 * f2
  claim mode(cross, 8) <= 1.01 * f2
  claim mode(cross, 9) >= 0.99 * f9
  claim mode(cross, 9) <= 1.01 * f9
  claim mode(cross, 10) >= 0.99 * f10
  claim mode(cross, 10) <= 1.01 * f10
  claim mode(cross, 11) >= 0.99 * f10
  claim mode(cross, 11) <= 1.01 * f10
  claim mode(cross, 12) >= 0.99 * f10
  claim mode(cross, 12) <= 1.01 * f10
  claim mode(cross, 13) >= 0.99 * f10
  claim mode(cross, 13) <= 1.01 * f10
  claim mode(cross, 14) >= 0.99 * f10
  claim mode(cross, 14) <= 1.01 * f10
  claim mode(cross, 15) >= 0.99 * f10
  claim mode(cross, 15) <= 1.01 * f10
  claim mode(cross, 16) >= 0.99 * f10
  claim mode(cross, 16) <= 1.01 * f10
}
