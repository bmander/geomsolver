// The same 1864 straight-line linkage as `peaucellier.sv`, proved without a curve.  There the
// pen's path is traced as a locus and two points of it are claimed level; here the pen is simply
// joined to a grounded point, and the claim is that the join is vertical.  The price is that this
// version has to be *told* where the line is, where its sibling discovers it.

use std
use std.place (horizontal, vertical)

// the three lengths the machine is built from
arm := 100       // the long arms, o–c and o–d
side := 60       // the four sides of the kite, b–c–pen–d
crank := 40      // the crank q–b, and the orbit its pin rides

// The fixed frame.  `o coincident orbit` is the theorem's whole hypothesis — the pin's
// circle passes through the centre of inversion — and it places `q` too, so no dimension between
// the pivots is ever stated.
in std.front {
  o := point
  q := point hint((crank, 0))
  datum := line(o, q)
  orbit := circle(center: q) hint(r: crank)

  horizontal datum
  radius(crank) orbit
  o coincident orbit
  fix((0, 0)) o

  // the machine itself, at one pose; the crank is the one freedom left
  b := point   hint((50.4, 38.6))
  c := point   hint((30.4, 95.2))
  d := point   hint((99.9, 4.8))
  pen := point hint((80.0, 61.4))

  swing := line(q, b)
  b coincident orbit

  oc := line(o, c)
  od := line(o, d)
  oc equal od
  o distance(arm) c

  (bc := line(b, c)) -> (cp := line(c, pen)) -> (pd := line(pen, d)) -> (db := line(d, b)) -> close
  bc equal cp equal pd equal db
  b distance(side) c

  ccw(o, b, c)                           // c left of the arm, d right,
  ccw(b, o, d)
  ccw(c, d, pen)                         // and the pen on the far side of the kite from b

  // The whole proof, in four statements.  A claim is judged on whether stating it would cost a
  // freedom, so a theorem here does not mean "the pen happens to be at 80" — it means saying so
  // takes nothing from the crank, which is to say the pen's x never changes as the crank turns.
  anchor := point
  fix((80, 0)) anchor
  rail := line(anchor, pen)
  claim vertical rail
}

// Diagnosed: dof 1, Under — the crank — and the claim a theorem.  Move the anchor and the claim
// is refuted rather than quietly passing, which is what makes it a test; but edit `arm` or `side`
// and it is refuted too, because the anchor still says 80.  The sibling that never states the
// number survives that edit, and this one does not — which is the cost of writing the answer down.
