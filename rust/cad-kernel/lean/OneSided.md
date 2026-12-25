# Discovering a trim event from one end

The starting observation is a single open use with its two material
visits and an outgoing tangent. An open tip is insufficient evidence
for inserting topology. The solver in `src/swept/degree/one_sided.rs`
separates finding the event from committing the resulting network.

## A contact reaches the cut of a source face

On a shared source edge whose two pcurves are opposite uses of the
same parameter cut, fix the cut coordinate. Write u for the remaining
coordinate, t for time, X(u,t) for the moving point and g(u,t) for
unnormalized normal speed. The trim solves g = 0 with one more equation.

* At the start or end of motion take h = t − t_cap.
* For an independent intersection, lift the current X onto the other
  sheet at Y. The signed normal displacement is h = N · (X − Y).
  At coincidence the derivative of N contributes zero and N annihilates
  the tangent motion of Y. The linearized row is (N · X_u, N · X_t).

The determinant is D = g_u h_t − g_t h_u. The correction satisfies

    D Δu = g_t h − h_t g
    D Δt = h_u g − g_u h

`correction` and `uniqueStep` prove elimination and uniqueness of the
linear step for an invertible pivot in a commutative ring (nonzero over a
field). `capCorrection` and `commonRoot` specialize this to a fixed
time and show invariance to a nonzero scaling of the contact jet.
They do not assert Newton convergence. The Rust solver checks residuals,
time range, the coedge parameter interval and forward motion. A small
normal speed alone cannot justify changing branches.

Only after independent discovery do we match opposite arrivals by
edge identity, chart, position, normals and times. A unique reciprocal
match and exposed intermediate stations are required. The original
face can have different parameters on the two sides of the cut.
An unmatched arrival is left open. The implementation covers straight
pcurves on opposite sides of the parameter domain.

## A trim follows a shared cap boundary

A globally seeded projection can jump across a spline knot when adjacent
spans have very different speeds. Project sections onto the outgoing
tangent, bracket the starting parameter per span and check its derivative
using the kernel's outward-rounded curve enclosure. The first recorded
station in the forward search strip on that support is a candidate.
An interior station, a sewn end, a reversed approach or a competing
trace within the position uncertainty blocks the repair.

`outside` gives the projected strip filter. `first` orders separated
error intervals. `injectiveCut` proves that a positive lower bound on
projected secant slopes gives a unique parameter per section. In Rust
the mean value theorem connects the derivative enclosure to the secant
hypothesis on a continuous piecewise smooth edge. Require the sign on
the entire proposed interval. Evaluate both incident pcurves along
the actual source edge, then check side positions, direction, exposure
and inverse depth before inserting the shared junction.

## Limits

Ordering is over the recorded candidates within the search strip.
The proofs do not establish that the tracer enumerated every obstructing
sheet. Visibility and depth tests are at reconstructed stations, not
continuous interval certificates. This pass does not insert branches
at arbitrary interior points of already sewn traces or handle all
singular contacts. It runs in the existing analytical interval closure
pass before the contact splitter. It leaves the solid validation
requirements and the caller's source tolerance unchanged.
