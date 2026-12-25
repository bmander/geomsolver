# Exposure at a continued smooth edge

The visibility question at a material join has two parts. Which sheet continues
on each side? Can another pose bury the proposed boundary? In a grazing section
the shared edge and both face roots can be closer than the uncertainty in the
source trims. A count from an indexed ray can then change with seed density.

## Material order

For an interior station on a nearly smooth edge, take the unit mean outward
normal d and a unit transverse vector w perpendicular to d and the trim tangent.
At each of x ± k e w solve the normal line from both material contacts using
the analytic contact equations and the original trim domains. Here e is the
larger of the kernel tolerance and the declared source uncertainty.

Require exactly one successful regular lift at each offset and different
material generators. Reject large normal or time changes and height errors
above e. The solver tries k = 8, 16, 32 in order. The first distinct pair
fixes the section. The transverse order must agree at every tested station.
Neither failure of a Newton solve nor a positive contact invariant establishes
exposure by itself.

## One exterior ball for three contacts

For every proposed point p (the seam and its two lifts), the inward point
p − 4e d must be strictly inside its own pose by more than e. Check the
signed distance and solid classification on the source B-rep. The outward
point p + 4e d must be clear by at least e for **every** pose.

Let H = k² e, c = x + H d, R = H − 2e. For a flat lift the squared spare
distance inside radius R − e is (k² − 7)e². For the computed points, test
the Euclidean distances directly. If each outward point lies within R − e
of c, it suffices to bound the signed source distance of the inverse orbit
of c below by R. Rigid motion preserves distances and signed distance is
1-Lipschitz. This also bounds burial of each p by 3e, tighter than the
previous 8e veto at x. An unresolved orbit fails this test.

The time search in member/runs.rs uses endpoint speed, chord sag and
supporting balls. For a positive target, face exclusion also has to reserve
that target in the margin. A pose interval disjoint from the boundary alone
could pass arbitrarily close to it.

## Scope

ExposureBall.lean verifies the scalar bounds, conditional on valid distance,
convexity, sag and Lipschitz premises. It does not verify floating-point
source queries, uniqueness of the material solves or exposure between
stations along the seam. The test is independent of the ray index for fixed
input contacts. Discovery of the original traces and visibility of other
seam kinds still use the index. No example-specific identifiers enter the
kernel.
