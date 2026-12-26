// A square lofted to a circle, 1 of 3: by place (#243, mixed kinds).  A point of a side is joined
// to the point of its arc at the same fraction, the arc's by angle.  Today's words cannot say it
// exactly inside a running section, so each side is 4 cubics here, close to it and not it.
// Closed on by quadrature: 10742.858 mm^3.  Written by a script; the numbers are its.
unit mm
use std
use std.stations
length := 30mm
end_plane := plane
fix(origin == (0mm, length, 0mm)) end_plane
fix(dir == (1, 0, 0)) end_plane.u
fix(dir == (0, 0, 1)) end_plane.v
in std.front {
  a0 := fix((-10.000000000mm, -10.000000000mm)) point
  a1 := fix((-8.333333333mm, -10.000000000mm)) point
  a2 := fix((-6.666666667mm, -10.000000000mm)) point
  a3 := fix((-5.000000000mm, -10.000000000mm)) point
  a4 := fix((-3.333333333mm, -10.000000000mm)) point
  a5 := fix((-1.666666667mm, -10.000000000mm)) point
  a6 := fix((0.000000000mm, -10.000000000mm)) point
  a7 := fix((1.666666667mm, -10.000000000mm)) point
  a8 := fix((3.333333333mm, -10.000000000mm)) point
  a9 := fix((5.000000000mm, -10.000000000mm)) point
  a10 := fix((6.666666667mm, -10.000000000mm)) point
  a11 := fix((8.333333333mm, -10.000000000mm)) point
  a12 := fix((10.000000000mm, -10.000000000mm)) point
  a13 := fix((10.000000000mm, -8.333333333mm)) point
  a14 := fix((10.000000000mm, -6.666666667mm)) point
  a15 := fix((10.000000000mm, -5.000000000mm)) point
  a16 := fix((10.000000000mm, -3.333333333mm)) point
  a17 := fix((10.000000000mm, -1.666666667mm)) point
  a18 := fix((10.000000000mm, 0.000000000mm)) point
  a19 := fix((10.000000000mm, 1.666666667mm)) point
  a20 := fix((10.000000000mm, 3.333333333mm)) point
  a21 := fix((10.000000000mm, 5.000000000mm)) point
  a22 := fix((10.000000000mm, 6.666666667mm)) point
  a23 := fix((10.000000000mm, 8.333333333mm)) point
  a24 := fix((10.000000000mm, 10.000000000mm)) point
  a25 := fix((8.333333333mm, 10.000000000mm)) point
  a26 := fix((6.666666667mm, 10.000000000mm)) point
  a27 := fix((5.000000000mm, 10.000000000mm)) point
  a28 := fix((3.333333333mm, 10.000000000mm)) point
  a29 := fix((1.666666667mm, 10.000000000mm)) point
  a30 := fix((0.000000000mm, 10.000000000mm)) point
  a31 := fix((-1.666666667mm, 10.000000000mm)) point
  a32 := fix((-3.333333333mm, 10.000000000mm)) point
  a33 := fix((-5.000000000mm, 10.000000000mm)) point
  a34 := fix((-6.666666667mm, 10.000000000mm)) point
  a35 := fix((-8.333333333mm, 10.000000000mm)) point
  a36 := fix((-10.000000000mm, 10.000000000mm)) point
  a37 := fix((-10.000000000mm, 8.333333333mm)) point
  a38 := fix((-10.000000000mm, 6.666666667mm)) point
  a39 := fix((-10.000000000mm, 5.000000000mm)) point
  a40 := fix((-10.000000000mm, 3.333333333mm)) point
  a41 := fix((-10.000000000mm, 1.666666667mm)) point
  a42 := fix((-10.000000000mm, 0.000000000mm)) point
  a43 := fix((-10.000000000mm, -1.666666667mm)) point
  a44 := fix((-10.000000000mm, -3.333333333mm)) point
  a45 := fix((-10.000000000mm, -5.000000000mm)) point
  a46 := fix((-10.000000000mm, -6.666666667mm)) point
  a47 := fix((-10.000000000mm, -8.333333333mm)) point
}
in end_plane {
  b0 := fix((-7.071067812mm, -7.071067812mm)) point
  b1 := fix((-6.145467200mm, -7.996668424mm)) point
  b2 := fix((-5.036189804mm, -8.737863884mm)) point
  b3 := fix((-3.826834324mm, -9.238795325mm)) point
  b4 := fix((-2.617478844mm, -9.739726767mm)) point
  b5 := fix((-1.308996939mm, -10.000000000mm)) point
  b6 := fix((0.000000000mm, -10.000000000mm)) point
  b7 := fix((1.308996939mm, -10.000000000mm)) point
  b8 := fix((2.617478844mm, -9.739726767mm)) point
  b9 := fix((3.826834324mm, -9.238795325mm)) point
  b10 := fix((5.036189804mm, -8.737863884mm)) point
  b11 := fix((6.145467200mm, -7.996668424mm)) point
  b12 := fix((7.071067812mm, -7.071067812mm)) point
  b13 := fix((7.996668424mm, -6.145467200mm)) point
  b14 := fix((8.737863884mm, -5.036189804mm)) point
  b15 := fix((9.238795325mm, -3.826834324mm)) point
  b16 := fix((9.739726767mm, -2.617478844mm)) point
  b17 := fix((10.000000000mm, -1.308996939mm)) point
  b18 := fix((10.000000000mm, 0.000000000mm)) point
  b19 := fix((10.000000000mm, 1.308996939mm)) point
  b20 := fix((9.739726767mm, 2.617478844mm)) point
  b21 := fix((9.238795325mm, 3.826834324mm)) point
  b22 := fix((8.737863884mm, 5.036189804mm)) point
  b23 := fix((7.996668424mm, 6.145467200mm)) point
  b24 := fix((7.071067812mm, 7.071067812mm)) point
  b25 := fix((6.145467200mm, 7.996668424mm)) point
  b26 := fix((5.036189804mm, 8.737863884mm)) point
  b27 := fix((3.826834324mm, 9.238795325mm)) point
  b28 := fix((2.617478844mm, 9.739726767mm)) point
  b29 := fix((1.308996939mm, 10.000000000mm)) point
  b30 := fix((0.000000000mm, 10.000000000mm)) point
  b31 := fix((-1.308996939mm, 10.000000000mm)) point
  b32 := fix((-2.617478844mm, 9.739726767mm)) point
  b33 := fix((-3.826834324mm, 9.238795325mm)) point
  b34 := fix((-5.036189804mm, 8.737863884mm)) point
  b35 := fix((-6.145467200mm, 7.996668424mm)) point
  b36 := fix((-7.071067812mm, 7.071067812mm)) point
  b37 := fix((-7.996668424mm, 6.145467200mm)) point
  b38 := fix((-8.737863884mm, 5.036189804mm)) point
  b39 := fix((-9.238795325mm, 3.826834324mm)) point
  b40 := fix((-9.739726767mm, 2.617478844mm)) point
  b41 := fix((-10.000000000mm, 1.308996939mm)) point
  b42 := fix((-10.000000000mm, 0.000000000mm)) point
  b43 := fix((-10.000000000mm, -1.308996939mm)) point
  b44 := fix((-9.739726767mm, -2.617478844mm)) point
  b45 := fix((-9.238795325mm, -3.826834324mm)) point
  b46 := fix((-8.737863884mm, -5.036189804mm)) point
  b47 := fix((-7.996668424mm, -6.145467200mm)) point
}
r0 := line(a0, b0)
r1 := line(a1, b1)
r2 := line(a2, b2)
r3 := line(a3, b3)
r4 := line(a4, b4)
r5 := line(a5, b5)
r6 := line(a6, b6)
r7 := line(a7, b7)
r8 := line(a8, b8)
r9 := line(a9, b9)
r10 := line(a10, b10)
r11 := line(a11, b11)
r12 := line(a12, b12)
r13 := line(a13, b13)
r14 := line(a14, b14)
r15 := line(a15, b15)
r16 := line(a16, b16)
r17 := line(a17, b17)
r18 := line(a18, b18)
r19 := line(a19, b19)
r20 := line(a20, b20)
r21 := line(a21, b21)
r22 := line(a22, b22)
r23 := line(a23, b23)
r24 := line(a24, b24)
r25 := line(a25, b25)
r26 := line(a26, b26)
r27 := line(a27, b27)
r28 := line(a28, b28)
r29 := line(a29, b29)
r30 := line(a30, b30)
r31 := line(a31, b31)
r32 := line(a32, b32)
r33 := line(a33, b33)
r34 := line(a34, b34)
r35 := line(a35, b35)
r36 := line(a36, b36)
r37 := line(a37, b37)
r38 := line(a38, b38)
r39 := line(a39, b39)
r40 := line(a40, b40)
r41 := line(a41, b41)
r42 := line(a42, b42)
r43 := line(a43, b43)
r44 := line(a44, b44)
r45 := line(a45, b45)
r46 := line(a46, b46)
r47 := line(a47, b47)
component Section(r0: line, r1: line, r2: line, r3: line, r4: line, r5: line, r6: line, r7: line, r8: line, r9: line, r10: line, r11: line, r12: line, r13: line, r14: line, r15: line, r16: line, r17: line, r18: line, r19: line, r20: line, r21: line, r22: line, r23: line, r24: line, r25: line, r26: line, r27: line, r28: line, r29: line, r30: line, r31: line, r32: line, r33: line, r34: line, r35: line, r36: line, r37: line, r38: line, r39: line, r40: line, r41: line, r42: line, r43: line, r44: line, r45: line, r46: line, r47: line, s: Scalar) {
  st := std.stations.Across(r0, r12, r24, s: s)
  c0 := point in st.n
  c0 coincident r0
  c1 := point in st.n
  c1 coincident r1
  c2 := point in st.n
  c2 coincident r2
  c3 := point in st.n
  c3 coincident r3
  c4 := point in st.n
  c4 coincident r4
  c5 := point in st.n
  c5 coincident r5
  c6 := point in st.n
  c6 coincident r6
  c7 := point in st.n
  c7 coincident r7
  c8 := point in st.n
  c8 coincident r8
  c9 := point in st.n
  c9 coincident r9
  c10 := point in st.n
  c10 coincident r10
  c11 := point in st.n
  c11 coincident r11
  c12 := point in st.n
  c12 coincident r12
  c13 := point in st.n
  c13 coincident r13
  c14 := point in st.n
  c14 coincident r14
  c15 := point in st.n
  c15 coincident r15
  c16 := point in st.n
  c16 coincident r16
  c17 := point in st.n
  c17 coincident r17
  c18 := point in st.n
  c18 coincident r18
  c19 := point in st.n
  c19 coincident r19
  c20 := point in st.n
  c20 coincident r20
  c21 := point in st.n
  c21 coincident r21
  c22 := point in st.n
  c22 coincident r22
  c23 := point in st.n
  c23 coincident r23
  c24 := point in st.n
  c24 coincident r24
  c25 := point in st.n
  c25 coincident r25
  c26 := point in st.n
  c26 coincident r26
  c27 := point in st.n
  c27 coincident r27
  c28 := point in st.n
  c28 coincident r28
  c29 := point in st.n
  c29 coincident r29
  c30 := point in st.n
  c30 coincident r30
  c31 := point in st.n
  c31 coincident r31
  c32 := point in st.n
  c32 coincident r32
  c33 := point in st.n
  c33 coincident r33
  c34 := point in st.n
  c34 coincident r34
  c35 := point in st.n
  c35 coincident r35
  c36 := point in st.n
  c36 coincident r36
  c37 := point in st.n
  c37 coincident r37
  c38 := point in st.n
  c38 coincident r38
  c39 := point in st.n
  c39 coincident r39
  c40 := point in st.n
  c40 coincident r40
  c41 := point in st.n
  c41 coincident r41
  c42 := point in st.n
  c42 coincident r42
  c43 := point in st.n
  c43 coincident r43
  c44 := point in st.n
  c44 coincident r44
  c45 := point in st.n
  c45 coincident r45
  c46 := point in st.n
  c46 coincident r46
  c47 := point in st.n
  c47 coincident r47
  k0 := spline(c0, c1, c2, c3)
  k1 := spline(c3, c4, c5, c6)
  k2 := spline(c6, c7, c8, c9)
  k3 := spline(c9, c10, c11, c12)
  k4 := spline(c12, c13, c14, c15)
  k5 := spline(c15, c16, c17, c18)
  k6 := spline(c18, c19, c20, c21)
  k7 := spline(c21, c22, c23, c24)
  k8 := spline(c24, c25, c26, c27)
  k9 := spline(c27, c28, c29, c30)
  k10 := spline(c30, c31, c32, c33)
  k11 := spline(c33, c34, c35, c36)
  k12 := spline(c36, c37, c38, c39)
  k13 := spline(c39, c40, c41, c42)
  k14 := spline(c42, c43, c44, c45)
  k15 := spline(c45, c46, c47, c0)
  f := face(k0, k1, k2, k3, k4, k5, k6, k7, k8, k9, k10, k11, k12, k13, k14, k15)
}
param s: Scalar over (0, 1)
body := solid({ p | some s: p in Section(r0, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12, r13, r14, r15, r16, r17, r18, r19, r20, r21, r22, r23, r24, r25, r26, r27, r28, r29, r30, r31, r32, r33, r34, r35, r36, r37, r38, r39, r40, r41, r42, r43, r44, r45, r46, r47).f at s })
