// #3DBenchy's hull, faired from its waterlines: six horizontal sketches, each the port side's
// control curve at its height (the keel's at z = 0 and the sheer's at 30 are the hull's own edges,
// the four between them the net's) and its mirror about the centreline. Each side is the sheet
// faired up through its six curves, and at each height the hull's level is bounded by the sides'
// curves there and the transom between them.
unit mm
use std
use std.rounds (round)
use std.solids (cut, union, common)

// a waterline sketch at height `z`: its port poles from the transom to the stem, and their mirror
// images about the centreline
component Waterline(z: Length, x0: Length, y0: Length, x1: Length, y1: Length, x2: Length, y2: Length, x3: Length, y3: Length, x4: Length, y4: Length, x5: Length, y5: Length, x6: Length, y6: Length, x7: Length, y7: Length, x8: Length, y8: Length, x9: Length, y9: Length, x10: Length, y10: Length, x11: Length, y11: Length) {
  n := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
  n.u parallel(sense: same) std.x
  n.v parallel(sense: same) std.y
  fix(origin == (0mm, 0mm, z)) n
  in n {
    c0 := point
    c1 := point
    fix((0mm, 0mm)) c0
    fix((10mm, 0mm)) c1
    construction centre := line(c0, c1)
    k0 := point
    fix((x0, y0)) k0
    k1 := point
    fix((x1, y1)) k1
    k2 := point
    fix((x2, y2)) k2
    k3 := point
    fix((x3, y3)) k3
    k4 := point
    fix((x4, y4)) k4
    k5 := point
    fix((x5, y5)) k5
    k6 := point
    fix((x6, y6)) k6
    k7 := point
    fix((x7, y7)) k7
    k8 := point
    fix((x8, y8)) k8
    k9 := point
    fix((x9, y9)) k9
    k10 := point
    fix((x10, y10)) k10
    k11 := point
    fix((x11, y11)) k11
    s0 := point
    k0 symmetry(centre) s0
    s1 := point
    k1 symmetry(centre) s1
    s2 := point
    k2 symmetry(centre) s2
    s3 := point
    k3 symmetry(centre) s3
    s4 := point
    k4 symmetry(centre) s4
    s5 := point
    k5 symmetry(centre) s5
    s6 := point
    k6 symmetry(centre) s6
    s7 := point
    k7 symmetry(centre) s7
    s8 := point
    k8 symmetry(centre) s8
    s9 := point
    k9 symmetry(centre) s9
    s10 := point
    k10 symmetry(centre) s10
    port := spline(k0, k1, k2, k3, k4, k5, k6, k7, k8, k9, k10, k11) knots [0, 0, 0, 0, 0.5052094581, 0.5052094581, 0.6289070935, 0.6289070935, 0.752604729, 0.752604729, 0.8763023645, 0.8763023645, 1, 1, 1, 1]
    starboard := spline(s0, s1, s2, s3, s4, s5, s6, s7, s8, s9, s10, k11) knots [0, 0, 0, 0, 0.5052094581, 0.5052094581, 0.6289070935, 0.6289070935, 0.752604729, 0.752604729, 0.8763023645, 0.8763023645, 1, 1, 1, 1]
  }
}

// the hull's level at v: the plane through the transom's port rail there, bounded by the port
// side, the starboard side and the transom
keel := Waterline(z: 0mm, x0: -25mm, y0: 6.5mm, x1: -16.6667mm, y1: 7mm, x2: -6.9503mm, y2: 7.583mm, x3: 1.7017mm, y3: 8.1021mm, x4: 3.2739mm, y4: 7.9057mm, x5: 6.123mm, y5: 7.1416mm, x6: 7.4037mm, y6: 6.5734mm, x7: 9.7103mm, y7: 5.1657mm, x8: 10.7385mm, y8: 4.3248mm, x9: 12.5589mm, y9: 2.3759mm, x10: 13.3526mm, y10: 1.2664mm, x11: 14mm, y11: 0mm)
chine := Waterline(z: 3.3126mm, x0: -26.5778mm, y0: 8.1974mm, x1: -18.0325mm, y1: 8.9167mm, x2: -9.028mm, y2: 9.6452mm, x3: 1.0378mm, y3: 10.5289mm, x4: 3.0053mm, y4: 10.3968mm, x5: 6.7751mm, y5: 9.5913mm, x6: 8.5783mm, y6: 8.9173mm, x7: 11.9032mm, y7: 7.0927mm, x8: 13.4249mm, y8: 5.9417mm, x9: 16.0795mm, y9: 3.2432mm, x10: 17.2123mm, y10: 1.6959mm, x11: 18.1032mm, y11: 0mm)
bilge := Waterline(z: 9.8611mm, x0: -29.6968mm, y0: 11.553mm, x1: -20.7326mm, y1: 12.7056mm, x2: -13.1354mm, y2: 13.7218mm, x3: -0.2746mm, y3: 15.3264mm, x4: 2.4744mm, y4: 15.3214mm, x5: 8.064mm, y5: 14.4341mm, x6: 10.9001mm, y6: 13.5508mm, x7: 16.238mm, y7: 10.902mm, x8: 18.7355mm, y8: 9.138mm, x9: 23.0391mm, y9: 4.9578mm, x10: 24.8424mm, y10: 2.5449mm, x11: 26.2144mm, y11: 0mm)
waist := Waterline(z: 19.9995mm, x0: -30.0748mm, y0: 13.1068mm, x1: -19.3327mm, y1: 13.9865mm, x2: -9.056mm, y2: 14.8302mm, x3: 4.8956mm, y3: 15.9701mm, x4: 7.7345mm, y4: 15.8089mm, x5: 13.3223mm, y5: 14.6503mm, x6: 16.0694mm, y6: 13.6522mm, x7: 21.1789mm, y7: 10.875mm, x8: 23.5392mm, y8: 9.0965mm, x9: 27.6261mm, y9: 4.9346mm, x10: 29.3513mm, y10: 2.5527mm, x11: 30.684mm, y11: 0mm)
shoulder := Waterline(z: 26.6694mm, x0: -30.0249mm, y0: 13.7025mm, x1: -19.3331mm, y1: 14.2178mm, x2: -9.1013mm, y2: 14.7116mm, x3: 4.7809mm, y3: 15.3798mm, x4: 7.5896mm, y4: 15.1603mm, x5: 13.1236mm, y5: 13.964mm, x6: 15.8475mm, y6: 12.9868mm, x7: 20.9598mm, y7: 10.3203mm, x8: 23.3467mm, y8: 8.6314mm, x9: 27.5696mm, y9: 4.6859mm, x10: 29.4046mm, y10: 2.4304mm, x11: 30.8948mm, y11: 0mm)
sheer := Waterline(z: 30mm, x0: -30mm, y0: 14mm, x1: -19.3333mm, y1: 14.3333mm, x2: -9.1239mm, y2: 14.6524mm, x3: 4.7236mm, y3: 15.0851mm, x4: 7.5173mm, y4: 14.8365mm, x5: 13.0245mm, y5: 13.6213mm, x6: 15.7367mm, y6: 12.6545mm, x7: 20.8505mm, y7: 10.0433mm, x8: 23.2506mm, y8: 8.3992mm, x9: 27.5415mm, y9: 4.5618mm, x10: 29.4311mm, y10: 2.3694mm, x11: 31mm, y11: 0mm)

// the hull's two sides: each the waterlines' curves faired up through their heights
port := spline(keel.port, chine.port, bilge.port, waist.port, shoulder.port, sheer.port) knots [0, 0, 0, 0, 0.3388552646, 0.6698607583, 1, 1, 1, 1]
starboard := spline(keel.starboard, chine.starboard, bilge.starboard, waist.starboard, shoulder.starboard, sheer.starboard) knots [0, 0, 0, 0, 0.3388552646, 0.6698607583, 1, 1, 1, 1]

// the hull's level at v: the plane through the transom's port rail there, bounded by the sides
// there and the transom
param v: Scalar over (0, 1)
lv := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
lv.u parallel(sense: same) std.x
lv.v parallel(sense: same) std.y
lv.origin coincident(t == v) port.r0
in lv {
  a := port at v
  b := starboard at v
  transom := line(b.k0, a.k0)
  f := face(a, b, transom)
}
hull := solid({ p | some v: p in f at v })
part := solid(hull)
part.hull.a round(r: 2mm) part.hull.b
part.hull.a round(r: 2mm) part.hull.transom
part.hull.b round(r: 2mm) part.hull.transom

// the sheer seen from the side: an arc of 103.08 rounded 2 into the ramp, the ramp rounded 2 into
// the bow's plane; the band's underside is all three 1.7 lower, rounded 3 and 1.5
in std.front {
  sc := point
  fix((-23.0812226811mm, 113.72480466156mm)) sc
  sl := point hint((-40, 12.0406))
  sk := point hint((4.8538, 14.5))
  sb := point hint((9.5619, 21.1638))
  sr := point hint((40, 30.2904))
  ul := point hint((-40, 10.3176))
  uk := point hint((5.8961, 13.0292))
  ub := point hint((10.6119, 19.7039))
  ur := point hint((40, 28.5156))
  ut := point hint((40, 60))
  uu := point hint((-40, 60))
  fix(x == -40mm) sl
  fix(x == 40mm) sr
  fix(x == -40mm) ul
  fix(x == 40mm) ur
  fix(y == 60mm) ut
  fix(y == 60mm) uu
  radius(103.08213815102mm) (sarc := arc(center: sc, start: sl, end: sk)) -> (j0 := round(r: 2mm))
    (sramp := line(sk, sb)) -> (j1 := round(r: 2mm)) (sbow := line(sb, sr))
  radius(103.08213815102mm + 1.7mm) (uarc := arc(center: sc, start: ul, end: uk)) -> (k0 := round(r: 3mm))
    (ramp := line(uk, ub)) -> (k1 := round(r: 1.5mm)) (bow := line(ub, ur)) ->
    (fore := line(ur, ut)) -> (roof := line(ut, uu)) -> (aft := line(uu, ul))
  vertical fore
  vertical aft
  std.x angle(54.75822523411895deg) sramp
  std.x angle(16.690810016294876deg) sbow
  std.front.origin distance(4.4026905107586mm) sramp
  std.front.origin distance(17.5259329378102mm) sbow
  ramp parallel sramp
  bow parallel sbow
  ramp distance(1.7mm) sramp
  bow distance(1.7mm) sbow
  bfore := line(ur, sr)
  baft := line(sl, ul)
  under_band := face(uarc, k0, ramp, k1, bow, fore, roof, aft)
  band_side := face(uarc, k0, ramp, k1, bow, bfore, sbow, j1, sramp, j0, sarc, baft)
}
above := solid(std.solids.Prism(under_band, from: -20mm, to: 20mm))
under := solid(part)
above cut under

// the band in plan: the transom straight across, rounded 2.12 into each side, each side an arc
// of 320.93 hollow and on, tangent, an arc of 41.01 to the bow, the two rounded 3 where they meet
in std.top {
  bc := point
  fix((-57.94942370201mm, -330.6868313859mm)) bc
  bp := point
  fix((-57.94942370201mm, 330.6868313859mm)) bp
  mc := point hint((6.2686, 25.5125))
  fix(x == 6.268561066884mm) mc
  mp := point hint((6.2686, -25.5125))
  fix(x == 6.268561066884mm) mp
  w0 := point hint((-29.1765, 11.0523))
  w1 := point hint((-29.1765, -11.0523))
  w2 := point hint((-1.0086, -14.8517))
  w3 := point hint((38.383, 0))
  w4 := point hint((-1.0086, 14.8517))
  fix(x == -29.17649931161mm) w0
  fix(x == -29.17649931161mm) w1
  plan := (stern_line := line(w0, w1)) -> round(r: 2.12mm)
    radius(320.92692986437mm) (sbig := arc(center: bc, start: w1, end: w2, sense: cw)) ->
    radius(41.01497309429mm) (smid := arc(center: mc, start: w2, end: w3)) -> round(r: 3mm)
    radius(41.01497309429mm) (pmid := arc(center: mp, start: w3, end: w4)) ->
    radius(320.92692986437mm) (pbig := arc(center: bp, start: w4, end: w0, sense: cw)) -> round(r: 2.12mm) close
  // each side's arcs tangent where they meet: the point on the line between their centres
  construction sbm := line(bc, mc)
  construction pbm := line(bp, mp)
  w2 coincident sbm
  w4 coincident pbm
}
side_prism := solid(std.solids.Prism(band_side, from: -20mm, to: 20mm))
plan_prism := solid(std.solids.Prism(plan, from: 8mm, to: 32mm))
band := solid(side_prism)
plan_prism common band

// the band's walls at the bow are the reference's: on each side and round the nose, ruled between
// an outline at 17.33 along the bow's normal and another at 16.03 — run on here to 22 and 10, the
// support's ends, in the planes square to the side view's bow
bow_t := plane(u: hint(dir: (0.9579, 0, 0.2872)), v: hint(dir: (0, 1, 0)))
bow_t.u parallel(sense: same) sbow
bow_t.v parallel(sense: same) std.y
fix(origin == (-6.3185514867mm, 0mm, 21.0731086247mm)) bow_t
in bow_t {
  ts0 := point
  fix((36.5485477242mm, -1.3547244076mm)) ts0
  ts1 := point
  fix((36.5473041058mm, -1.3565053275mm)) ts1
  ts2 := point
  fix((36.5460274201mm, -1.3583332341mm)) ts2
  ts3 := point
  fix((36.5435061666mm, -1.3619423181mm)) ts3
  ts4 := point
  fix((36.5397238208mm, -1.3673555084mm)) ts4
  ts5 := point
  fix((36.5308950901mm, -1.3799832370mm)) ts5
  ts6 := point
  fix((36.5132246064mm, -1.4052265051mm)) ts6
  ts7 := point
  fix((36.4778316024mm, -1.4556643294mm)) ts7
  ts8 := point
  fix((36.4068378562mm, -1.5563454766mm)) ts8
  ts9 := point
  fix((36.2640224785mm, -1.7569323814mm)) ts9
  ts10 := point
  fix((35.9751016349mm, -2.1550230141mm)) ts10
  ts11 := point
  fix((35.7218773566mm, -2.4910118959mm)) ts11
  ts12 := point
  fix((35.2080308000mm, -3.1560531609mm)) ts12
  ts13 := point
  fix((34.8556482289mm, -3.5902029700mm)) ts13
  ts14 := point
  fix((34.3124960833mm, -4.2277324436mm)) ts14
  ts15 := point
  fix((34.0831711934mm, -4.4905385476mm)) ts15
  ts16 := point
  fix((33.8500393491mm, -4.7497658696mm)) ts16
  ts17 := point
  fix((33.7563586018mm, -4.8533112893mm)) ts17
  ts18 := point
  fix((33.6152382356mm, -5.0083595562mm)) ts18
  ts19 := point
  fix((33.4723108039mm, -5.1625908042mm)) ts19
  ts20 := point
  fix((33.2801180757mm, -5.3674930647mm)) ts20
  ts21 := point
  fix((33.1347557825mm, -5.5206146879mm)) ts21
  ts22 := point
  fix((32.9875473416mm, -5.6728881275mm)) ts22
  ts23 := point
  fix((32.8889959461mm, -5.7742135300mm)) ts23
  ts24 := point
  fix((32.8394892384mm, -5.8248061452mm)) ts24
  ts25 := point
  fix((32.5919052415mm, -6.0762765964mm)) ts25
  ts26 := point
  fix((32.3929454585mm, -6.2734459400mm)) ts26
  ts27 := point
  fix((31.9934231874mm, -6.6600090479mm)) ts27
  ts28 := point
  fix((31.6925553927mm, -6.9440672118mm)) ts28
  ts29 := point
  fix((31.3900671050mm, -7.2195674503mm)) ts29
  ts30 := point
  fix((31.1880666623mm, -7.4013533478mm)) ts30
  ts31 := point
  fix((31.0868772186mm, -7.4913248817mm)) ts31
  ts32 := point
  fix((30.8838382182mm, -7.6697147178mm)) ts32
  ts33 := point
  fix((30.7311242474mm, -7.8022859344mm)) ts33
  ts34 := point
  fix((30.5777724077mm, -7.9330431702mm)) ts34
  ts35 := point
  fix((30.4753976851mm, -8.0198135348mm)) ts35
  ts36 := point
  fix((30.4240694256mm, -8.0630602430mm)) ts36
  ts37 := point
  fix((30.1665612957mm, -8.2787379707mm)) ts37
  ts38 := point
  fix((29.9579462914mm, -8.4493565392mm)) ts38
  ts39 := point
  fix((28.9017060064mm, -9.2925902910mm)) ts39
  ts40 := point
  fix((28.0145637952mm, -9.9355937276mm)) ts40
  ts41 := point
  fix((26.8510256195mm, -10.6961287604mm)) ts41
  ts42 := point
  fix((26.6155084427mm, -10.8459708492mm)) ts42
  ts43 := point
  fix((26.1388813727mm, -11.1411912585mm)) ts43
  ts44 := point
  fix((25.8977571864mm, -11.2865420088mm)) ts44
  ts45 := point
  fix((25.1656572026mm, -11.7154415378mm)) ts45
  ts46 := point
  fix((24.6660528511mm, -11.9919770539mm)) ts46
  ts47 := point
  fix((23.8983883067mm, -12.3915084579mm)) ts47
  ts48 := point
  fix((23.6394302209mm, -12.5221046365mm)) ts48
  ts49 := point
  fix((23.3118227299mm, -12.6820521887mm)) ts49
  ts50 := point
  fix((23.2461056438mm, -12.7138765310mm)) ts50
  ts51 := point
  fix((23.1142779095mm, -12.7771919544mm)) ts51
  ts52 := point
  fix((23.0481179225mm, -12.8087077265mm)) ts52
  ts53 := point
  fix((22.8495212475mm, -12.9025113344mm)) ts53
  ts54 := point
  fix((22.7169305402mm, -12.9640763212mm)) ts54
  ts55 := point
  fix((22.4513725419mm, -13.0852802254mm)) ts55
  ts56 := point
  fix((22.3183880825mm, -13.1449272732mm)) ts56
  ts57 := point
  fix((22.0521232162mm, -13.2622775090mm)) ts57
  ts58 := point
  fix((21.6528047143mm, -13.4351400724mm)) ts58
  ts59 := point
  fix((21.2537935952mm, -13.5986547136mm)) ts59
  ts60 := point
  fix((20.7221770591mm, -13.8086118920mm)) ts60
  ts61 := point
  fix((20.4566244825mm, -13.9096895821mm)) ts61
  ts62 := point
  fix((20.0586245825mm, -14.0553515193mm)) ts62
  ts63 := point
  fix((19.9260176999mm, -14.1029210940mm)) ts63
  ts64 := point
  fix((19.7272103322mm, -14.1728188064mm)) ts64
  ts65 := point
  fix((19.6609443607mm, -14.1958813312mm)) ts65
  ts66 := point
  fix((19.5280322527mm, -14.2416865130mm)) ts66
  ts67 := point
  fix((19.4614372446mm, -14.2644085716mm)) ts67
  ts68 := point
  fix((19.2612344147mm, -14.3320305825mm)) ts68
  ts69 := point
  fix((19.1272073403mm, -14.3763827935mm)) ts69
  ts70 := point
  fix((18.8580289672mm, -14.4636103433mm)) ts70
  ts71 := point
  fix((18.7227688719mm, -14.5065225836mm)) ts71
  ts72 := point
  fix((18.3166878469mm, -14.6325337331mm)) ts72
  ts73 := point
  fix((18.0452468246mm, -14.7130291610mm)) ts73
  ts74 := point
  fix((16.6844764857mm, -15.0980833361mm)) ts74
  ts75 := point
  fix((15.5844634784mm, -15.3504208523mm)) ts75
  ts76 := point
  fix((14.4735038837mm, -15.5486757501mm)) ts76
  tn1 := point
  fix((36.6859813158mm, -1.1579130500mm)) tn1
  tn2 := point
  fix((36.7933048973mm, -0.9429054127mm)) tn2
  tn3 := point
  fix((36.8668751515mm, -0.7128357483mm)) tn3
  tn4 := point
  fix((36.9404594169mm, -0.4827222679mm)) tn4
  tn5 := point
  fix((36.9780930126mm, -0.2441277833mm)) tn5
  tn6 := point
  fix((36.9783137152mm, -0.0021254361mm)) tn6
  tn7 := point
  fix((36.9787562160mm, 0.4830808011mm)) tn7
  tn8 := point
  fix((36.8257482066mm, 0.9577602985mm)) tn8
  tp0 := point
  fix((36.5485477242mm, 1.3547244076mm)) tp0
  tp1 := point
  fix((36.5460040107mm, 1.3583671467mm)) tp1
  tp2 := point
  fix((36.5435018531mm, 1.3619488927mm)) tp2
  tp3 := point
  fix((36.5384543164mm, 1.3691714454mm)) tp3
  tp4 := point
  fix((36.5308810323mm, 1.3800037911mm)) tp4
  tp5 := point
  fix((36.5131961814mm, 1.4052688798mm)) tp5
  tp6 := point
  fix((36.4777710539mm, 1.4557575134mm)) tp6
  tp7 := point
  fix((36.4066990384mm, 1.5565685611mm)) tp7
  tp8 := point
  fix((36.2636675084mm, 1.7575254224mm)) tp8
  tp9 := point
  fix((35.9740507843mm, 2.1567753560mm)) tp9
  tp10 := point
  fix((35.3805732182mm, 2.9445971564mm)) tp10
  tp11 := point
  fix((34.6696199607mm, 3.8204527611mm)) tp11
  tp12 := point
  fix((34.0651835849mm, 4.5119952266mm)) tp12
  tp13 := point
  fix((33.8283977948mm, 4.7747398957mm)) tp13
  tp14 := point
  fix((33.7333382948mm, 4.8795788244mm)) tp14
  tp15 := point
  fix((33.6856160258mm, 4.9318908022mm)) tp15
  tp16 := point
  fix((33.5420845064mm, 5.0882683823mm)) tp16
  tp17 := point
  fix((33.4459647323mm, 5.1917169283mm)) tp17
  tp18 := point
  fix((33.3011493224mm, 5.3456968597mm)) tp18
  tp19 := point
  fix((33.2527720116mm, 5.3968251361mm)) tp19
  tp20 := point
  fix((33.1558080788mm, 5.4986865763mm)) tp20
  tp21 := point
  fix((33.1072336878mm, 5.5494072374mm)) tp21
  tp22 := point
  fix((32.9607667713mm, 5.7014350908mm)) tp22
  tp23 := point
  fix((32.6652750289mm, 6.0045041951mm)) tp23
  tp24 := point
  fix((32.3620503969mm, 6.3045206246mm)) tp24
  tp25 := point
  fix((31.9507760806mm, 6.7016692560mm)) tp25
  tp26 := point
  fix((31.7415402372mm, 6.8987188733mm)) tp26
  tp27 := point
  fix((31.4222721417mm, 7.1920092311mm)) tp27
  tp28 := point
  fix((31.3149416677mm, 7.2893849417mm)) tp28
  tp29 := point
  fix((31.0984454604mm, 7.4833390220mm)) tp29
  tp30 := point
  fix((30.9893307783mm, 7.5798693416mm)) tp30
  tp31 := point
  fix((30.7696559741mm, 7.7717514487mm)) tp31
  tp32 := point
  fix((30.6590524678mm, 7.8671432770mm)) tp32
  tp33 := point
  fix((30.4919912543mm, 8.0093984933mm)) tp33
  tp34 := point
  fix((30.4360763027mm, 8.0567084469mm)) tp34
  tp35 := point
  fix((30.3241537398mm, 8.1507955644mm)) tp35
  tp36 := point
  fix((30.2681218096mm, 8.1975944473mm)) tp36
  tp37 := point
  fix((29.9876136652mm, 8.4303740115mm)) tp37
  tp38 := point
  fix((29.7620993043mm, 8.6127221312mm)) tp38
  tp39 := point
  fix((29.3089306187mm, 8.9698105733mm)) tp39
  tp40 := point
  fix((28.8535958065mm, 9.3192245326mm)) tp40
  tp41 := point
  fix((28.3943606073mm, 9.6540678505mm)) tp41
  tp42 := point
  fix((27.9332189959mm, 9.9817334985mm)) tp42
  tp43 := point
  fix((27.4701792385mm, 10.3022323158mm)) tp43
  tp44 := point
  fix((27.0034285005mm, 10.6085040186mm)) tp44
  tp45 := point
  fix((26.5348448286mm, 10.9076376194mm)) tp45
  tp46 := point
  fix((26.2997723694mm, 11.0538530751mm)) tp46
  tp47 := point
  fix((25.8278676582mm, 11.3392894048mm)) tp47
  tp48 := point
  fix((25.1174721173mm, 11.7570847464mm)) tp48
  tp49 := point
  fix((24.3997974279mm, 12.1441016201mm)) tp49
  tp50 := point
  fix((23.6777735112mm, 12.5110705166mm)) tp50
  tp51 := point
  fix((23.4363746213mm, 12.6300529658mm)) tp51
  tp52 := point
  fix((23.1337727491mm, 12.7746522188mm)) tp52
  tp53 := point
  fix((23.0732468576mm, 12.8033463490mm)) tp53
  tp54 := point
  fix((22.9519025862mm, 12.8604314960mm)) tp54
  tp55 := point
  fix((22.7694218377mm, 12.9456168588mm)) tp55
  tp56 := point
  fix((22.5242480850mm, 13.0574140554mm)) tp56
  tp57 := point
  fix((22.3389551649mm, 13.1399037896mm)) tp57
  tp58 := point
  fix((22.2151111953mm, 13.1945928416mm)) tp58
  tp59 := point
  fix((22.1530412113mm, 13.2217807078mm)) tp59
  tp60 := point
  fix((21.9661902830mm, 13.3029645944mm)) tp60
  tp61 := point
  fix((21.5900660959mm, 13.4637430026mm)) tp61
  tp62 := point
  fix((21.2065982968mm, 13.6196153781mm)) tp62
  tp63 := point
  fix((20.6886452478mm, 13.8228419696mm)) tp63
  tp64 := point
  fix((20.4263662076mm, 13.9222007548mm)) tp64
  tp65 := point
  fix((20.0942483895mm, 14.0433226463mm)) tp65
  tp66 := point
  fix((20.0275501428mm, 14.0674183164mm)) tp66
  tp67 := point
  fix((19.8940283796mm, 14.1151792942mm)) tp67
  tp68 := point
  fix((19.6937401746mm, 14.1861044504mm)) tp68
  tp69 := point
  fix((19.2263721009mm, 14.3466137026mm)) tp69
  tp70 := point
  fix((18.8257555948mm, 14.4757589037mm)) tp70
  tp71 := point
  fix((18.4919377361mm, 14.5788130406mm)) tp71
  tp72 := point
  fix((18.4251991764mm, 14.5991872375mm)) tp72
  tp73 := point
  fix((18.2915698093mm, 14.6395369863mm)) tp73
  tp74 := point
  fix((18.0909154548mm, 14.6994565711mm)) tp74
  tp75 := point
  fix((17.8896311330mm, 14.7575637320mm)) tp75
  tp76 := point
  fix((17.2172849923mm, 14.9472295666mm)) tp76
  tp77 := point
  fix((16.6748757386mm, 15.0858963014mm)) tp77
  tp78 := point
  fix((15.5810195117mm, 15.3371756945mm)) tp78
  tp79 := point
  fix((15.0295561998mm, 15.4497325653mm)) tp79
  tp80 := point
  fix((14.4734327473mm, 15.5488106240mm)) tp80
  // each end run on straight along its tangent, past the band's own walls aft of x = 6
  tsx1 := point
  fix((5.5858271261mm, -17.1347149325mm)) tsx1
  tsx2 := point
  fix((-3.3018496315mm, -18.7207541149mm)) tsx2
  tsx3 := point
  fix((-12.1895263891mm, -20.3067932973mm)) tsx3
  tpx1 := point
  fix((5.5754575073mm, 17.1340595632mm)) tpx1
  tpx2 := point
  fix((-3.3225177327mm, 18.7193085024mm)) tpx2
  tpx3 := point
  fix((-12.2204929727mm, 20.3045574416mm)) tpx3
  wt := spline(tsx3, tsx2, tsx1, ts76, ts75, ts74, ts73, ts72, ts71, ts70, ts69, ts68, ts67, ts66, ts65, ts64, ts63, ts62, ts61, ts60, ts59, ts58, ts57, ts56, ts55, ts54, ts53, ts52, ts51, ts50, ts49, ts48, ts47, ts46, ts45, ts44, ts43, ts42, ts41, ts40, ts39, ts38, ts37, ts36, ts35, ts34, ts33, ts32, ts31, ts30, ts29, ts28, ts27, ts26, ts25, ts24, ts23, ts22, ts21, ts20, ts19, ts18, ts17, ts16, ts15, ts14, ts13, ts12, ts11, ts10, ts9, ts8, ts7, ts6, ts5, ts4, ts3, ts2, ts1, ts0, tn1, tn2, tn3, tn4, tn5, tn6, tn7, tn8, tp0, tp1, tp2, tp3, tp4, tp5, tp6, tp7, tp8, tp9, tp10, tp11, tp12, tp13, tp14, tp15, tp16, tp17, tp18, tp19, tp20, tp21, tp22, tp23, tp24, tp25, tp26, tp27, tp28, tp29, tp30, tp31, tp32, tp33, tp34, tp35, tp36, tp37, tp38, tp39, tp40, tp41, tp42, tp43, tp44, tp45, tp46, tp47, tp48, tp49, tp50, tp51, tp52, tp53, tp54, tp55, tp56, tp57, tp58, tp59, tp60, tp61, tp62, tp63, tp64, tp65, tp66, tp67, tp68, tp69, tp70, tp71, tp72, tp73, tp74, tp75, tp76, tp77, tp78, tp79, tp80, tpx1, tpx2, tpx3) knots [-1, -1, -1, -1, 0, 0, 0, 0.125, 0.125, 0.15625, 0.15625, 0.171875, 0.171875, 0.1875, 0.1875, 0.1953125, 0.1953125, 0.203125, 0.203125, 0.21875, 0.21875, 0.25, 0.25, 0.28125, 0.296875, 0.296875, 0.3125, 0.3125, 0.328125, 0.328125, 0.3359375, 0.3359375, 0.34375, 0.34375, 0.375, 0.375, 0.4375, 0.4375, 0.46875, 0.46875, 0.5, 0.5, 0.625, 0.625, 0.65625, 0.65625, 0.6640625, 0.6640625, 0.671875, 0.6875, 0.6875, 0.703125, 0.703125, 0.71875, 0.75, 0.75, 0.78125, 0.78125, 0.7890625, 0.7890625, 0.796875, 0.8125, 0.8125, 0.828125, 0.8359375, 0.8359375, 0.84375, 0.875, 0.875, 0.9375, 0.9375, 0.96875, 0.984375, 0.9921875, 0.99609375, 0.998046875, 0.9990234375, 0.99951171875, 0.999755859375, 0.999755859375, 1, 1, 1, 1.25, 1.25, 1.25, 1.5, 1.5, 1.5, 2, 2, 2, 2.00048828125, 2.00048828125, 2.0009765625, 2.001953125, 2.00390625, 2.0078125, 2.015625, 2.03125, 2.0625, 2.125, 2.15625, 2.1640625, 2.1640625, 2.171875, 2.171875, 2.1875, 2.1875, 2.1953125, 2.1953125, 2.203125, 2.203125, 2.21875, 2.25, 2.25, 2.28125, 2.28125, 2.296875, 2.296875, 2.3125, 2.3125, 2.328125, 2.328125, 2.3359375, 2.3359375, 2.34375, 2.34375, 2.375, 2.375, 2.40625, 2.4375, 2.4375, 2.46875, 2.5, 2.5, 2.53125, 2.53125, 2.5625, 2.625, 2.625, 2.65625, 2.65625, 2.6640625, 2.6640625, 2.671875, 2.6875, 2.6953125, 2.6953125, 2.703125, 2.703125, 2.71875, 2.75, 2.75, 2.78125, 2.78125, 2.7890625, 2.7890625, 2.796875, 2.8125, 2.84375, 2.84375, 2.8515625, 2.8515625, 2.859375, 2.875, 2.875, 2.9375, 2.9375, 3, 3, 3, 4, 4, 4, 4]
}
bow_b := plane(u: hint(dir: (0.9579, 0, 0.2872)), v: hint(dir: (0, 1, 0)))
bow_b.u parallel(sense: same) sbow
bow_b.v parallel(sense: same) std.y
fix(origin == (-2.8720688576mm, 0mm, 9.5786857385mm)) bow_b
in bow_b {
  bs0 := point
  fix((36.5485477242mm, -1.3547244076mm)) bs0
  bs1 := point
  fix((36.5474544196mm, -1.3562900713mm)) bs1
  bs2 := point
  fix((36.5463941837mm, -1.3578081153mm)) bs2
  bs3 := point
  fix((36.5442407442mm, -1.3608908890mm)) bs3
  bs4 := point
  fix((36.5410101976mm, -1.3655148146mm)) bs4
  bs5 := point
  fix((36.5334695434mm, -1.3763023298mm)) bs5
  bs6 := point
  fix((36.5183773830mm, -1.3978707788mm)) bs6
  bs7 := point
  fix((36.4881496256mm, -1.4409813242mm)) bs7
  bs8 := point
  fix((36.4275201421mm, -1.5270968049mm)) bs8
  bs9 := point
  fix((36.3055637266mm, -1.6989038837mm)) bs9
  bs10 := point
  fix((36.0588516234mm, -2.0408135408mm)) bs10
  bs11 := point
  fix((35.8425642005mm, -2.3309355209mm)) bs11
  bs12 := point
  fix((35.4036345448mm, -2.9073030085mm)) bs12
  bs13 := point
  fix((35.1024954972mm, -3.2863414125mm)) bs13
  bs14 := point
  fix((34.6378396421mm, -3.8469525581mm)) bs14
  bs15 := point
  fix((34.4415247181mm, -4.0788745614mm)) bs15
  bs16 := point
  fix((34.2418239745mm, -4.3087213088mm)) bs16
  bs17 := point
  fix((34.1618649635mm, -4.4002722098mm)) bs17
  bs18 := point
  fix((34.0417413422mm, -4.5370977386mm)) bs18
  bs19 := point
  fix((33.9210709841mm, -4.6724274793mm)) bs19
  bs20 := point
  fix((33.7597063608mm, -4.8515493475mm)) bs20
  bs21 := point
  fix((33.6383304220mm, -4.9849029333mm)) bs21
  bs22 := point
  fix((33.5164438080mm, -5.1167888765mm)) bs22
  bs23 := point
  fix((33.4350745958mm, -5.2043882685mm)) bs23
  bs24 := point
  fix((33.3943592626mm, -5.2480004362mm)) bs24
  bs25 := point
  fix((33.1895143179mm, -5.4662752920mm)) bs25
  bs26 := point
  fix((33.0223173357mm, -5.6408039689mm)) bs26
  bs27 := point
  fix((32.6810854298mm, -5.9894267910mm)) bs27
  bs28 := point
  fix((32.4200573156mm, -6.2506007734mm)) bs28
  bs29 := point
  fix((32.1510667740mm, -6.5110108436mm)) bs29
  bs30 := point
  fix((31.9699453424mm, -6.6844206274mm)) bs30
  bs31 := point
  fix((31.8785163115mm, -6.7709971972mm)) bs31
  bs32 := point
  fix((31.6943671548mm, -6.9434452708mm)) bs32
  bs33 := point
  fix((31.5551923534mm, -7.0723406693mm)) bs33
  bs34 := point
  fix((31.4144054446mm, -7.2005534131mm)) bs34
  bs35 := point
  fix((31.3201872811mm, -7.2858744549mm)) bs35
  bs36 := point
  fix((31.2730090827mm, -7.3283605998mm)) bs36
  bs37 := point
  fix((31.0370282213mm, -7.5397071250mm)) bs37
  bs38 := point
  fix((30.8476967697mm, -7.7055421889mm)) bs38
  bs39 := point
  fix((29.8985793173mm, -8.5189941193mm)) bs39
  bs40 := point
  fix((29.1314458668mm, -9.1194948497mm)) bs40
  bs41 := point
  fix((28.1669449034mm, -9.8147779951mm)) bs41
  bs42 := point
  fix((27.9738398058mm, -9.9511635295mm)) bs42
  bs43 := point
  fix((27.5871325874mm, -10.2184269139mm)) bs43
  bs44 := point
  fix((27.3935613451mm, -10.3493594182mm)) bs44
  bs45 := point
  fix((26.8124440197mm, -10.7343574999mm)) bs45
  bs46 := point
  fix((26.4243826884mm, -10.9804635363mm)) bs46
  bs47 := point
  fix((25.8420593510mm, -11.3346164800mm)) bs47
  bs48 := point
  fix((25.6479388163mm, -11.4502002214mm)) bs48
  bs49 := point
  fix((25.4052928294mm, -11.5915823176mm)) bs49
  bs50 := point
  fix((25.3567642755mm, -11.6197046583mm)) bs50
  bs51 := point
  fix((25.2597102703mm, -11.6756431689mm)) bs51
  bs52 := point
  fix((25.2112345861mm, -11.7034344334mm)) bs52
  bs53 := point
  fix((25.0653335603mm, -11.7865934581mm)) bs53
  bs54 := point
  fix((24.9674718739mm, -11.8417254092mm)) bs54
  bs55 := point
  fix((24.7705457565mm, -11.9513512338mm)) bs55
  bs56 := point
  fix((24.6714986429mm, -12.0058369065mm)) bs56
  bs57 := point
  fix((24.4721154157mm, -12.1141800978mm)) bs57
  bs58 := point
  fix((24.1705798181mm, -12.2760017987mm)) bs58
  bs59 := point
  fix((23.8615682094mm, -12.4355664775mm)) bs59
  bs60 := point
  fix((23.4427418918mm, -12.6459999043mm)) bs60
  bs61 := point
  fix((23.2298617104mm, -12.7499180300mm)) bs61
  bs62 := point
  fix((22.9054163154mm, -12.9039846942mm)) bs62
  bs63 := point
  fix((22.7964059468mm, -12.9550259111mm)) bs63
  bs64 := point
  fix((22.6315753802mm, -13.0310818914mm)) bs64
  bs65 := point
  fix((22.5764346451mm, -13.0563400755mm)) bs65
  bs66 := point
  fix((22.4663642702mm, -13.1064276359mm)) bs66
  bs67 := point
  fix((22.4113544938mm, -13.1312892972mm)) bs67
  bs68 := point
  fix((22.2464025608mm, -13.2053311847mm)) bs68
  bs69 := point
  fix((22.1365393183mm, -13.2539721088mm)) bs69
  bs70 := point
  fix((21.9170304266mm, -13.3498349927mm)) bs70
  bs71 := point
  fix((21.8074945187mm, -13.3970197307mm)) bs71
  bs72 := point
  fix((21.4778169425mm, -13.5369645863mm)) bs72
  bs73 := point
  fix((21.2569275482mm, -13.6279921956mm)) bs73
  bs74 := point
  fix((20.1469405358mm, -14.0717057816mm)) bs74
  bs75 := point
  fix((19.2412214978mm, -14.3901045733mm)) bs75
  bs76 := point
  fix((18.3174217613mm, -14.6706202388mm)) bs76
  bn1 := point
  fix((36.6859813158mm, -1.1579130500mm)) bn1
  bn2 := point
  fix((36.7933048973mm, -0.9429054127mm)) bn2
  bn3 := point
  fix((36.8668751515mm, -0.7128357483mm)) bn3
  bn4 := point
  fix((36.9404594169mm, -0.4827222679mm)) bn4
  bn5 := point
  fix((36.9780930126mm, -0.2441277833mm)) bn5
  bn6 := point
  fix((36.9783137152mm, -0.0021254361mm)) bn6
  bn7 := point
  fix((36.9787562161mm, 0.4830808011mm)) bn7
  bn8 := point
  fix((36.8257482065mm, 0.9577602985mm)) bn8
  bp0 := point
  fix((36.5485477242mm, 1.3547244076mm)) bp0
  bp1 := point
  fix((36.5464306635mm, 1.3577561038mm)) bp1
  bp2 := point
  fix((36.5442469896mm, 1.3608822212mm)) bp2
  bp3 := point
  fix((36.5399444253mm, 1.3670395338mm)) bp3
  bp4 := point
  fix((36.5334892402mm, 1.3762742980mm)) bp4
  bp5 := point
  fix((36.5184177722mm, 1.3978136488mm)) bp5
  bp6 := point
  fix((36.4882373608mm, 1.4408586232mm)) bp6
  bp7 := point
  fix((36.4277266578mm, 1.5268136779mm)) bp7
  bp8 := point
  fix((36.3061058964mm, 1.6981843304mm)) bp8
  bp9 := point
  fix((36.0604682902mm, 2.0387687718mm)) bp9
  bp10 := point
  fix((35.5596196304mm, 2.7113180593mm)) bp10
  bp11 := point
  fix((34.9653895712mm, 3.4602804660mm)) bp11
  bp12 := point
  fix((34.4649278518mm, 4.0528987811mm)) bp12
  bp13 := point
  fix((34.2696209417mm, 4.2782836369mm)) bp13
  bp14 := point
  fix((34.1912725973mm, 4.3682340685mm)) bp14
  bp15 := point
  fix((34.1520057351mm, 4.4130853551mm)) bp15
  bp16 := point
  fix((34.0337120621mm, 4.5475051070mm)) bp16
  bp17 := point
  fix((33.9541375058mm, 4.6369986769mm)) bp17
  bp18 := point
  fix((33.8336937147mm, 4.7710466099mm)) bp18
  bp19 := point
  fix((33.7933650037mm, 4.8156967328mm)) bp19
  bp20 := point
  fix((33.7123440935mm, 4.9049301308mm)) bp20
  bp21 := point
  fix((33.6716327241mm, 4.9495330022mm)) bp21
  bp22 := point
  fix((33.5496281126mm, 5.0825237568mm)) bp22
  bp23 := point
  fix((33.3054831872mm, 5.3459392692mm)) bp23
  bp24 := point
  fix((33.0610506505mm, 5.6018289046mm)) bp24
  bp25 := point
  fix((32.7350910364mm, 5.9366230721mm)) bp25
  bp26 := point
  fix((32.5721595694mm, 6.1008616714mm)) bp26
  bp27 := point
  fix((32.3278177890mm, 6.3424348659mm)) bp27
  bp28 := point
  fix((32.2463882090mm, 6.4221728849mm)) bp28
  bp29 := point
  fix((32.0835883215mm, 6.5801034999mm)) bp29
  bp30 := point
  fix((32.0021665195mm, 6.6583445629mm)) bp30
  bp31 := point
  fix((31.8389930173mm, 6.8136710544mm)) bp31
  bp32 := point
  fix((31.7572850778mm, 6.8907160945mm)) bp32
  bp33 := point
  fix((31.6345513845mm, 7.0053692289mm)) bp33
  bp34 := point
  fix((31.5936470500mm, 7.0434039706mm)) bp34
  bp35 := point
  fix((31.5114864438mm, 7.1194268293mm)) bp35
  bp36 := point
  fix((31.4702547023mm, 7.1573930387mm)) bp36
  bp37 := point
  fix((31.2633353202mm, 7.3469911001mm)) bp37
  bp38 := point
  fix((31.0953582581mm, 7.4979119008mm)) bp38
  bp39 := point
  fix((30.7544781470mm, 7.7981376364mm)) bp39
  bp40 := point
  fix((30.4086572214mm, 8.0967607234mm)) bp40
  bp41 := point
  fix((30.0526434048mm, 8.3915564926mm)) bp41
  bp42 := point
  fix((29.6915511581mm, 8.6844115481mm)) bp42
  bp43 := point
  fix((29.3253675255mm, 8.9753089012mm)) bp43
  bp44 := point
  fix((28.9488582354mm, 9.2621088535mm)) bp44
  bp45 := point
  fix((28.5670574349mm, 9.5467459613mm)) bp45
  bp46 := point
  fix((28.3733666133mm, 9.6877534745mm)) bp46
  bp47 := point
  fix((27.9806609237mm, 9.9675149672mm)) bp47
  bp48 := point
  fix((27.3834576795mm, 10.3835688862mm)) bp48
  bp49 := point
  fix((26.7610484606mm, 10.7879889357mm)) bp49
  bp50 := point
  fix((26.1207196545mm, 11.1833811323mm)) bp50
  bp51 := point
  fix((25.9042891492mm, 11.3136726143mm)) bp51
  bp52 := point
  fix((25.6298980313mm, 11.4745207604mm)) bp52
  bp53 := point
  fix((25.5747689376mm, 11.5066197978mm)) bp53
  bp54 := point
  fix((25.4644492255mm, 11.5704426973mm)) bp54
  bp55 := point
  fix((25.2989175087mm, 11.6655949854mm)) bp55
  bp56 := point
  fix((25.0780080894mm, 11.7901491161mm)) bp56
  bp57 := point
  fix((24.9121878039mm, 11.8818468748mm)) bp57
  bp58 := point
  fix((24.8016115708mm, 11.9425990514mm)) bp58
  bp59 := point
  fix((24.7462935958mm, 11.9727925302mm)) bp59
  bp60 := point
  fix((24.5805574470mm, 12.0626813923mm)) bp60
  bp61 := point
  fix((24.2497343541mm, 12.2398033444mm)) bp61
  bp62 := point
  fix((23.9209457251mm, 12.4091198164mm)) bp62
  bp63 := point
  fix((23.4845217858mm, 12.6282200767mm)) bp63
  bp64 := point
  fix((23.2672612064mm, 12.7343951692mm)) bp64
  bp65 := point
  fix((22.9970380640mm, 12.8632063711mm)) bp65
  bp66 := point
  fix((22.9431225825mm, 12.8887473050mm)) bp66
  bp67 := point
  fix((22.8351220681mm, 12.9395608489mm)) bp67
  bp68 := point
  fix((22.6726830418mm, 13.0154500594mm)) bp68
  bp69 := point
  fix((22.2905800829mm, 13.1901738138mm)) bp69
  bp70 := point
  fix((21.9577487225mm, 13.3357922208mm)) bp70
  bp71 := point
  fix((21.6773961713mm, 13.4547124626mm)) bp71
  bp72 := point
  fix((21.6211390949mm, 13.4783880787mm)) bp72
  bp73 := point
  fix((21.5085693055mm, 13.5254070061mm)) bp73
  bp74 := point
  fix((21.3396028487mm, 13.5954480235mm)) bp74
  bp75 := point
  fix((21.1703016830mm, 13.6640294972mm)) bp75
  bp76 := point
  fix((20.6052275606mm, 13.8894166287mm)) bp76
  bp77 := point
  fix((20.1508681290mm, 14.0596179452mm)) bp77
  bp78 := point
  fix((19.2375624395mm, 14.3798630554mm)) bp78
  bp79 := point
  fix((18.7786435003mm, 14.5299998497mm)) bp79
  bp80 := point
  fix((18.3175418458mm, 14.6704057797mm)) bp80
  bsx1 := point
  fix((10.9270238693mm, -16.9147455628mm)) bsx1
  bsx2 := point
  fix((3.5366259773mm, -19.1588708868mm)) bsx2
  bsx3 := point
  fix((-3.8537719147mm, -21.4029962108mm)) bsx3
  bpx1 := point
  fix((10.9399153738mm, 16.9169006597mm)) bpx1
  bpx2 := point
  fix((3.5622889018mm, 19.1633955397mm)) bpx2
  bpx3 := point
  fix((-3.8153375702mm, 21.4098904197mm)) bpx3
  wb := spline(bsx3, bsx2, bsx1, bs76, bs75, bs74, bs73, bs72, bs71, bs70, bs69, bs68, bs67, bs66, bs65, bs64, bs63, bs62, bs61, bs60, bs59, bs58, bs57, bs56, bs55, bs54, bs53, bs52, bs51, bs50, bs49, bs48, bs47, bs46, bs45, bs44, bs43, bs42, bs41, bs40, bs39, bs38, bs37, bs36, bs35, bs34, bs33, bs32, bs31, bs30, bs29, bs28, bs27, bs26, bs25, bs24, bs23, bs22, bs21, bs20, bs19, bs18, bs17, bs16, bs15, bs14, bs13, bs12, bs11, bs10, bs9, bs8, bs7, bs6, bs5, bs4, bs3, bs2, bs1, bs0, bn1, bn2, bn3, bn4, bn5, bn6, bn7, bn8, bp0, bp1, bp2, bp3, bp4, bp5, bp6, bp7, bp8, bp9, bp10, bp11, bp12, bp13, bp14, bp15, bp16, bp17, bp18, bp19, bp20, bp21, bp22, bp23, bp24, bp25, bp26, bp27, bp28, bp29, bp30, bp31, bp32, bp33, bp34, bp35, bp36, bp37, bp38, bp39, bp40, bp41, bp42, bp43, bp44, bp45, bp46, bp47, bp48, bp49, bp50, bp51, bp52, bp53, bp54, bp55, bp56, bp57, bp58, bp59, bp60, bp61, bp62, bp63, bp64, bp65, bp66, bp67, bp68, bp69, bp70, bp71, bp72, bp73, bp74, bp75, bp76, bp77, bp78, bp79, bp80, bpx1, bpx2, bpx3) knots [-1, -1, -1, -1, 0, 0, 0, 0.125, 0.125, 0.15625, 0.15625, 0.171875, 0.171875, 0.1875, 0.1875, 0.1953125, 0.1953125, 0.203125, 0.203125, 0.21875, 0.21875, 0.25, 0.25, 0.28125, 0.296875, 0.296875, 0.3125, 0.3125, 0.328125, 0.328125, 0.3359375, 0.3359375, 0.34375, 0.34375, 0.375, 0.375, 0.4375, 0.4375, 0.46875, 0.46875, 0.5, 0.5, 0.625, 0.625, 0.65625, 0.65625, 0.6640625, 0.6640625, 0.671875, 0.6875, 0.6875, 0.703125, 0.703125, 0.71875, 0.75, 0.75, 0.78125, 0.78125, 0.7890625, 0.7890625, 0.796875, 0.8125, 0.8125, 0.828125, 0.8359375, 0.8359375, 0.84375, 0.875, 0.875, 0.9375, 0.9375, 0.96875, 0.984375, 0.9921875, 0.99609375, 0.998046875, 0.9990234375, 0.99951171875, 0.999755859375, 0.999755859375, 1, 1, 1, 1.25, 1.25, 1.25, 1.5, 1.5, 1.5, 2, 2, 2, 2.00048828125, 2.00048828125, 2.0009765625, 2.001953125, 2.00390625, 2.0078125, 2.015625, 2.03125, 2.0625, 2.125, 2.15625, 2.1640625, 2.1640625, 2.171875, 2.171875, 2.1875, 2.1875, 2.1953125, 2.1953125, 2.203125, 2.203125, 2.21875, 2.25, 2.25, 2.28125, 2.28125, 2.296875, 2.296875, 2.3125, 2.3125, 2.328125, 2.328125, 2.3359375, 2.3359375, 2.34375, 2.34375, 2.375, 2.375, 2.40625, 2.4375, 2.4375, 2.46875, 2.5, 2.5, 2.53125, 2.53125, 2.5625, 2.625, 2.625, 2.65625, 2.65625, 2.6640625, 2.6640625, 2.671875, 2.6875, 2.6953125, 2.6953125, 2.703125, 2.703125, 2.71875, 2.75, 2.75, 2.78125, 2.78125, 2.7890625, 2.7890625, 2.796875, 2.8125, 2.84375, 2.84375, 2.8515625, 2.8515625, 2.859375, 2.875, 2.875, 2.9375, 2.9375, 3, 3, 3, 4, 4, 4, 4]
}
bw := spline(wt, wb)
// the support at `w` along the bow's normal: the walls' outline there, closed across
construction bow_axis := line(bow_t.origin, bow_b.origin)
param w: Scalar over (0, 1)
lw := plane(u: hint(dir: (0.9579, 0, 0.2872)), v: hint(dir: (0, 1, 0)))
lw.u parallel(sense: same) sbow
lw.v parallel(sense: same) std.y
lw.origin coincident(t == w) bow_axis
in lw {
  c := bw at w
  g := face(c, -> close)
}
bow_support := solid({ p | some w: p in g at w })

// aft of x = 6 the band is the section's and the plan's alone; at the bow, within the support and
// within each side's cylinder of 79.2 about the bow's normal
in std.top {
  a0 := point
  a1 := point
  a2 := point
  a3 := point
  fix((-40mm, -40mm)) a0
  fix((6mm, -40mm)) a1
  fix((6mm, 40mm)) a2
  fix((-40mm, 40mm)) a3
  aft_box := face(a0, a1, a2, a3, -> close)
}
aft_block := solid(std.solids.Prism(aft_box, from: 0mm, to: 40mm))
in bow_b {
  cyc := point
  cyd := point
  fix((5.7430381827mm, 63.3248254408mm)) cyc
  fix((3.5360586093mm, -63.0076134555mm)) cyd
  cy_s := circle(center: cyc) hint(r: 79.2)
  cy_p := circle(center: cyd) hint(r: 79.2)
  radius(79.2mm) cy_s
  radius(79.2mm) cy_p
}
cylinder_s := solid(std.solids.Prism(face(cy_s), from: -42.6743225357mm, to: 57.3256774643mm))
cylinder_p := solid(std.solids.Prism(face(cy_p), from: -42.6208973974mm, to: 57.3791026026mm))
support := solid(aft_block)
bow_support union support
carrier_s := solid(aft_block)
cylinder_s union carrier_s
carrier_p := solid(aft_block)
cylinder_p union carrier_p
support common band
carrier_s common band
carrier_p common band
// the outer wall's rims, where it meets the band's top and underside, rounded to 0.2: one smooth
// crease each from the stern on along the plan, each side's carrier and the bow's support
band.plan_prism round(r: 0.2mm) band.side_prism
band.carrier_s.cylinder_s round(r: 0.2mm) band.side_prism
band.carrier_p.cylinder_p round(r: 0.2mm) band.side_prism
band.support.bow_support round(r: 0.2mm) band.side_prism
