// #3DBenchy's hull, faired from its waterlines: six horizontal sketches, each the port side's
// control curve at its height (the keel's at z = 0 and the sheer's at 30 are the hull's own edges,
// the four between them the net's) and its mirror about the centreline. Each side is the sheet
// faired up through its six curves, and at each height the hull's level is bounded by the sides'
// curves there and the transom between them.
unit mm
use std
use std.rounds (round)
use std.solids (cut, union, common)
use letters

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

// the deck well's walls, faired from seven waterlines as the hull is: each a level sketch, the
// starboard wall's control curve from aft of the transom's inside to past the stem, where it crosses
// the centreline, and its mirror image
component WellLine(z: Length, x0: Length, y0: Length, x1: Length, y1: Length, x2: Length, y2: Length, x3: Length, y3: Length, x4: Length, y4: Length, x5: Length, y5: Length, x6: Length, y6: Length, x7: Length, y7: Length, x8: Length, y8: Length, x9: Length, y9: Length, x10: Length, y10: Length, x11: Length, y11: Length, x12: Length, y12: Length, x13: Length, y13: Length) {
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
    k12 := point
    fix((x12, y12)) k12
    k13 := point
    fix((x13, y13)) k13
    m0 := point
    k0 symmetry(centre) m0
    m1 := point
    k1 symmetry(centre) m1
    m2 := point
    k2 symmetry(centre) m2
    m3 := point
    k3 symmetry(centre) m3
    m4 := point
    k4 symmetry(centre) m4
    m5 := point
    k5 symmetry(centre) m5
    m6 := point
    k6 symmetry(centre) m6
    m7 := point
    k7 symmetry(centre) m7
    m8 := point
    k8 symmetry(centre) m8
    m9 := point
    k9 symmetry(centre) m9
    m10 := point
    k10 symmetry(centre) m10
    m11 := point
    k11 symmetry(centre) m11
    m12 := point
    k12 symmetry(centre) m12
    m13 := point
    k13 symmetry(centre) m13
    starboard := spline(k0, k1, k2, k3, k4, k5, k6, k7, k8, k9, k10, k11, k12, k13) knots [0, 0, 0, 0, 0.0845292864, 0.0845292864, 0.5328761091, 0.5328761091, 0.5567990581, 0.6523343616, 0.7719947417, 0.8906901188, 0.9889865794, 0.9889865794, 1, 1, 1, 1]
    port := spline(m0, m1, m2, m3, m4, m5, m6, m7, m8, m9, m10, m11, m12, m13) knots [0, 0, 0, 0, 0.0845292864, 0.0845292864, 0.5328761091, 0.5328761091, 0.5567990581, 0.6523343616, 0.7719947417, 0.8906901188, 0.9889865794, 0.9889865794, 1, 1, 1, 1]
  }
}
well0 := WellLine(z: 8mm, x0: -31.038209mm, y0: -7.822608mm, x1: -29.419771mm, y1: -7.989951mm, x2: -27.417474mm, y2: -8.196414mm, x3: -17.666049mm, y3: -9.203375mm, x4: -9.862226mm, y4: -9.998481mm, x5: -0.942737mm, y5: -10.934892mm, x6: 1.150662mm, y6: -11.095368mm, x7: 5.509035mm, y7: -10.821799mm, x8: 11.438565mm, y8: -8.789112mm, x9: 16.579488mm, y9: -5.071226mm, x10: 19.068394mm, y10: -1.881789mm, x11: 20.112923mm, y11: -0.159619mm, x12: 20.276243mm, y12: 0.115899mm, x13: 20.389172mm, y13: 0.300294mm)
well1 := WellLine(z: 8.7666666667mm, x0: -31.339586mm, y0: -8.116137mm, x1: -29.796582mm, y1: -8.27961mm, x2: -27.727977mm, y2: -8.498196mm, x3: -18.048006mm, y3: -9.521981mm, x4: -10.300144mm, y4: -10.327961mm, x5: -1.096273mm, y5: -11.314328mm, x6: 1.058262mm, y6: -11.498325mm, x7: 5.646195mm, y7: -11.24249mm, x8: 11.851125mm, y8: -9.138885mm, x9: 17.138674mm, y9: -5.244837mm, x10: 19.751693mm, y10: -1.933614mm, x11: 20.817902mm, y11: -0.168476mm, x12: 20.988671mm, y12: 0.103709mm, x13: 21.097477mm, y13: 0.287184mm)
well2 := WellLine(z: 10.7666666667mm, x0: -31.878148mm, y0: -8.887919mm, x1: -30.234466mm, y1: -9.070589mm, x2: -28.301251mm, y2: -9.285803mm, x3: -18.25811mm, y3: -10.40354mm, x4: -10.578199mm, y4: -11.263935mm, x5: -0.771162mm, y5: -12.347871mm, x6: 1.602924mm, y6: -12.516718mm, x7: 6.247727mm, y7: -12.219278mm, x8: 12.872251mm, y8: -10.058203mm, x9: 18.855046mm, y9: -5.78128mm, x10: 21.64475mm, y10: -2.203123mm, x11: 22.84596mm, y11: -0.209803mm, x12: 22.967453mm, y12: 0.005006mm, x13: 23.099133mm, y13: 0.219194mm)
well3 := WellLine(z: 13.8mm, x0: -32.405671mm, y0: -9.711966mm, x1: -30.723943mm, y1: -9.890931mm, x2: -28.862143mm, y2: -10.092079mm, x3: -18.481326mm, y3: -11.196094mm, x4: -10.385803mm, y4: -12.077246mm, x5: -0.175639mm, y5: -13.158892mm, x6: 2.181971mm, y6: -13.348561mm, x7: 7.289097mm, y7: -13.100887mm, x8: 14.514584mm, y8: -10.705854mm, x9: 20.703471mm, y9: -6.154821mm, x10: 23.795907mm, y10: -2.237605mm, x11: 25.038303mm, y11: -0.19068mm, x12: 25.190621mm, y12: 0.046807mm, x13: 25.308645mm, y13: 0.245501mm)
well4 := WellLine(z: 20.0333333333mm, x0: -32.64889mm, y0: -10.911442mm, x1: -30.865438mm, y1: -11.06214mm, x2: -29.206759mm, y2: -11.198901mm, x3: -17.779381mm, y3: -12.160992mm, x4: -8.338528mm, y4: -12.940086mm, x5: 2.501871mm, y5: -13.829232mm, x6: 5.056941mm, y6: -13.993745mm, x7: 10.478056mm, y7: -13.469729mm, x8: 17.556176mm, y8: -10.876553mm, x9: 23.831836mm, y9: -6.268961mm, x10: 26.897996mm, y10: -2.312282mm, x11: 28.21107mm, y11: -0.115473mm, x12: 28.306411mm, y12: 0.053786mm, x13: 28.451426mm, y13: 0.29349mm)
well5 := WellLine(z: 25.0333333333mm, x0: -32.561629mm, y0: -11.366358mm, x1: -30.757527mm, y1: -11.469934mm, x2: -29.127669mm, y2: -11.560162mm, x3: -17.545605mm, y3: -12.217789mm, x4: -7.932546mm, y4: -12.746012mm, x5: 2.780504mm, y5: -13.34637mm, x6: 5.329725mm, y6: -13.36885mm, x7: 10.548136mm, y7: -12.896828mm, x8: 17.720836mm, y8: -10.380174mm, x9: 23.974814mm, y9: -5.837045mm, x10: 27.146227mm, y10: -2.026904mm, x11: 28.481562mm, y11: 0.013013mm, x12: 28.653966mm, y12: 0.274686mm, x13: 28.76963mm, y13: 0.451157mm)
well6 := WellLine(z: 29mm, x0: -32.629358mm, y0: -11.812956mm, x1: -30.832652mm, y1: -11.88084mm, x2: -29.186674mm, y2: -11.9433mm, x3: -17.663586mm, y3: -12.373451mm, x4: -8.117253mm, y4: -12.724384mm, x5: 2.616058mm, y5: -13.10956mm, x6: 5.168476mm, y6: -13.144675mm, x7: 10.475152mm, y7: -12.577031mm, x8: 17.558821mm, y8: -9.907939mm, x9: 23.926924mm, y9: -5.581967mm, x10: 27.202273mm, y10: -1.887118mm, x11: 28.631076mm, y11: 0.103045mm, x12: 28.775441mm, y12: 0.304309mm, x13: 28.921699mm, y13: 0.509459mm)
well_starboard := spline(well0.starboard, well1.starboard, well2.starboard, well3.starboard, well4.starboard, well5.starboard, well6.starboard) knots [0, 0, 0, 0, 0.1095238095, 0.2857142857, 0.4333333333, 1, 1, 1, 1]
well_port := spline(well0.port, well1.port, well2.port, well3.port, well4.port, well5.port, well6.port) knots [0, 0, 0, 0, 0.1095238095, 0.2857142857, 0.4333333333, 1, 1, 1, 1]

// the well's level at h: each side's region, from its wall to a line past the centreline
construction well_axis := line(well0.n.origin, well6.n.origin)
param h: Scalar over (0, 1)
wl := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
wl.u parallel(sense: same) std.x
wl.v parallel(sense: same) std.y
wl.origin coincident(t == h) well_axis
in wl {
  side_s := well_starboard at h
  side_p := well_port at h
  sa := point hint((-29, 2))
  sn := point hint((25, 2))
  pa := point hint((-29, -2))
  pn := point hint((25, -2))
  fix(y == 2mm) sa
  fix(y == 2mm) sn
  fix(y == -2mm) pa
  fix(y == -2mm) pn
  vertical (a_nose := line(side_s.k13, sn))
  vertical (a_aft := line(sa, side_s.k0))
  vertical (b_nose := line(side_p.k13, pn))
  vertical (b_aft := line(pa, side_p.k0))
  a_past := line(sn, sa)
  b_past := line(pn, pa)
  a_side := face(side_s, a_nose, a_past, a_aft)
  b_side := face(side_p, b_nose, b_past, b_aft)
}
starboard_well := solid({ p | some h: p in a_side at h })
port_well := solid({ p | some h: p in b_side at h })

// each side cut off at the centreline: the two walls cross at the stem
in std.top {
  h0 := point
  h1 := point
  h2 := point
  h3 := point
  h4 := point
  h5 := point
  fix((-40mm, 0mm)) h0
  fix((40mm, 0mm)) h1
  fix((40mm, -40mm)) h2
  fix((-40mm, -40mm)) h3
  fix((40mm, 40mm)) h4
  fix((-40mm, 40mm)) h5
  starboard_half := face(h0, h3, h2, h1, -> close)
  port_half := face(h0, h1, h4, h5, -> close)
}
starboard_part := solid(std.solids.Prism(starboard_half, from: 0mm, to: 40mm))
starboard_well common starboard_part
port_part := solid(std.solids.Prism(port_half, from: 0mm, to: 40mm))
port_well common port_part
basin := solid(starboard_part)
port_part union basin

// the deck seen from the side: the floor, the ramp and the foredeck, their ridge
// rounded, and what is above it; and what
// is aft of the transom's inside, its section run on straight each way
in std.front {
  d0 := point
  d1 := point
  d2 := point
  d3 := point
  d4 := point
  d5 := point
  fix((-40mm, 8.5mm)) d0
  fix((6mm, 8.5mm)) d1
  fix((10.239089mm, 14.5mm)) d2
  fix((40mm, 23.423498mm)) d3
  fix((40mm, 60mm)) d4
  fix((-40mm, 60mm)) d5
  (floor := line(d0, d1)) -> (well_ramp := line(d1, d2)) -> (ridge := round(r: 1mm)) -> (foredeck := line(d2, d3)) ->
    (dfore := line(d3, d4)) -> (dtop := line(d4, d5)) -> (daft := line(d5, d0))
  over_deck := face(floor, well_ramp, ridge, foredeck, dfore, dtop, daft)
  t0 := point
  fix((-25.411115mm, 5mm)) t0
  t1 := point
  fix((-25.84161mm, 6.40217mm)) t1
  t2 := point
  fix((-26.272105mm, 7.80434mm)) t2
  t3 := point
  fix((-26.7026mm, 9.20651mm)) t3
  t4 := point
  fix((-26.8341mm, 9.63482mm)) t4
  t5 := point
  fix((-26.9536mm, 10.0611mm)) t5
  t6 := point
  fix((-27.0673mm, 10.5155mm)) t6
  t7 := point
  fix((-27.0748mm, 10.5456mm)) t7
  t8 := point
  fix((-27.0822mm, 10.5757mm)) t8
  t9 := point
  fix((-29.493494mm, 20.3838mm)) t9
  t10 := point
  fix((-31.904787mm, 30.1919mm)) t10
  t11 := point
  fix((-34.316081mm, 40mm)) t11
  inside := spline(t0, t1, t2, t3, t4, t5, t6, t7, t8, t9, t10, t11) knots [-1, -1, -1, -1, 0, 0, 0, 0.934, 0.934, 1, 1, 1, 2, 2, 2, 2]
  t12 := point
  t13 := point
  fix((-40mm, 40mm)) t12
  fix((-40mm, 5mm)) t13
  above_aft := line(t11, t12)
  behind := line(t12, t13)
  under_aft := line(t13, t0)
  aft_of := face(inside, above_aft, behind, under_aft)
}
over := solid(std.solids.Prism(over_deck, from: -20mm, to: 20mm))
over common basin
stern_solid := solid(std.solids.Prism(aft_of, from: -20mm, to: 20mm))
well := solid(basin)
stern_solid cut well

// the wheelhouse seen from the side, from inside the hull to the roof's top: its back wall leaning
// 1.5, its front 4.5, the roof 5.5 off level; and its room, each wall 2 in, over the console that
// stands in it up to 20.5
in std.front {
  e0 := point hint((-7, 8))
  e1 := point hint((11, 8))
  e2 := point hint((13.4, 40.3))
  e3 := point hint((-7.8, 38.2))
  hfloor := line(e0, e1)
  hfront := line(e1, e2)
  hroof := line(e2, e3)
  hback := line(e0, e3)
  fix(y == 8mm) e0
  fix(y == 8mm) e1
  std.z angle(1.5deg) hback
  std.z angle(4.5deg) hfront
  std.x angle(174.5deg) hroof
  std.front.origin distance(6.7751mm) hback
  std.front.origin distance(10.299188mm) hfront
  std.front.origin distance(38.797439mm) hroof
  house_side := face(hfloor, hfront, hroof, hback)
  i0 := point hint((-5, 8.5))
  i1 := point hint((6.5, 8.5))
  i2 := point hint((7.4, 20.5))
  i3 := point hint((9.9, 20.5))
  i4 := point hint((11.2, 36.6))
  i5 := point hint((-5.7, 36.6))
  sole := line(i0, i1)
  console := line(i1, i2)
  shelf := line(i2, i3)
  ifront := line(i3, i4)
  ceiling := line(i4, i5)
  iback := line(i0, i5)
  fix(y == 8.5mm) i0
  fix(y == 8.5mm) i1
  fix(y == 20.5mm) i2
  fix(y == 20.5mm) i3
  fix(y == 36.6136507mm) i4
  fix(y == 36.6136507mm) i5
  iback parallel hback
  iback distance(2mm) hback
  ifront parallel hfront
  ifront distance(2mm) hfront
  console parallel hfront
  std.front.origin distance(5.806895mm) console
  room_side := face(sole, console, shelf, ifront, ceiling, iback)
}
// a side of the wheelhouse: the plane of its wall, u forward (aft on the port side) and v up it,
// its origin the centre of the door's arch; narrowing forward 1 in 18 and leaning out 1.5; what of
// the house and of its room is within it, the doorway through it, its jambs tangent to its arch,
// and the frame standing 0.3 proud round it
component Side(s: Scalar) {
  w := plane(u: hint(dir: (s, -0.0555, 0)), v: hint(dir: (0, -s * 0.026, 1)))
  w.u perpendicular std.z
  std.x angle(90deg - s * (90deg + 3.17983deg), about: std.z) w.u
  w.u perpendicular w.v
  std.z angle(1.5deg) w.v
  fix(origin == (2.0594075mm, -s * 8.0000565mm, 27.4411386mm)) w
  in w {
    b0 := point
    b1 := point
    b2 := point
    b3 := point
    fix((-40mm, -40mm)) b0
    fix((40mm, -40mm)) b1
    fix((40mm, 40mm)) b2
    fix((-40mm, 40mm)) b3
    all := face(b0, b1, b2, b3, -> close)
    c := point
    fix((0mm, 0mm)) c
    j0 := point hint((s * -4.03, -19.03))
    j1 := point hint((s * 2.99, -19.03))
    j2 := point hint((s * 4.49, -0.36))
    j3 := point hint((s * -4.5, -0.11))
    fix((s * -4.03028mm, -19.02619mm)) j0
    fix((s * 2.98769mm, -19.02619mm)) j1
    arch := circle(center: c) hint(r: 4.5)
    radius(4.5mm) arch
    sill := line(j0, j1)
    fore := line(j1, j2)
    head := line(j2, j3)
    aft := line(j3, j0)
    j2 coincident arch
    j3 coincident arch
    construction jr := line(c, j2)
    construction ja := line(c, j3)
    jr perpendicular fore
    ja perpendicular aft
    jambs := face(sill, fore, head, aft)
    f0 := point hint((s * -5.52, -19.44))
    f1 := point hint((s * 4.46, -19.44))
    f2 := point hint((s * 5.98, -0.48))
    f3 := point hint((s * -6, -0.15))
    fix((s * -5.52049mm, -19.43995mm)) f0
    fix((s * 4.4593mm, -19.43995mm)) f1
    round_arch := circle(center: c) hint(r: 6)
    radius(6mm) round_arch
    ffoot := line(f0, f1)
    ffore := line(f1, f2)
    fhead := line(f2, f3)
    faft := line(f3, f0)
    f2 coincident round_arch
    f3 coincident round_arch
    construction fr := line(c, f2)
    construction fa := line(c, f3)
    fr perpendicular ffore
    fa perpendicular faft
    trim := face(ffoot, ffore, fhead, faft)
  }
  in std.top {
    t0 := point
    t1 := point
    t2 := point
    t3 := point
    fix((-40mm, -40mm)) t0
    fix((40mm, -40mm)) t1
    fix((40mm, 40mm)) t2
    fix((-40mm, 40mm)) t3
    over_all := face(t0, t1, t2, t3, -> close)
  }
  within := solid(std.solids.Prism(all, from: -40mm, to: 0mm))
  inside := solid(std.solids.Prism(all, from: -40mm, to: -2mm))
  frame := solid(std.solids.Prism(trim, from: -1.1525mm, to: 0.3mm))
  frame_head := solid(std.solids.Prism(face(round_arch), from: -1.1525mm, to: 0.3mm))
  frame_head union frame
  door := solid(std.solids.Prism(jambs, from: -6mm, to: 1mm))
  door_head := solid(std.solids.Prism(face(arch), from: -6mm, to: 1mm))
  door_head union door
  over_sole := solid(std.solids.Prism(over_all, from: 8.5mm, to: 60mm))
  over_sole common door
}
starboard_side := Side(s: 1)
port_side := Side(s: -1)
house := solid(std.solids.Prism(house_side, from: -20mm, to: 20mm))
starboard_side.within common house
port_side.within common house
// its upright corners, rounded to 0.5
house.hback round(r: 0.5mm) house.starboard_side.within
house.hback round(r: 0.5mm) house.port_side.within
house.hfront round(r: 0.5mm) house.starboard_side.within
house.hfront round(r: 0.5mm) house.port_side.within
room := solid(std.solids.Prism(room_side, from: -20mm, to: 20mm))
starboard_side.inside common room
port_side.inside common room
// the roof: a slab 3 thick between the roof's top and its underside, in outline narrowing aft, its
// corners rounded to 1.4
roof_p := plane(u: hint(dir: (0.9954, 0, 0.0958)), v: hint(dir: (0, 1, 0)))
roof_p.v parallel(sense: same) std.y
std.x angle(-5.5deg, about: std.y) roof_p.u
fix(origin == (-3.43103217mm, 0mm, 35.63261385mm)) roof_p
in roof_p {
  r0 := point
  r1 := point
  r2 := point
  r3 := point
  fix((-5.288448mm, -8.60578286mm)) r0
  fix((17.710106mm, -9.93540623mm)) r1
  fix((17.710106mm, 9.93540623mm)) r2
  fix((-5.288448mm, 8.60578286mm)) r3
  eaves := (eave_s := line(r0, r1)) -> round(r: 1.4mm) -> (eave_f := line(r1, r2)) -> round(r: 1.4mm) ->
    (eave_p := line(r2, r3)) -> round(r: 1.4mm) -> (eave_a := line(r3, r0)) -> round(r: 1.4mm) -> close
}
roof_slab := solid(std.solids.Prism(eaves, from: 0mm, to: 3.000021mm))
roof_slab.near round(r: 0.4mm) roof_slab
wheelhouse := solid(house)
roof_slab union wheelhouse
// the eaves, where the walls meet the roof's underside, rounded to 0.75, and then the underside's
// rim to 0.4
wheelhouse.house round(r: 0.75mm) wheelhouse.roof_slab.far
roofed := solid(wheelhouse)
roofed.wheelhouse.roof_slab.far round(r: 0.4mm) roofed.wheelhouse.roof_slab

// the windows: the front one's frame a plate on the wall, 0.3 proud, and its opening straight
// through; the back one round, its frame a ring proud as much, square to the back wall
component Window(half: Length, low: Length, high: Length) {
  p0 := point
  p1 := point
  p2 := point
  p3 := point
  fix((-half, low)) p0
  fix((half, low)) p1
  fix((half, high)) p2
  fix((-half, high)) p3
  outline := (l0 := line(p0, p1)) -> round(r: 0.5mm) -> (l1 := line(p1, p2)) -> round(r: 0.5mm) ->
    (l2 := line(p2, p3)) -> round(r: 0.5mm) -> (l3 := line(p3, p0)) -> round(r: 0.5mm) -> close
}
front_p := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (0.0785, 0, 0.9969)))
front_p.u parallel(sense: same) std.y
std.z angle(4.5deg, about: std.y) front_p.v
fix(origin == (10.03092mm, 0mm, 0mm)) front_p
in front_p { fw := Window(half: 6.75mm, low: 23.2343mm, high: 35.7642mm) }
front_frame := solid(std.solids.Prism(fw.outline, from: 0mm, to: 0.59919mm))
glass_p := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (0, 0, 1)))
glass_p.u parallel(sense: same) std.y
glass_p.v parallel(sense: same) std.z
fix(origin == (9mm, 0mm, 0mm)) glass_p
in glass_p { fo := Window(half: 5.25mm, low: 24.6109335mm, high: 34.1116481mm) }
front_window := solid(std.solids.Prism(fo.outline, from: 0mm, to: 7mm))
back_p := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (-0.026, 0, 0.9997)))
back_p.u parallel(sense: same) std.y
std.z angle(-1.5deg, about: std.y) back_p.v
fix(origin == (-7.7906516mm, 0mm, 27.2333024mm)) back_p
in back_p {
  bwc := point
  fix((0mm, 0mm)) bwc
  bw_ring := circle(center: bwc) hint(r: 6)
  bw_hole := circle(center: bwc) hint(r: 4.5)
  radius(6mm) bw_ring
  radius(4.5mm) bw_hole
}
back_frame := solid(std.solids.Prism(face(bw_ring), from: 0mm, to: 1mm))
back_window := solid(std.solids.Prism(face(bw_hole), from: -10.7mm, to: 9.3mm))

// the chimney, tapering 2 from 2.75 up to its cap, the cap's rims rounded to 0.3, the lower on into
// the flank by as much again; and its bore
in std.front {
  ch0 := point
  ch1 := point
  ch2 := point hint((-0.97, 44.72))
  ch3 := point hint((-0.73, 45.01))
  ch4 := point hint((-0.5, 45.3))
  ch5 := point hint((-0.5, 48))
  ch6 := point
  cc := point hint((-0.67, 44.71))
  cr := point
  fix((-4mm, 37mm)) ch0
  fix((-1.25mm, 37mm)) ch1
  fix((-4mm, 48mm)) ch6
  fix((-0.8mm, 45.3mm)) cr
  chimney_axis := line(ch0, ch6)
  fix(x == -0.5mm) ch4
  fix(x == -0.5mm) ch5
  fix(y == 48mm) ch5
  chimney_side := (ch_foot := line(ch0, ch1)) -> (flank := line(ch1, ch2)) ->
    (ch_in := arc(center: cc, start: ch2, end: ch3, sense: cw)) ->
    (ch_rim := arc(center: cr, start: ch3, end: ch4)) -> (ch_cap := line(ch4, ch5)) ->
    round(r: 0.3mm) -> (ch_top := line(ch5, ch6)) -> (ch_mid := line(ch6, ch0)) -> close
  radius(0.3mm) ch_in
  radius(0.3mm) ch_rim
  std.z angle(2deg) flank
  flank tangent(at: p2) ch_in
  construction ch_centres := line(cc, cr)
  ch3 midpoint ch_centres
}
chimney := solid(std.solids.Revolution(chimney_side, about: chimney_axis))
in std.top {
  bore_c := point
  fix((-4mm, 0mm)) bore_c
  flue := circle(center: bore_c) hint(r: 1.5)
  radius(1.5mm) flue
  bh0 := point
  bh1 := point
  bh2 := point
  bh3 := point
  fix((-15.9978mm, -3.9978mm)) bh0
  fix((-8.9948mm, -3.9978mm)) bh1
  fix((-8.9948mm, 3.9978mm)) bh2
  fix((-15.9978mm, 3.9978mm)) bh3
  hold_plan := face(bh0, bh1, bh2, bh3, -> close)
}
flue_bore := solid(std.solids.Prism(face(flue), from: 37mm, to: 49mm))

// the cargo box: its walls leaning out 5 up to the knuckle at 13.773 and upright above; and its hold
knuckle_p := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
knuckle_p.u parallel(sense: same) std.x
knuckle_p.v parallel(sense: same) std.y
fix(origin == (0mm, 0mm, 13.773mm)) knuckle_p
in knuckle_p {
  bx0 := point
  bx1 := point
  bx2 := point
  bx3 := point
  fix((-17.9984mm, -5.9984mm)) bx0
  fix((-6.3mm, -5.9984mm)) bx1
  fix((-6.3mm, 5.9984mm)) bx2
  fix((-17.9984mm, 5.9984mm)) bx3
  box_stbd := line(bx0, bx1)
  box_fore := line(bx1, bx2)
  box_port := line(bx2, bx3)
  box_aft := line(bx3, bx0)
  box_plan := face(box_stbd, box_fore, box_port, box_aft)
}
box := solid(std.solids.Drafted(box_plan, from: -5.773mm, to: 0mm, draft: 5deg))
coaming := solid(std.solids.Prism(box_plan, from: 0mm, to: 1.727mm))
coaming union box
// its back corners, rounded to 1.285
box.box_aft round(r: 1.285mm) box.box_stbd
box.box_aft round(r: 1.285mm) box.box_port
box.coaming.box_aft round(r: 1.285mm) box.coaming.box_stbd
box.coaming.box_aft round(r: 1.285mm) box.coaming.box_port
hold := solid(std.solids.Prism(hold_plan, from: 6.5mm, to: 16mm))

// the rod holder, leaning 16.29 down aft along the transom, and its bore, the same axis
rod_p := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (0.96, 0, 0.28)))
rod_p.u parallel(sense: same) std.y
std.x angle(-16.286937deg, about: std.y) rod_p.v
fix(origin == (-27.134241mm, 0mm, 12.4748358mm)) rod_p
in rod_p {
  rodc := point
  fix((0mm, 0mm)) rodc
  rod_out := circle(center: rodc) hint(r: 1.75)
  rod_in := circle(center: rodc) hint(r: 1)
  radius(1.75mm) rod_out
  radius(1mm) rod_in
}
rod_holder := solid(std.solids.Prism(face(rod_out), from: 0mm, to: 8mm))
rod_holder.far round(r: 0.1mm) rod_holder
rod_bore := solid(std.solids.Prism(face(rod_in), from: -2mm, to: 8mm))

// the drain through the transom, and the wheel on the console's face: a disc 1.5 thick, a ring sunk
// 0.5 in it round its boss
in std.side {
  dc := point
  fix((0mm, 1.6mm)) dc
  drain_rim := circle(center: dc) hint(r: 1)
  radius(1mm) drain_rim
}
drain := solid(std.solids.Prism(face(drain_rim), from: -26.5mm, to: -20mm))
wheel_p := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (0.0785, 0, 0.9969)))
wheel_p.u parallel(sense: same) std.y
std.z angle(4.5deg, about: std.y) wheel_p.v
fix(origin == (6.6220836mm, 0mm, 19.6889206mm)) wheel_p
in wheel_p {
  hub := point
  fix((0mm, 0mm)) hub
  tyre := circle(center: hub) hint(r: 5)
  dish := circle(center: hub) hint(r: 3.5)
  boss := circle(center: hub) hint(r: 1.25)
  radius(5mm) tyre
  radius(3.5mm) dish
  radius(1.25mm) boss
}
wheel := solid(std.solids.Prism(face(tyre), from: 0mm, to: 1.5mm))
sunk := solid(std.solids.Prism(face(dish, holes: boss), from: -1mm, to: 0.5mm))
sunk cut wheel

// everything standing on the boat, and everything cut from it
fittings := solid(roofed)
starboard_side.frame union fittings
port_side.frame union fittings
front_frame union fittings
back_frame union fittings
chimney union fittings
box union fittings
rod_holder union fittings
openings := solid(room)
starboard_side.door union openings
port_side.door union openings
front_window union openings
back_window union openings
flue_bore union openings
hold union openings
rod_bore union openings
drain union openings

// a hawse pipe, starboard at `s` 1 and port at -1: its bore, and the ring round its mouth, a post
// drafted 5 into the hull whose face stands 0.3 off the hull, faired from four level lines
component Hawse(s: Scalar) {
  r_p := plane(u: hint(dir: (s * 0.684, 0.729, 0)), v: hint(dir: (-0.09, s * 0.085, -0.992)))
  r_p.u perpendicular std.z
  r_p.u perpendicular r_p.v
  std.x angle(90deg - s * 43.173638deg, about: std.z) r_p.u
  std.z angle(172.834259deg) r_p.v
  fix(origin == (26.46119mm, s * -6.76787mm, 20.49926mm)) r_p
  in r_p {
    rc := point
    fix((0mm, 0mm)) rc
    foot := circle(center: rc) hint(r: 2.85)
    radius(2.850489mm) foot
  }
  b_p := plane(u: hint(dir: (-s * 0.703, -0.711, 0)), v: hint(dir: (-0.079, s * 0.078, -0.994)))
  b_p.u perpendicular std.z
  b_p.u perpendicular b_p.v
  std.x angle(-90deg - s * 44.645115deg, about: std.z) b_p.u
  std.z angle(173.649179deg) b_p.v
  fix(origin == (20.6648035mm, -s * 1.084281mm, 21.4208481mm)) b_p
  in b_p {
    bc := point
    fix((0mm, 0mm)) bc
    pipe := circle(center: bc) hint(r: 2)
    radius(2mm) pipe
  }
  bore := solid(std.solids.Prism(face(pipe), from: 0mm, to: 12mm))
  n0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
  n0.u parallel(sense: same) std.x
  n0.v parallel(sense: same) std.y
  fix(origin == (0mm, 0mm, 17.6mm)) n0
  in n0 {
    p00 := point
    fix((23.20813mm, s * -8.240848mm)) p00
    p01 := point
    fix((24.85877mm, s * -6.772814mm)) p01
    p02 := point
    fix((26.319323mm, s * -5.126441mm)) p02
    p03 := point
    fix((27.610903mm, s * -3.321538mm)) p03
    q0 := spline(p00, p01, p02, p03)
  }
  n1 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
  n1.u parallel(sense: same) std.x
  n1.v parallel(sense: same) std.y
  fix(origin == (0mm, 0mm, 19.6mm)) n1
  in n1 {
    p10 := point
    fix((23.533383mm, s * -8.546mm)) p10
    p11 := point
    fix((25.198822mm, s * -7.09185mm)) p11
    p12 := point
    fix((26.694514mm, s * -5.478444mm)) p12
    p13 := point
    fix((28.0098mm, s * -3.695782mm)) p13
    q1 := spline(p10, p11, p12, p13)
  }
  n2 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
  n2.u parallel(sense: same) std.x
  n2.v parallel(sense: same) std.y
  fix(origin == (0mm, 0mm, 21.6mm)) n2
  in n2 {
    p20 := point
    fix((23.64981mm, s * -8.655231mm)) p20
    p21 := point
    fix((25.34601mm, s * -7.229941mm)) p21
    p22 := point
    fix((26.859212mm, s * -5.632964mm)) p22
    p23 := point
    fix((28.206962mm, s * -3.880759mm)) p23
    q2 := spline(p20, p21, p22, p23)
  }
  n3 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
  n3.u parallel(sense: same) std.x
  n3.v parallel(sense: same) std.y
  fix(origin == (0mm, 0mm, 23.6mm)) n3
  in n3 {
    p30 := point
    fix((23.660655mm, s * -8.665405mm)) p30
    p31 := point
    fix((25.374179mm, s * -7.256369mm)) p31
    p32 := point
    fix((26.916563mm, s * -5.68677mm)) p32
    p33 := point
    fix((28.287401mm, s * -3.956226mm)) p33
    q3 := spline(p30, p31, p32, p33)
  }
  face_net := spline(q0, q1, q2, q3)
  ring := solid(std.solids.Drafted(face(foot), from: 0mm, to: 1.8mm, draft: 5deg))
}
hawse_s := Hawse(s: 1)
hawse_p := Hawse(s: -1)
construction ring_axis := line(hawse_s.n0.origin, hawse_s.n3.origin)
param rl: Scalar over (0, 1)
ring_l := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
ring_l.u parallel(sense: same) std.x
ring_l.v parallel(sense: same) std.y
ring_l.origin coincident(t == rl) ring_axis
in ring_l {
  rs := hawse_s.face_net at rl
  rp := hawse_p.face_net at rl
  rs0 := point
  rs1 := point
  rp0 := point
  rp1 := point
  fix((20.56mm, -5.76mm)) rs0
  fix((25.08mm, -0.95mm)) rs1
  fix((20.56mm, 5.76mm)) rp0
  fix((25.08mm, 0.95mm)) rp1
  rs_a := line(rs.k3, rs1)
  rs_b := line(rs1, rs0)
  rs_c := line(rs0, rs.k0)
  rp_a := line(rp.k3, rp1)
  rp_b := line(rp1, rp0)
  rp_c := line(rp0, rp.k0)
  behind_s := face(rs, rs_a, rs_b, rs_c)
  behind_p := face(rp, rp_a, rp_b, rp_c)
}
under_s := solid({ p | some rl: p in behind_s at rl })
under_p := solid({ p | some rl: p in behind_p at rl })
ring_s := solid(hawse_s.ring)
under_s common ring_s
ring_p := solid(hawse_p.ring)
under_p common ring_p

// the well with the hawse pipes' bores already open in it, as its rounds find it: the transom's
// foot, and the rims where the basin's walls meet what is under them (the floor, the ramp, the ridge
// and the foredeck), rounded to 1; then what stands up from them, rounded to 0.6: the bow, and each
// of the transom's sides, on down between the two rounds to a point on the floor (the walls lean, so
// the foot's round starts higher up the transom than the rims' up the side: between the two heights
// the crease is the foot's with the side)
bored := solid(well)
hawse_s.bore union bored
hawse_p.bore union bored
foot := bored.well.basin.over.floor round(r: 1mm) bored.well.stern_solid
rims := bored.well.basin.over round(r: 1mm) bored.well.basin
sided := solid(bored)
sided.bored.well.stern_solid.inside round(r: 0.6mm) sided.bored.well.basin.starboard_part.starboard_well.side_s
sided.bored.well.stern_solid.inside round(r: 0.6mm) sided.bored.well.basin.port_part.port_well.side_p
sided.bored.well.basin.starboard_part.starboard_well.side_s round(r: 0.6mm) sided.bored.well.basin.port_part.port_well.side_p
sided.bored.foot round(r: 0.6mm) sided.bored.well.basin.starboard_part.starboard_well.side_s
sided.bored.foot round(r: 0.6mm) sided.bored.well.basin.port_part.port_well.side_p
sided.bored.foot round(r: 0.6mm) sided.bored.rims

// the deck: the hull under the band and the band, the well cut out
decked := solid(under)
band union decked
sided cut decked

// the gunwale's outer rim, where the hull comes up under the band, one crease round the boat
rimmed := solid(decked)
rimmed.decked.band.side_prism round(r: 0.2mm) rimmed.decked.under
// the gunwale's inner rim, one crease round the well
gunwaled := solid(rimmed)
gunwaled.rimmed.decked.band.side_prism round(r: 0.2mm) gunwaled.rimmed.decked.sided

// the lettering: the shapes engraved 0.3 deep in the keel, the words engraved 0.025 deep in the back
// wall from the room, and the plaque on the transom, its outside faired, the name cut through it
in std.top { keel_text := letters.Keel(from: -1mm, to: 0.3mm) }
words_p := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (-0.026, 0, 0.9997)))
words_p.u parallel(sense: same) std.y
std.z angle(-1.5deg, about: std.y) words_p.v
fix(origin == (-4.798926381mm, 0mm, -0.12566431mm)) words_p
in words_p { words := letters.Wall(from: 0mm, to: 0.125474203mm) }
name_p := plane(u: hint(dir: (0, 1, 0)), v: hint(dir: (-0.383, 0, 0.923)))
name_p.u parallel(sense: same) std.y
std.z angle(-22.529063965deg, about: std.y) name_p.v
fix(origin == (-22.168447032mm, 0mm, -9.195648768mm)) name_p
in name_p { name := letters.Name(from: 0mm, to: 1.5mm) }
in std.front {
  pl0 := point
  fix((-27.456850782mm, 5.153238035mm)) pl0
  pl1 := point
  fix((-27.844209427mm, 6.08894729mm)) pl1
  pl2 := point
  fix((-28.201640811mm, 7.027728854mm)) pl2
  pl3 := point
  fix((-28.512856971mm, 7.97104214mm)) pl3
  pl4 := point
  fix((-28.380808782mm, 4.770744096mm)) pl4
  pl5 := point
  fix((-29.462508753mm, 7.657734795mm)) pl5
  pl6 := point
  fix((-27.943065902mm, 8.159026547mm)) pl6
  pl7 := point
  fix((-26.902475981mm, 5.382734399mm)) pl7
  pl8 := point
  fix((-28.826164316mm, 8.920693922mm)) pl8
  pl9 := point
  fix((-27.074356842mm, 4.229280035mm)) pl9
  pl10 := point
  fix((-25.977208969mm, 9.860615957mm)) pl10
  pl11 := point
  fix((-24.302482841mm, 5.376761853mm)) pl11
  pl_out := line(pl4, pl5)
  pl_top := line(pl5, pl6)
  pl_in := line(pl6, pl7)
  pl_low := line(pl7, pl4)
  slate_side := face(pl_out, pl_top, pl_in, pl_low)
  pl_face := spline(pl0, pl1, pl2, pl3)
  pl_up := line(pl3, pl8)
  pl_a := line(pl8, pl10)
  pl_b := line(pl10, pl11)
  pl_c := line(pl11, pl9)
  pl_down := line(pl9, pl0)
  under_plaque := face(pl_face, pl_up, pl_a, pl_b, pl_c, pl_down)
}
slate := solid(std.solids.Prism(slate_side, from: -7mm, to: 7mm))
slate.pl_low round(r: 0.5mm) slate.near
slate.pl_low round(r: 0.5mm) slate.far
slate.pl_top round(r: 0.5mm) slate.near
slate.pl_top round(r: 0.5mm) slate.far
plaque_in := solid(std.solids.Prism(under_plaque, from: -8mm, to: 8mm))
faced := solid(slate)
plaque_in common faced
plaque := solid(faced)
name.text cut plaque

// the boat: what stands on it, what is cut from that, and the wheel and the plaque set on it
fitted := solid(gunwaled)
fittings union fitted
ring_s union fitted
ring_p union fitted
// the rod holder's foot, one crease round it where it stands on the deck and leans on the transom
footed := solid(fitted)
footed.fitted.fittings.rod_holder round(r: 0.2mm) footed.fitted.gunwaled
opened := solid(footed)
openings cut opened
hawse_s.bore cut opened
hawse_p.bore cut opened
keel_text.text cut opened
words.text cut opened
boat := solid(opened)
wheel union boat
plaque union boat
