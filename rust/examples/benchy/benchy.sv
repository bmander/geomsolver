// #3DBenchy's hull, faired from its waterlines: six horizontal sketches, each the port side's
// control curve at its height (the keel's at z = 0 and the sheer's at 30 are the hull's own edges,
// the four between them the net's). The port side is the sheet faired up through the six, the
// starboard its mirror image about the centreline, the two sharing the stem, and at each
// height the hull's level is bounded by the sides' curves there and the transom between them.
unit mm
use std
use std.place (aligned, faces, leans, vertical)
use std.rounds (round)
use std.solids (cut, union, common)
use letters

// each waterline's height, and its port side's control points from the transom to the stem: the
// keel, the chine, the bilge, the waist, the shoulder and the sheer
lines := [
  {z: 0mm, at: [
    (-25mm, 6.5mm), (-16.6667mm, 7mm), (-6.9503mm, 7.583mm), (1.7017mm, 8.1021mm),
    (3.2739mm, 7.9057mm), (6.123mm, 7.1416mm), (7.4037mm, 6.5734mm), (9.7103mm, 5.1657mm),
    (10.7385mm, 4.3248mm), (12.5589mm, 2.3759mm), (13.3526mm, 1.2664mm), (14mm, 0mm)]},
  {z: 3.3126mm, at: [
    (-26.5778mm, 8.1974mm), (-18.0325mm, 8.9167mm), (-9.028mm, 9.6452mm), (1.0378mm, 10.5289mm),
    (3.0053mm, 10.3968mm), (6.7751mm, 9.5913mm), (8.5783mm, 8.9173mm), (11.9032mm, 7.0927mm),
    (13.4249mm, 5.9417mm), (16.0795mm, 3.2432mm), (17.2123mm, 1.6959mm), (18.1032mm, 0mm)]},
  {z: 9.8611mm, at: [
    (-29.6968mm, 11.553mm), (-20.7326mm, 12.7056mm), (-13.1354mm, 13.7218mm),
    (-0.2746mm, 15.3264mm), (2.4744mm, 15.3214mm), (8.064mm, 14.4341mm), (10.9001mm, 13.5508mm),
    (16.238mm, 10.902mm), (18.7355mm, 9.138mm), (23.0391mm, 4.9578mm), (24.8424mm, 2.5449mm),
    (26.2144mm, 0mm)]},
  {z: 19.9995mm, at: [
    (-30.0748mm, 13.1068mm), (-19.3327mm, 13.9865mm), (-9.056mm, 14.8302mm), (4.8956mm, 15.9701mm),
    (7.7345mm, 15.8089mm), (13.3223mm, 14.6503mm), (16.0694mm, 13.6522mm), (21.1789mm, 10.875mm),
    (23.5392mm, 9.0965mm), (27.6261mm, 4.9346mm), (29.3513mm, 2.5527mm), (30.684mm, 0mm)]},
  {z: 26.6694mm, at: [
    (-30.0249mm, 13.7025mm), (-19.3331mm, 14.2178mm), (-9.1013mm, 14.7116mm), (4.7809mm, 15.3798mm),
    (7.5896mm, 15.1603mm), (13.1236mm, 13.964mm), (15.8475mm, 12.9868mm), (20.9598mm, 10.3203mm),
    (23.3467mm, 8.6314mm), (27.5696mm, 4.6859mm), (29.4046mm, 2.4304mm), (30.8948mm, 0mm)]},
  {z: 30mm, at: [
    (-30mm, 14mm), (-19.3333mm, 14.3333mm), (-9.1239mm, 14.6524mm), (4.7236mm, 15.0851mm),
    (7.5173mm, 14.8365mm), (13.0245mm, 13.6213mm), (15.7367mm, 12.6545mm), (20.8505mm, 10.0433mm),
    (23.2506mm, 8.3992mm), (27.5415mm, 4.5618mm), (29.4311mm, 2.3694mm), (31mm, 0mm)]}
]
repeat row in lines {
  repeat q in row.at {
    pole := fix((q.x, q.y, row.z)) point
  }
  waterline := spline(pole) knots [0, 0, 0, 0, 0.5052094581, 0.5052094581, 0.6289070935, 0.6289070935, 0.752604729, 0.752604729, 0.8763023645, 0.8763023645, 1, 1, 1, 1]
}

port := spline(waterline) knots [0, 0, 0, 0, 0.3388552646, 0.6698607583, 1, 1, 1, 1]
starboard := port mirrored(front)

// the hull's level at v: the plane through the transom's port rail there, bounded by the sides
// there and the transom
param v: Scalar over (0, 1)
lv := plane
lv aligned std.top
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
  sc := fix((-23.0812226811mm, 113.72480466156mm)) point
  sl := fix(x == -40mm) point hint((-40, 12.0406))
  sk := point hint((4.8538, 14.5))
  sb := point hint((9.5619, 21.1638))
  sr := fix(x == 40mm) point hint((40, 30.2904))
  ul := fix(x == -40mm) point hint((-40, 10.3176))
  uk := point hint((5.8961, 13.0292))
  ub := point hint((10.6119, 19.7039))
  ur := fix(x == 40mm) point hint((40, 28.5156))
  ut := fix(y == 60mm) point hint((40, 60))
  uu := fix(y == 60mm) point hint((-40, 60))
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
  bc := fix((-57.94942370201mm, -330.6868313859mm)) point
  bp := fix((-57.94942370201mm, 330.6868313859mm)) point
  mc := fix(x == 6.268561066884mm) point hint((6.2686, 25.5125))
  mp := fix(x == 6.268561066884mm) point hint((6.2686, -25.5125))
  w0 := fix(x == -29.17649931161mm) point hint((-29.1765, 11.0523))
  w1 := fix(x == -29.17649931161mm) point hint((-29.1765, -11.0523))
  w2 := point hint((-1.0086, -14.8517))
  w3 := point hint((38.383, 0))
  w4 := point hint((-1.0086, 14.8517))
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
// support's ends, in the planes square to the side view's bow, each end run on straight along its
// tangent, past the band's own walls aft of x = 6
bow_t := fix(origin == (-6.3185514867mm, 0mm, 21.0731086247mm)) plane
bow_t.u parallel(sense: same) sbow
bow_t.v parallel(sense: same) std.y
in bow_t {
  repeat q in [
    (-12.1895263891mm, -20.3067932973mm), (-3.3018496315mm, -18.7207541149mm),
    (5.5858271261mm, -17.1347149325mm), (14.4735038837mm, -15.5486757501mm),
    (15.5844634784mm, -15.3504208523mm), (16.6844764857mm, -15.0980833361mm),
    (18.0452468246mm, -14.7130291610mm), (18.3166878469mm, -14.6325337331mm),
    (18.7227688719mm, -14.5065225836mm), (18.8580289672mm, -14.4636103433mm),
    (19.1272073403mm, -14.3763827935mm), (19.2612344147mm, -14.3320305825mm),
    (19.4614372446mm, -14.2644085716mm), (19.5280322527mm, -14.2416865130mm),
    (19.6609443607mm, -14.1958813312mm), (19.7272103322mm, -14.1728188064mm),
    (19.9260176999mm, -14.1029210940mm), (20.0586245825mm, -14.0553515193mm),
    (20.4566244825mm, -13.9096895821mm), (20.7221770591mm, -13.8086118920mm),
    (21.2537935952mm, -13.5986547136mm), (21.6528047143mm, -13.4351400724mm),
    (22.0521232162mm, -13.2622775090mm), (22.3183880825mm, -13.1449272732mm),
    (22.4513725419mm, -13.0852802254mm), (22.7169305402mm, -12.9640763212mm),
    (22.8495212475mm, -12.9025113344mm), (23.0481179225mm, -12.8087077265mm),
    (23.1142779095mm, -12.7771919544mm), (23.2461056438mm, -12.7138765310mm),
    (23.3118227299mm, -12.6820521887mm), (23.6394302209mm, -12.5221046365mm),
    (23.8983883067mm, -12.3915084579mm), (24.6660528511mm, -11.9919770539mm),
    (25.1656572026mm, -11.7154415378mm), (25.8977571864mm, -11.2865420088mm),
    (26.1388813727mm, -11.1411912585mm), (26.6155084427mm, -10.8459708492mm),
    (26.8510256195mm, -10.6961287604mm), (28.0145637952mm, -9.9355937276mm),
    (28.9017060064mm, -9.2925902910mm), (29.9579462914mm, -8.4493565392mm),
    (30.1665612957mm, -8.2787379707mm), (30.4240694256mm, -8.0630602430mm),
    (30.4753976851mm, -8.0198135348mm), (30.5777724077mm, -7.9330431702mm),
    (30.7311242474mm, -7.8022859344mm), (30.8838382182mm, -7.6697147178mm),
    (31.0868772186mm, -7.4913248817mm), (31.1880666623mm, -7.4013533478mm),
    (31.3900671050mm, -7.2195674503mm), (31.6925553927mm, -6.9440672118mm),
    (31.9934231874mm, -6.6600090479mm), (32.3929454585mm, -6.2734459400mm),
    (32.5919052415mm, -6.0762765964mm), (32.8394892384mm, -5.8248061452mm),
    (32.8889959461mm, -5.7742135300mm), (32.9875473416mm, -5.6728881275mm),
    (33.1347557825mm, -5.5206146879mm), (33.2801180757mm, -5.3674930647mm),
    (33.4723108039mm, -5.1625908042mm), (33.6152382356mm, -5.0083595562mm),
    (33.7563586018mm, -4.8533112893mm), (33.8500393491mm, -4.7497658696mm),
    (34.0831711934mm, -4.4905385476mm), (34.3124960833mm, -4.2277324436mm),
    (34.8556482289mm, -3.5902029700mm), (35.2080308000mm, -3.1560531609mm),
    (35.7218773566mm, -2.4910118959mm), (35.9751016349mm, -2.1550230141mm),
    (36.2640224785mm, -1.7569323814mm), (36.4068378562mm, -1.5563454766mm),
    (36.4778316024mm, -1.4556643294mm), (36.5132246064mm, -1.4052265051mm),
    (36.5308950901mm, -1.3799832370mm), (36.5397238208mm, -1.3673555084mm),
    (36.5435061666mm, -1.3619423181mm), (36.5460274201mm, -1.3583332341mm),
    (36.5473041058mm, -1.3565053275mm), (36.5485477242mm, -1.3547244076mm),
    (36.6859813158mm, -1.1579130500mm), (36.7933048973mm, -0.9429054127mm),
    (36.8668751515mm, -0.7128357483mm), (36.9404594169mm, -0.4827222679mm),
    (36.9780930126mm, -0.2441277833mm), (36.9783137152mm, -0.0021254361mm),
    (36.9787562160mm, 0.4830808011mm), (36.8257482066mm, 0.9577602985mm),
    (36.5485477242mm, 1.3547244076mm), (36.5460040107mm, 1.3583671467mm),
    (36.5435018531mm, 1.3619488927mm), (36.5384543164mm, 1.3691714454mm),
    (36.5308810323mm, 1.3800037911mm), (36.5131961814mm, 1.4052688798mm),
    (36.4777710539mm, 1.4557575134mm), (36.4066990384mm, 1.5565685611mm),
    (36.2636675084mm, 1.7575254224mm), (35.9740507843mm, 2.1567753560mm),
    (35.3805732182mm, 2.9445971564mm), (34.6696199607mm, 3.8204527611mm),
    (34.0651835849mm, 4.5119952266mm), (33.8283977948mm, 4.7747398957mm),
    (33.7333382948mm, 4.8795788244mm), (33.6856160258mm, 4.9318908022mm),
    (33.5420845064mm, 5.0882683823mm), (33.4459647323mm, 5.1917169283mm),
    (33.3011493224mm, 5.3456968597mm), (33.2527720116mm, 5.3968251361mm),
    (33.1558080788mm, 5.4986865763mm), (33.1072336878mm, 5.5494072374mm),
    (32.9607667713mm, 5.7014350908mm), (32.6652750289mm, 6.0045041951mm),
    (32.3620503969mm, 6.3045206246mm), (31.9507760806mm, 6.7016692560mm),
    (31.7415402372mm, 6.8987188733mm), (31.4222721417mm, 7.1920092311mm),
    (31.3149416677mm, 7.2893849417mm), (31.0984454604mm, 7.4833390220mm),
    (30.9893307783mm, 7.5798693416mm), (30.7696559741mm, 7.7717514487mm),
    (30.6590524678mm, 7.8671432770mm), (30.4919912543mm, 8.0093984933mm),
    (30.4360763027mm, 8.0567084469mm), (30.3241537398mm, 8.1507955644mm),
    (30.2681218096mm, 8.1975944473mm), (29.9876136652mm, 8.4303740115mm),
    (29.7620993043mm, 8.6127221312mm), (29.3089306187mm, 8.9698105733mm),
    (28.8535958065mm, 9.3192245326mm), (28.3943606073mm, 9.6540678505mm),
    (27.9332189959mm, 9.9817334985mm), (27.4701792385mm, 10.3022323158mm),
    (27.0034285005mm, 10.6085040186mm), (26.5348448286mm, 10.9076376194mm),
    (26.2997723694mm, 11.0538530751mm), (25.8278676582mm, 11.3392894048mm),
    (25.1174721173mm, 11.7570847464mm), (24.3997974279mm, 12.1441016201mm),
    (23.6777735112mm, 12.5110705166mm), (23.4363746213mm, 12.6300529658mm),
    (23.1337727491mm, 12.7746522188mm), (23.0732468576mm, 12.8033463490mm),
    (22.9519025862mm, 12.8604314960mm), (22.7694218377mm, 12.9456168588mm),
    (22.5242480850mm, 13.0574140554mm), (22.3389551649mm, 13.1399037896mm),
    (22.2151111953mm, 13.1945928416mm), (22.1530412113mm, 13.2217807078mm),
    (21.9661902830mm, 13.3029645944mm), (21.5900660959mm, 13.4637430026mm),
    (21.2065982968mm, 13.6196153781mm), (20.6886452478mm, 13.8228419696mm),
    (20.4263662076mm, 13.9222007548mm), (20.0942483895mm, 14.0433226463mm),
    (20.0275501428mm, 14.0674183164mm), (19.8940283796mm, 14.1151792942mm),
    (19.6937401746mm, 14.1861044504mm), (19.2263721009mm, 14.3466137026mm),
    (18.8257555948mm, 14.4757589037mm), (18.4919377361mm, 14.5788130406mm),
    (18.4251991764mm, 14.5991872375mm), (18.2915698093mm, 14.6395369863mm),
    (18.0909154548mm, 14.6994565711mm), (17.8896311330mm, 14.7575637320mm),
    (17.2172849923mm, 14.9472295666mm), (16.6748757386mm, 15.0858963014mm),
    (15.5810195117mm, 15.3371756945mm), (15.0295561998mm, 15.4497325653mm),
    (14.4734327473mm, 15.5488106240mm), (5.5754575073mm, 17.1340595632mm),
    (-3.3225177327mm, 18.7193085024mm), (-12.2204929727mm, 20.3045574416mm)
  ] {
    top_at := fix(q) point
  }
  wt := spline(top_at) knots [-1, -1, -1, -1, 0, 0, 0, 0.125, 0.125, 0.15625, 0.15625, 0.171875, 0.171875, 0.1875, 0.1875, 0.1953125, 0.1953125, 0.203125, 0.203125, 0.21875, 0.21875, 0.25, 0.25, 0.28125, 0.296875, 0.296875, 0.3125, 0.3125, 0.328125, 0.328125, 0.3359375, 0.3359375, 0.34375, 0.34375, 0.375, 0.375, 0.4375, 0.4375, 0.46875, 0.46875, 0.5, 0.5, 0.625, 0.625, 0.65625, 0.65625, 0.6640625, 0.6640625, 0.671875, 0.6875, 0.6875, 0.703125, 0.703125, 0.71875, 0.75, 0.75, 0.78125, 0.78125, 0.7890625, 0.7890625, 0.796875, 0.8125, 0.8125, 0.828125, 0.8359375, 0.8359375, 0.84375, 0.875, 0.875, 0.9375, 0.9375, 0.96875, 0.984375, 0.9921875, 0.99609375, 0.998046875, 0.9990234375, 0.99951171875, 0.999755859375, 0.999755859375, 1, 1, 1, 1.25, 1.25, 1.25, 1.5, 1.5, 1.5, 2, 2, 2, 2.00048828125, 2.00048828125, 2.0009765625, 2.001953125, 2.00390625, 2.0078125, 2.015625, 2.03125, 2.0625, 2.125, 2.15625, 2.1640625, 2.1640625, 2.171875, 2.171875, 2.1875, 2.1875, 2.1953125, 2.1953125, 2.203125, 2.203125, 2.21875, 2.25, 2.25, 2.28125, 2.28125, 2.296875, 2.296875, 2.3125, 2.3125, 2.328125, 2.328125, 2.3359375, 2.3359375, 2.34375, 2.34375, 2.375, 2.375, 2.40625, 2.4375, 2.4375, 2.46875, 2.5, 2.5, 2.53125, 2.53125, 2.5625, 2.625, 2.625, 2.65625, 2.65625, 2.6640625, 2.6640625, 2.671875, 2.6875, 2.6953125, 2.6953125, 2.703125, 2.703125, 2.71875, 2.75, 2.75, 2.78125, 2.78125, 2.7890625, 2.7890625, 2.796875, 2.8125, 2.84375, 2.84375, 2.8515625, 2.8515625, 2.859375, 2.875, 2.875, 2.9375, 2.9375, 3, 3, 3, 4, 4, 4, 4]
}
bow_b := fix(origin == (-2.8720688576mm, 0mm, 9.5786857385mm)) plane
bow_b aligned bow_t
in bow_b {
  repeat q in [
    (-3.8537719147mm, -21.4029962108mm), (3.5366259773mm, -19.1588708868mm),
    (10.9270238693mm, -16.9147455628mm), (18.3174217613mm, -14.6706202388mm),
    (19.2412214978mm, -14.3901045733mm), (20.1469405358mm, -14.0717057816mm),
    (21.2569275482mm, -13.6279921956mm), (21.4778169425mm, -13.5369645863mm),
    (21.8074945187mm, -13.3970197307mm), (21.9170304266mm, -13.3498349927mm),
    (22.1365393183mm, -13.2539721088mm), (22.2464025608mm, -13.2053311847mm),
    (22.4113544938mm, -13.1312892972mm), (22.4663642702mm, -13.1064276359mm),
    (22.5764346451mm, -13.0563400755mm), (22.6315753802mm, -13.0310818914mm),
    (22.7964059468mm, -12.9550259111mm), (22.9054163154mm, -12.9039846942mm),
    (23.2298617104mm, -12.7499180300mm), (23.4427418918mm, -12.6459999043mm),
    (23.8615682094mm, -12.4355664775mm), (24.1705798181mm, -12.2760017987mm),
    (24.4721154157mm, -12.1141800978mm), (24.6714986429mm, -12.0058369065mm),
    (24.7705457565mm, -11.9513512338mm), (24.9674718739mm, -11.8417254092mm),
    (25.0653335603mm, -11.7865934581mm), (25.2112345861mm, -11.7034344334mm),
    (25.2597102703mm, -11.6756431689mm), (25.3567642755mm, -11.6197046583mm),
    (25.4052928294mm, -11.5915823176mm), (25.6479388163mm, -11.4502002214mm),
    (25.8420593510mm, -11.3346164800mm), (26.4243826884mm, -10.9804635363mm),
    (26.8124440197mm, -10.7343574999mm), (27.3935613451mm, -10.3493594182mm),
    (27.5871325874mm, -10.2184269139mm), (27.9738398058mm, -9.9511635295mm),
    (28.1669449034mm, -9.8147779951mm), (29.1314458668mm, -9.1194948497mm),
    (29.8985793173mm, -8.5189941193mm), (30.8476967697mm, -7.7055421889mm),
    (31.0370282213mm, -7.5397071250mm), (31.2730090827mm, -7.3283605998mm),
    (31.3201872811mm, -7.2858744549mm), (31.4144054446mm, -7.2005534131mm),
    (31.5551923534mm, -7.0723406693mm), (31.6943671548mm, -6.9434452708mm),
    (31.8785163115mm, -6.7709971972mm), (31.9699453424mm, -6.6844206274mm),
    (32.1510667740mm, -6.5110108436mm), (32.4200573156mm, -6.2506007734mm),
    (32.6810854298mm, -5.9894267910mm), (33.0223173357mm, -5.6408039689mm),
    (33.1895143179mm, -5.4662752920mm), (33.3943592626mm, -5.2480004362mm),
    (33.4350745958mm, -5.2043882685mm), (33.5164438080mm, -5.1167888765mm),
    (33.6383304220mm, -4.9849029333mm), (33.7597063608mm, -4.8515493475mm),
    (33.9210709841mm, -4.6724274793mm), (34.0417413422mm, -4.5370977386mm),
    (34.1618649635mm, -4.4002722098mm), (34.2418239745mm, -4.3087213088mm),
    (34.4415247181mm, -4.0788745614mm), (34.6378396421mm, -3.8469525581mm),
    (35.1024954972mm, -3.2863414125mm), (35.4036345448mm, -2.9073030085mm),
    (35.8425642005mm, -2.3309355209mm), (36.0588516234mm, -2.0408135408mm),
    (36.3055637266mm, -1.6989038837mm), (36.4275201421mm, -1.5270968049mm),
    (36.4881496256mm, -1.4409813242mm), (36.5183773830mm, -1.3978707788mm),
    (36.5334695434mm, -1.3763023298mm), (36.5410101976mm, -1.3655148146mm),
    (36.5442407442mm, -1.3608908890mm), (36.5463941837mm, -1.3578081153mm),
    (36.5474544196mm, -1.3562900713mm), (36.5485477242mm, -1.3547244076mm),
    (36.6859813158mm, -1.1579130500mm), (36.7933048973mm, -0.9429054127mm),
    (36.8668751515mm, -0.7128357483mm), (36.9404594169mm, -0.4827222679mm),
    (36.9780930126mm, -0.2441277833mm), (36.9783137152mm, -0.0021254361mm),
    (36.9787562161mm, 0.4830808011mm), (36.8257482065mm, 0.9577602985mm),
    (36.5485477242mm, 1.3547244076mm), (36.5464306635mm, 1.3577561038mm),
    (36.5442469896mm, 1.3608822212mm), (36.5399444253mm, 1.3670395338mm),
    (36.5334892402mm, 1.3762742980mm), (36.5184177722mm, 1.3978136488mm),
    (36.4882373608mm, 1.4408586232mm), (36.4277266578mm, 1.5268136779mm),
    (36.3061058964mm, 1.6981843304mm), (36.0604682902mm, 2.0387687718mm),
    (35.5596196304mm, 2.7113180593mm), (34.9653895712mm, 3.4602804660mm),
    (34.4649278518mm, 4.0528987811mm), (34.2696209417mm, 4.2782836369mm),
    (34.1912725973mm, 4.3682340685mm), (34.1520057351mm, 4.4130853551mm),
    (34.0337120621mm, 4.5475051070mm), (33.9541375058mm, 4.6369986769mm),
    (33.8336937147mm, 4.7710466099mm), (33.7933650037mm, 4.8156967328mm),
    (33.7123440935mm, 4.9049301308mm), (33.6716327241mm, 4.9495330022mm),
    (33.5496281126mm, 5.0825237568mm), (33.3054831872mm, 5.3459392692mm),
    (33.0610506505mm, 5.6018289046mm), (32.7350910364mm, 5.9366230721mm),
    (32.5721595694mm, 6.1008616714mm), (32.3278177890mm, 6.3424348659mm),
    (32.2463882090mm, 6.4221728849mm), (32.0835883215mm, 6.5801034999mm),
    (32.0021665195mm, 6.6583445629mm), (31.8389930173mm, 6.8136710544mm),
    (31.7572850778mm, 6.8907160945mm), (31.6345513845mm, 7.0053692289mm),
    (31.5936470500mm, 7.0434039706mm), (31.5114864438mm, 7.1194268293mm),
    (31.4702547023mm, 7.1573930387mm), (31.2633353202mm, 7.3469911001mm),
    (31.0953582581mm, 7.4979119008mm), (30.7544781470mm, 7.7981376364mm),
    (30.4086572214mm, 8.0967607234mm), (30.0526434048mm, 8.3915564926mm),
    (29.6915511581mm, 8.6844115481mm), (29.3253675255mm, 8.9753089012mm),
    (28.9488582354mm, 9.2621088535mm), (28.5670574349mm, 9.5467459613mm),
    (28.3733666133mm, 9.6877534745mm), (27.9806609237mm, 9.9675149672mm),
    (27.3834576795mm, 10.3835688862mm), (26.7610484606mm, 10.7879889357mm),
    (26.1207196545mm, 11.1833811323mm), (25.9042891492mm, 11.3136726143mm),
    (25.6298980313mm, 11.4745207604mm), (25.5747689376mm, 11.5066197978mm),
    (25.4644492255mm, 11.5704426973mm), (25.2989175087mm, 11.6655949854mm),
    (25.0780080894mm, 11.7901491161mm), (24.9121878039mm, 11.8818468748mm),
    (24.8016115708mm, 11.9425990514mm), (24.7462935958mm, 11.9727925302mm),
    (24.5805574470mm, 12.0626813923mm), (24.2497343541mm, 12.2398033444mm),
    (23.9209457251mm, 12.4091198164mm), (23.4845217858mm, 12.6282200767mm),
    (23.2672612064mm, 12.7343951692mm), (22.9970380640mm, 12.8632063711mm),
    (22.9431225825mm, 12.8887473050mm), (22.8351220681mm, 12.9395608489mm),
    (22.6726830418mm, 13.0154500594mm), (22.2905800829mm, 13.1901738138mm),
    (21.9577487225mm, 13.3357922208mm), (21.6773961713mm, 13.4547124626mm),
    (21.6211390949mm, 13.4783880787mm), (21.5085693055mm, 13.5254070061mm),
    (21.3396028487mm, 13.5954480235mm), (21.1703016830mm, 13.6640294972mm),
    (20.6052275606mm, 13.8894166287mm), (20.1508681290mm, 14.0596179452mm),
    (19.2375624395mm, 14.3798630554mm), (18.7786435003mm, 14.5299998497mm),
    (18.3175418458mm, 14.6704057797mm), (10.9399153738mm, 16.9169006597mm),
    (3.5622889018mm, 19.1633955397mm), (-3.8153375702mm, 21.4098904197mm)
  ] {
    low_at := fix(q) point
  }
  wb := spline(low_at) knots [-1, -1, -1, -1, 0, 0, 0, 0.125, 0.125, 0.15625, 0.15625, 0.171875, 0.171875, 0.1875, 0.1875, 0.1953125, 0.1953125, 0.203125, 0.203125, 0.21875, 0.21875, 0.25, 0.25, 0.28125, 0.296875, 0.296875, 0.3125, 0.3125, 0.328125, 0.328125, 0.3359375, 0.3359375, 0.34375, 0.34375, 0.375, 0.375, 0.4375, 0.4375, 0.46875, 0.46875, 0.5, 0.5, 0.625, 0.625, 0.65625, 0.65625, 0.6640625, 0.6640625, 0.671875, 0.6875, 0.6875, 0.703125, 0.703125, 0.71875, 0.75, 0.75, 0.78125, 0.78125, 0.7890625, 0.7890625, 0.796875, 0.8125, 0.8125, 0.828125, 0.8359375, 0.8359375, 0.84375, 0.875, 0.875, 0.9375, 0.9375, 0.96875, 0.984375, 0.9921875, 0.99609375, 0.998046875, 0.9990234375, 0.99951171875, 0.999755859375, 0.999755859375, 1, 1, 1, 1.25, 1.25, 1.25, 1.5, 1.5, 1.5, 2, 2, 2, 2.00048828125, 2.00048828125, 2.0009765625, 2.001953125, 2.00390625, 2.0078125, 2.015625, 2.03125, 2.0625, 2.125, 2.15625, 2.1640625, 2.1640625, 2.171875, 2.171875, 2.1875, 2.1875, 2.1953125, 2.1953125, 2.203125, 2.203125, 2.21875, 2.25, 2.25, 2.28125, 2.28125, 2.296875, 2.296875, 2.3125, 2.3125, 2.328125, 2.328125, 2.3359375, 2.3359375, 2.34375, 2.34375, 2.375, 2.375, 2.40625, 2.4375, 2.4375, 2.46875, 2.5, 2.5, 2.53125, 2.53125, 2.5625, 2.625, 2.625, 2.65625, 2.65625, 2.6640625, 2.6640625, 2.671875, 2.6875, 2.6953125, 2.6953125, 2.703125, 2.703125, 2.71875, 2.75, 2.75, 2.78125, 2.78125, 2.7890625, 2.7890625, 2.796875, 2.8125, 2.84375, 2.84375, 2.8515625, 2.8515625, 2.859375, 2.875, 2.875, 2.9375, 2.9375, 3, 3, 3, 4, 4, 4, 4]
}
bw := spline(wt, wb)
// the support at `w` along the bow's normal: the walls' outline there, closed across
construction bow_axis := line(bow_t.origin, bow_b.origin)
param w: Scalar over (0, 1)
lw := plane
lw aligned bow_t
lw.origin coincident(t == w) bow_axis
in lw {
  c := bw at w
  g := face(c, -> close)
}
bow_support := solid({ p | some w: p in g at w })

// aft of x = 6 the band is the section's and the plan's alone; at the bow, within the support and
// within each side's cylinder of 79.2 about the bow's normal
in std.top {
  repeat q in [(-40mm, -40mm), (6mm, -40mm), (6mm, 40mm), (-40mm, 40mm)] {
    ass := fix(q) point
  }
  aft_box := face(ass, -> close)
}
aft_block := solid(std.solids.Prism(aft_box, from: 0mm, to: 40mm))
in bow_b {
  cyc := fix((5.7430381827mm, 63.3248254408mm)) point
  cyd := fix((3.5360586093mm, -63.0076134555mm)) point
  cy_s := radius(79.2mm) circle(center: cyc)
  cy_p := radius(79.2mm) circle(center: cyd)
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

// the deck well's walls, faired from seven waterlines as the hull is: each its height and the
// starboard wall's control points from aft of the transom's inside to past the stem, where the wall
// crosses the centreline; the port wall is their mirror image
well_lines := [
  {z: 8mm, at: [
    (-31.038209mm, -7.822608mm), (-29.419771mm, -7.989951mm), (-27.417474mm, -8.196414mm),
    (-17.666049mm, -9.203375mm), (-9.862226mm, -9.998481mm), (-0.942737mm, -10.934892mm),
    (1.150662mm, -11.095368mm), (5.509035mm, -10.821799mm), (11.438565mm, -8.789112mm),
    (16.579488mm, -5.071226mm), (19.068394mm, -1.881789mm), (20.112923mm, -0.159619mm),
    (20.276243mm, 0.115899mm), (20.389172mm, 0.300294mm)]},
  {z: 8.7666666667mm, at: [
    (-31.339586mm, -8.116137mm), (-29.796582mm, -8.27961mm), (-27.727977mm, -8.498196mm),
    (-18.048006mm, -9.521981mm), (-10.300144mm, -10.327961mm), (-1.096273mm, -11.314328mm),
    (1.058262mm, -11.498325mm), (5.646195mm, -11.24249mm), (11.851125mm, -9.138885mm),
    (17.138674mm, -5.244837mm), (19.751693mm, -1.933614mm), (20.817902mm, -0.168476mm),
    (20.988671mm, 0.103709mm), (21.097477mm, 0.287184mm)]},
  {z: 10.7666666667mm, at: [
    (-31.878148mm, -8.887919mm), (-30.234466mm, -9.070589mm), (-28.301251mm, -9.285803mm),
    (-18.25811mm, -10.40354mm), (-10.578199mm, -11.263935mm), (-0.771162mm, -12.347871mm),
    (1.602924mm, -12.516718mm), (6.247727mm, -12.219278mm), (12.872251mm, -10.058203mm),
    (18.855046mm, -5.78128mm), (21.64475mm, -2.203123mm), (22.84596mm, -0.209803mm),
    (22.967453mm, 0.005006mm), (23.099133mm, 0.219194mm)]},
  {z: 13.8mm, at: [
    (-32.405671mm, -9.711966mm), (-30.723943mm, -9.890931mm), (-28.862143mm, -10.092079mm),
    (-18.481326mm, -11.196094mm), (-10.385803mm, -12.077246mm), (-0.175639mm, -13.158892mm),
    (2.181971mm, -13.348561mm), (7.289097mm, -13.100887mm), (14.514584mm, -10.705854mm),
    (20.703471mm, -6.154821mm), (23.795907mm, -2.237605mm), (25.038303mm, -0.19068mm),
    (25.190621mm, 0.046807mm), (25.308645mm, 0.245501mm)]},
  {z: 20.0333333333mm, at: [
    (-32.64889mm, -10.911442mm), (-30.865438mm, -11.06214mm), (-29.206759mm, -11.198901mm),
    (-17.779381mm, -12.160992mm), (-8.338528mm, -12.940086mm), (2.501871mm, -13.829232mm),
    (5.056941mm, -13.993745mm), (10.478056mm, -13.469729mm), (17.556176mm, -10.876553mm),
    (23.831836mm, -6.268961mm), (26.897996mm, -2.312282mm), (28.21107mm, -0.115473mm),
    (28.306411mm, 0.053786mm), (28.451426mm, 0.29349mm)]},
  {z: 25.0333333333mm, at: [
    (-32.561629mm, -11.366358mm), (-30.757527mm, -11.469934mm), (-29.127669mm, -11.560162mm),
    (-17.545605mm, -12.217789mm), (-7.932546mm, -12.746012mm), (2.780504mm, -13.34637mm),
    (5.329725mm, -13.36885mm), (10.548136mm, -12.896828mm), (17.720836mm, -10.380174mm),
    (23.974814mm, -5.837045mm), (27.146227mm, -2.026904mm), (28.481562mm, 0.013013mm),
    (28.653966mm, 0.274686mm), (28.76963mm, 0.451157mm)]},
  {z: 29mm, at: [
    (-32.629358mm, -11.812956mm), (-30.832652mm, -11.88084mm), (-29.186674mm, -11.9433mm),
    (-17.663586mm, -12.373451mm), (-8.117253mm, -12.724384mm), (2.616058mm, -13.10956mm),
    (5.168476mm, -13.144675mm), (10.475152mm, -12.577031mm), (17.558821mm, -9.907939mm),
    (23.926924mm, -5.581967mm), (27.202273mm, -1.887118mm), (28.631076mm, 0.103045mm),
    (28.775441mm, 0.304309mm), (28.921699mm, 0.509459mm)]}
]
repeat row in well_lines {
  repeat q in row.at {
    well_pole := fix((q.x, q.y, row.z)) point
  }
  well_line := spline(well_pole) knots [0, 0, 0, 0, 0.0845292864, 0.0845292864, 0.5328761091, 0.5328761091, 0.5567990581, 0.6523343616, 0.7719947417, 0.8906901188, 0.9889865794, 0.9889865794, 1, 1, 1, 1]
}
well_starboard := spline(well_line) knots [0, 0, 0, 0, 0.1095238095, 0.2857142857, 0.4333333333, 1, 1, 1, 1]
well_port := well_starboard mirrored(front)

// the well's level at h: each side's region, from its wall to a line past the centreline
well_foot := fix((0mm, 0mm, 8mm)) point
well_head := fix((0mm, 0mm, 29mm)) point
construction well_axis := line(well_foot, well_head)
param h: Scalar over (0, 1)
wl := plane
wl aligned std.top
wl.origin coincident(t == h) well_axis
in wl {
  side_s := well_starboard at h
  side_p := well_port at h
  sa := fix(y == 2mm) point hint((-29, 2))
  sn := fix(y == 2mm) point hint((25, 2))
  pa := fix(y == -2mm) point hint((-29, -2))
  pn := fix(y == -2mm) point hint((25, -2))
  sa vertical side_s.k0
  sn vertical side_s.k13
  pa vertical side_p.k0
  pn vertical side_p.k13
  a_side := face(side_s, sn, sa, side_s.k0)
  b_side := face(side_p, pn, pa, side_p.k0)
}
starboard_well := solid({ p | some h: p in a_side at h })
port_well := solid({ p | some h: p in b_side at h })

// each side cut off at the centreline: the two walls cross at the stem
in std.top {
  repeat q in [
    (-40mm, 0mm), (40mm, 0mm), (40mm, -40mm), (-40mm, -40mm), (40mm, 40mm), (-40mm, 40mm)
  ] {
    hs := fix(q) point
  }
  starboard_half := face(hs[0], hs[3], hs[2], hs[1], -> close)
  port_half := face(hs[0], hs[1], hs[4], hs[5], -> close)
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
  repeat q in [
    (-40mm, 8.5mm), (6mm, 8.5mm), (10.239089mm, 14.5mm), (40mm, 23.423498mm), (40mm, 60mm),
    (-40mm, 60mm)
  ] {
    d := fix(q) point
  }
  (floor := line(d[0], d[1])) -> (well_ramp := line(d[1], d[2])) -> (ridge := round(r: 1mm)) -> (foredeck := line(d[2], d[3])) ->
    (dfore := line(d[3], d[4])) -> (dtop := line(d[4], d[5])) -> (daft := line(d[5], d[0]))
  over_deck := face(floor, well_ramp, ridge, foredeck, dfore, dtop, daft)
  repeat q in [
    (-25.411115mm, 5mm), (-25.84161mm, 6.40217mm), (-26.272105mm, 7.80434mm),
    (-26.7026mm, 9.20651mm), (-26.8341mm, 9.63482mm), (-26.9536mm, 10.0611mm),
    (-27.0673mm, 10.5155mm), (-27.0748mm, 10.5456mm), (-27.0822mm, 10.5757mm),
    (-29.493494mm, 20.3838mm), (-31.904787mm, 30.1919mm), (-34.316081mm, 40mm)
  ] {
    ts := fix(q) point
  }
  inside := spline(ts) knots [-1, -1, -1, -1, 0, 0, 0, 0.934, 0.934, 1, 1, 1, 2, 2, 2, 2]
  past0 := fix((-40mm, 40mm)) point
  past1 := fix((-40mm, 5mm)) point
  aft_of := face(inside, past0, past1, ts[0])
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
  e0 := fix(y == 8mm) point hint((-7, 8))
  e1 := fix(y == 8mm) point hint((11, 8))
  e2 := point hint((13.4, 40.3))
  e3 := point hint((-7.8, 38.2))
  hfloor := line(e0, e1)
  hfront := line(e1, e2)
  hroof := line(e2, e3)
  hback := line(e0, e3)
  std.z angle(1.5deg) hback
  std.z angle(4.5deg) hfront
  std.x angle(174.5deg) hroof
  std.front.origin distance(6.7751mm) hback
  std.front.origin distance(10.299188mm) hfront
  std.front.origin distance(38.797439mm) hroof
  house_side := face(hfloor, hfront, hroof, hback)
  i0 := fix(y == 8.5mm) point hint((-5, 8.5))
  i1 := fix(y == 8.5mm) point hint((6.5, 8.5))
  i2 := fix(y == 20.5mm) point hint((7.4, 20.5))
  i3 := fix(y == 20.5mm) point hint((9.9, 20.5))
  i4 := fix(y == 36.6136507mm) point hint((11.2, 36.6))
  i5 := fix(y == 36.6136507mm) point hint((-5.7, 36.6))
  sole := line(i0, i1)
  console := line(i1, i2)
  shelf := line(i2, i3)
  ifront := line(i3, i4)
  ceiling := line(i4, i5)
  iback := line(i0, i5)
  iback parallel hback
  iback distance(2mm) hback
  ifront parallel hfront
  ifront distance(2mm) hfront
  console parallel hfront
  std.front.origin distance(5.806895mm) console
  room_side := face(sole, console, shelf, ifront, ceiling, iback)
}
// the starboard side of the wheelhouse: the plane of its wall, u forward and v up it,
// its origin the centre of the door's arch; narrowing forward 1 in 18 and leaning out 1.5; what of
// the house and of its room is within it, the doorway through it, its jambs tangent to its arch,
// and the frame standing 0.3 proud round it
component Side() {
  w := fix(origin == (2.0594075mm, -8.0000565mm, 27.4411386mm)) plane
  w faces(turn: -3.17983deg, lean: 1.5deg) std.front
  in w {
    repeat q in [(-40mm, -40mm), (40mm, -40mm), (40mm, 40mm), (-40mm, 40mm)] {
      b := fix(q) point
    }
    all := face(b, -> close)
    c := fix((0mm, 0mm)) point
    j0 := fix((-4.03028mm, -19.02619mm)) point
    j1 := fix((2.98769mm, -19.02619mm)) point
    j2 := point hint((4.49, -0.36))
    j3 := point hint((-4.5, -0.11))
    arch := radius(4.5mm) circle(center: c)
    sill := line(j0, j1)
    fore := line(j1, j2)
    head := line(j2, j3)
    aft := line(j3, j0)
    j2 coincident arch
    j3 coincident arch
    fore tangent(at: p2) arch
    aft tangent(at: p1) arch
    jambs := face(sill, fore, head, aft)
    f0 := fix((-5.52049mm, -19.43995mm)) point
    f1 := fix((4.4593mm, -19.43995mm)) point
    f2 := point hint((5.98, -0.48))
    f3 := point hint((-6, -0.15))
    round_arch := radius(6mm) circle(center: c)
    ffoot := line(f0, f1)
    ffore := line(f1, f2)
    fhead := line(f2, f3)
    faft := line(f3, f0)
    f2 coincident round_arch
    f3 coincident round_arch
    ffore tangent(at: p2) round_arch
    faft tangent(at: p1) round_arch
    trim := face(ffoot, ffore, fhead, faft)
  }
  in std.top {
    repeat q in [(-40mm, -40mm), (40mm, -40mm), (40mm, 40mm), (-40mm, 40mm)] {
      t := fix(q) point
    }
    over_all := face(t, -> close)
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
starboard_side := Side()
port_side := Side() mirrored(front)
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
roof_p := fix(origin == (-3.43103217mm, 0mm, 35.63261385mm)) plane
roof_p faces(turn: -5.5deg, lean: 0deg) std.top
in roof_p {
  repeat q in [
    (-5.288448mm, -8.60578286mm), (17.710106mm, -9.93540623mm), (17.710106mm, 9.93540623mm),
    (-5.288448mm, 8.60578286mm)
  ] {
    rss := fix(q) point
  }
  eaves := (eave_s := line(rss[0], rss[1])) -> round(r: 1.4mm) -> (eave_f := line(rss[1], rss[2])) -> round(r: 1.4mm) ->
    (eave_p := line(rss[2], rss[3])) -> round(r: 1.4mm) -> (eave_a := line(rss[3], rss[0])) -> round(r: 1.4mm) -> close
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
  repeat q in [(-half, low), (half, low), (half, high), (-half, high)] { p := fix(q) point }
  outline := (l0 := line(p[0], p[1])) -> round(r: 0.5mm) -> (l1 := line(p[1], p[2])) -> round(r: 0.5mm) ->
    (l2 := line(p[2], p[3])) -> round(r: 0.5mm) -> (l3 := line(p[3], p[0])) -> round(r: 0.5mm) -> close
}
front_p := fix(origin == (10.03092mm, 0mm, 0mm)) plane
front_p leans(by: 4.5deg) std.side
in front_p { fw := Window(half: 6.75mm, low: 23.2343mm, high: 35.7642mm) }
front_frame := solid(std.solids.Prism(fw.outline, from: 0mm, to: 0.59919mm))
glass_p := fix(origin == (9mm, 0mm, 0mm)) plane
glass_p aligned std.side
in glass_p { fo := Window(half: 5.25mm, low: 24.6109335mm, high: 34.1116481mm) }
front_window := solid(std.solids.Prism(fo.outline, from: 0mm, to: 7mm))
back_p := fix(origin == (-7.7906516mm, 0mm, 27.2333024mm)) plane
back_p leans(by: -1.5deg) std.side
in back_p {
  bwc := fix((0mm, 0mm)) point
  bw_ring := radius(6mm) circle(center: bwc)
  bw_hole := radius(4.5mm) circle(center: bwc)
}
back_frame := solid(std.solids.Prism(face(bw_ring), from: 0mm, to: 1mm))
back_window := solid(std.solids.Prism(face(bw_hole), from: -10.7mm, to: 9.3mm))

// the chimney, tapering 2 from 2.75 up to its cap, the cap's rims rounded to 0.3, the lower on into
// the flank by as much again; and its bore
in std.front {
  ch0 := fix((-4mm, 37mm)) point
  ch1 := fix((-1.25mm, 37mm)) point
  ch2 := point hint((-0.97, 44.72))
  ch3 := point hint((-0.73, 45.01))
  ch4 := fix(x == -0.5mm) point hint((-0.5, 45.3))
  ch5 := point hint((-0.5, 48))
  ch6 := fix((-4mm, 48mm)) point
  cc := point hint((-0.67, 44.71))
  cr := fix((-0.8mm, 45.3mm)) point
  chimney_axis := line(ch0, ch6)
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
  bore_c := fix((-4mm, 0mm)) point
  flue := radius(1.5mm) circle(center: bore_c)
  repeat q in [
    (-15.9978mm, -3.9978mm), (-8.9948mm, -3.9978mm), (-8.9948mm, 3.9978mm), (-15.9978mm, 3.9978mm)
  ] {
    bh := fix(q) point
  }
  hold_plan := face(bh, -> close)
}
flue_bore := solid(std.solids.Prism(face(flue), from: 37mm, to: 49mm))

// the cargo box: its walls leaning out 5 up to the knuckle at 13.773 and upright above; and its hold
knuckle_p := fix(origin == (0mm, 0mm, 13.773mm)) plane
knuckle_p aligned std.top
in knuckle_p {
  repeat q in [
    (-17.9984mm, -5.9984mm), (-6.3mm, -5.9984mm), (-6.3mm, 5.9984mm), (-17.9984mm, 5.9984mm)
  ] {
    bx := fix(q) point
  }
  box_stbd := line(bx[0], bx[1])
  box_fore := line(bx[1], bx[2])
  box_port := line(bx[2], bx[3])
  box_aft := line(bx[3], bx[0])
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
rod_p := fix(origin == (-27.134241mm, 0mm, 12.4748358mm)) plane
rod_p leans(by: 73.713063deg) std.side
in rod_p {
  rodc := fix((0mm, 0mm)) point
  rod_out := radius(1.75mm) circle(center: rodc)
  rod_in := radius(1mm) circle(center: rodc)
}
rod_holder := solid(std.solids.Prism(face(rod_out), from: 0mm, to: 8mm))
rod_holder.far round(r: 0.1mm) rod_holder
rod_bore := solid(std.solids.Prism(face(rod_in), from: -2mm, to: 8mm))

// the drain through the transom, and the wheel on the console's face: a disc 1.5 thick, a ring sunk
// 0.5 in it round its boss
in std.side {
  dc := fix((0mm, 1.6mm)) point
  drain_rim := radius(1mm) circle(center: dc)
}
drain := solid(std.solids.Prism(face(drain_rim), from: -26.5mm, to: -20mm))
wheel_p := fix(origin == (6.6220836mm, 0mm, 19.6889206mm)) plane
wheel_p leans(by: 4.5deg) std.side
in wheel_p {
  hub := fix((0mm, 0mm)) point
  tyre := radius(5mm) circle(center: hub)
  dish := radius(3.5mm) circle(center: hub)
  boss := radius(1.25mm) circle(center: hub)
}
wheel := solid(std.solids.Prism(face(tyre), from: 0mm, to: 1.5mm))
sunk := solid(std.solids.Prism(face(dish, holes: boss), from: -1mm, to: 0.5mm))
sunk cut wheel

// everything standing on the boat, and everything cut from it
fittings := solid(roofed)
repeat s in [
  starboard_side.frame, port_side.frame, front_frame, back_frame, chimney, box, rod_holder
] { s union fittings }
openings := solid(room)
repeat s in [
  starboard_side.door, port_side.door, front_window, back_window, flue_bore, hold, rod_bore, drain
] { s union openings }

// a hawse pipe, the starboard one: its bore, and the ring round its mouth, a post
// drafted 5 into the hull whose face stands 0.3 off the hull, faired from four level lines
component Hawse() {
  r_p := fix(origin == (26.46119mm, -6.76787mm, 20.49926mm)) plane
  r_p faces(turn: 46.826362deg, lean: -172.834259deg) std.front
  in r_p {
    rc := fix((0mm, 0mm)) point
    foot := radius(2.850489mm) circle(center: rc)
  }
  b_p := fix(origin == (20.6648035mm, -1.084281mm, 21.4208481mm)) plane
  b_p faces(turn: -134.645115deg, lean: 173.649179deg) std.front
  in b_p {
    bc := fix((0mm, 0mm)) point
    pipe := radius(2mm) circle(center: bc)
  }
  bore := solid(std.solids.Prism(face(pipe), from: 0mm, to: 12mm))
  repeat n in [
    {z: 17.6mm, at: [
      (23.20813mm, -8.240848mm), (24.85877mm, -6.772814mm), (26.319323mm, -5.126441mm),
      (27.610903mm, -3.321538mm)]},
    {z: 19.6mm, at: [
      (23.533383mm, -8.546mm), (25.198822mm, -7.09185mm), (26.694514mm, -5.478444mm),
      (28.0098mm, -3.695782mm)]},
    {z: 21.6mm, at: [
      (23.64981mm, -8.655231mm), (25.34601mm, -7.229941mm), (26.859212mm, -5.632964mm),
      (28.206962mm, -3.880759mm)]},
    {z: 23.6mm, at: [
      (23.660655mm, -8.665405mm), (25.374179mm, -7.256369mm), (26.916563mm, -5.68677mm),
      (28.287401mm, -3.956226mm)]}
  ] {
    repeat q in n.at { pole := fix((q.x, q.y, n.z)) point }
    level := spline(pole)
  }
  face_net := spline(level)
  ring := solid(std.solids.Drafted(face(foot), from: 0mm, to: 1.8mm, draft: 5deg))
}
hawse_s := Hawse()
hawse_p := Hawse() mirrored(front)
ring_foot := fix((0mm, 0mm, 17.6mm)) point
ring_head := fix((0mm, 0mm, 23.6mm)) point
construction ring_axis := line(ring_foot, ring_head)
param rl: Scalar over (0, 1)
ring_l := plane
ring_l aligned std.top
ring_l.origin coincident(t == rl) ring_axis
in ring_l {
  rs := hawse_s.face_net at rl
  rp := hawse_p.face_net at rl
  rs0 := fix((20.56mm, -5.76mm)) point
  rs1 := fix((25.08mm, -0.95mm)) point
  rp0 := fix((20.56mm, 5.76mm)) point
  rp1 := fix((25.08mm, 0.95mm)) point
  behind_s := face(rs, rs1, rs0, rs.k0)
  behind_p := face(rp, rp1, rp0, rp.k0)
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
words_p := fix(origin == (-4.798926381mm, 0mm, -0.12566431mm)) plane
words_p leans(by: -1.5deg) std.side
in words_p { words := letters.Wall(from: 0mm, to: 0.125474203mm) }
name_p := fix(origin == (-22.168447032mm, 0mm, -9.195648768mm)) plane
name_p leans(by: -22.529063965deg) std.side
in name_p { name := letters.Name(from: 0mm, to: 1.5mm) }
in std.front {
  repeat q in [
    (-28.380808782mm, 4.770744096mm), (-29.462508753mm, 7.657734795mm),
    (-27.943065902mm, 8.159026547mm), (-26.902475981mm, 5.382734399mm)
  ] { sl_at := fix(q) point }
  pl_top := line(sl_at[1], sl_at[2])
  pl_low := line(sl_at[3], sl_at[0])
  slate_side := face(pl_low, sl_at[1], pl_top, sl_at[3])
  repeat q in [
    (-27.456850782mm, 5.153238035mm), (-27.844209427mm, 6.08894729mm),
    (-28.201640811mm, 7.027728854mm), (-28.512856971mm, 7.97104214mm)
  ] { pl := fix(q) point }
  pl_face := spline(pl)
  repeat q in [
    (-28.826164316mm, 8.920693922mm), (-25.977208969mm, 9.860615957mm),
    (-24.302482841mm, 5.376761853mm), (-27.074356842mm, 4.229280035mm)
  ] { pl_past := fix(q) point }
  under_plaque := face(pl_face, pl_past, pl[0])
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
repeat s in [openings, hawse_s.bore, hawse_p.bore, keel_text.text, words.text] { s cut opened }
boat := solid(opened)
wheel union boat
plaque union boat
