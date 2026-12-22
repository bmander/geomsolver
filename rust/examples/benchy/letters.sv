// #3DBenchy's lettering: each glyph's outline as its font draws it, from its corner at (x, y) in the
// plane it is set in — what is engraved in the keel, what is engraved in the wheelhouse's back wall,
// and the name on the transom
unit mm
use std
use std.solids (union)

component K0(x: Length, y: Length) {
  p0 := point
  fix((x + 0.8106mm, y + 6.0985mm)) p0
  p1 := point
  fix((x + 1.0609mm, y + 6.1729mm)) p1
  p2 := point
  fix((x + 1.5671mm, y + 6.2224mm)) p2
  p3 := point
  fix((x + 2.3468mm, y + 6.153mm)) p3
  p4 := point
  fix((x + 3.0296mm, y + 5.7548mm)) p4
  p5 := point
  fix((x + 3.4672mm, y + 5.1058mm)) p5
  p6 := point
  fix((x + 3.6428mm, y + 4.3317mm)) p6
  p7 := point
  fix((x + 3.4242mm, y + 3.5864mm)) p7
  p8 := point
  fix((x + 3.1864mm, y + 2.8468mm)) p8
  p9 := point
  fix((x + 1.9283mm, y + 2.7045mm)) p9
  p10 := point
  fix((x + 3.2233mm, y + 2.3898mm)) p10
  p11 := point
  fix((x + 3.3319mm, y + 1.6182mm)) p11
  p12 := point
  fix((x + 3.3626mm, y + 0.8289mm)) p12
  p13 := point
  fix((x + 2.8148mm, y + 0.2064mm)) p13
  p14 := point
  fix((x + 2.0588mm, y + 0.0062mm)) p14
  p15 := point
  fix((x + 1.2788mm, y + 0mm)) p15
  p16 := point
  fix((x + 0.5499mm, y + 0.1754mm)) p16
  p17 := point
  fix((x + 0.0747mm, y + 0.556mm)) p17
  p18 := point
  fix((x + 0.0682mm, y + 0.7981mm)) p18
  p19 := point
  fix((x + 0.0618mm, y + 1.0402mm)) p19
  p20 := point
  fix((x + 0.511mm, y + 1.6281mm)) p20
  p21 := point
  fix((x + 1.1412mm, y + 0.9094mm)) p21
  p22 := point
  fix((x + 2.0125mm, y + 0.8605mm)) p22
  p23 := point
  fix((x + 2.3506mm, y + 1.6789mm)) p23
  p24 := point
  fix((x + 1.7217mm, y + 2.3465mm)) p24
  p25 := point
  fix((x + 0.832mm, y + 2.2068mm)) p25
  p26 := point
  fix((x + 0.6146mm, y + 3.2934mm)) p26
  p27 := point
  fix((x + 1.5463mm, y + 3.2656mm)) p27
  p28 := point
  fix((x + 2.2106mm, y + 3.6507mm)) p28
  p29 := point
  fix((x + 2.6054mm, y + 4.371mm)) p29
  p30 := point
  fix((x + 2.326mm, y + 5.161mm)) p30
  p31 := point
  fix((x + 1.453mm, y + 5.458mm)) p31
  p32 := point
  fix((x + 0.9486mm, y + 4.7446mm)) p32
  p33 := point
  fix((x + 0mm, y + 4.8525mm)) p33
  p34 := point
  fix((x + 0.0655mm, y + 5.7761mm)) p34
  p35 := point
  fix((x + 0.5604mm, y + 6.0241mm)) p35
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  e0_1 := spline(p18, p19, p20, p21, p22, p23, p24, p25, p26, p27, p28, p29, p30, p31, p32, p33, p34, p35, p0) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  outline := face(e0_0, e0_1)
}
component K1(x: Length, y: Length) {
  p0 := point
  fix((x + 1.9215mm, y + 4.4861mm)) p0
  p1 := point
  fix((x + 1.9138mm, y + 4.7177mm)) p1
  p2 := point
  fix((x + 1.6054mm, y + 5.1735mm)) p2
  p3 := point
  fix((x + 1.4365mm, y + 5.9188mm)) p3
  p4 := point
  fix((x + 0.9035mm, y + 6.4134mm)) p4
  p5 := point
  fix((x + 0mm, y + 6.4346mm)) p5
  p6 := point
  fix((x + 0.2868mm, y + 7.4719mm)) p6
  p7 := point
  fix((x + 1.1582mm, y + 7.332mm)) p7
  p8 := point
  fix((x + 1.8164mm, y + 7.0168mm)) p8
  p9 := point
  fix((x + 2.1828mm, y + 6.3278mm)) p9
  p10 := point
  fix((x + 2.4495mm, y + 5.6382mm)) p10
  p11 := point
  fix((x + 2.7222mm, y + 4.9402mm)) p11
  p12 := point
  fix((x + 2.9727mm, y + 4.237mm)) p12
  p13 := point
  fix((x + 3.2229mm, y + 3.5324mm)) p13
  p14 := point
  fix((x + 3.4685mm, y + 2.8283mm)) p14
  p15 := point
  fix((x + 3.7329mm, y + 2.1235mm)) p15
  p16 := point
  fix((x + 3.9268mm, y + 1.4212mm)) p16
  p17 := point
  fix((x + 4.2316mm, y + 0.9468mm)) p17
  p18 := point
  fix((x + 4.1983mm, y + 0.7099mm)) p18
  p19 := point
  fix((x + 4.1649mm, y + 0.4731mm)) p19
  p20 := point
  fix((x + 3.7269mm, y + 0mm)) p20
  p21 := point
  fix((x + 3.2082mm, y + 0.7004mm)) p21
  p22 := point
  fix((x + 3.0321mm, y + 1.4287mm)) p22
  p23 := point
  fix((x + 2.7567mm, y + 2.0402mm)) p23
  p24 := point
  fix((x + 2.5361mm, y + 3.0913mm)) p24
  p25 := point
  fix((x + 2.1955mm, y + 2.5004mm)) p25
  p26 := point
  fix((x + 1.9615mm, y + 1.7641mm)) p26
  p27 := point
  fix((x + 1.6443mm, y + 1.1103mm)) p27
  p28 := point
  fix((x + 1.5531mm, y + 0.2717mm)) p28
  p29 := point
  fix((x + 0.5481mm, y + 0.1352mm)) p29
  p30 := point
  fix((x + 0.5763mm, y + 1.0318mm)) p30
  p31 := point
  fix((x + 0.9048mm, y + 1.6776mm)) p31
  p32 := point
  fix((x + 1.1493mm, y + 2.3905mm)) p32
  p33 := point
  fix((x + 1.4292mm, y + 3.086mm)) p33
  p34 := point
  fix((x + 1.6518mm, y + 3.7839mm)) p34
  p35 := point
  fix((x + 1.9293mm, y + 4.2545mm)) p35
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  e0_1 := spline(p18, p19, p20, p21, p22, p23, p24, p25, p26, p27, p28, p29, p30, p31, p32, p33, p34, p35, p0) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  outline := face(e0_0, e0_1)
}
component K2(x: Length, y: Length) {
  p0 := point
  fix((x + 1.9727mm, y + 1.0171mm)) p0
  p1 := point
  fix((x + 2.0361mm, y + 1.1mm)) p1
  p2 := point
  fix((x + 1.6708mm, y + 1.5467mm)) p2
  p3 := point
  fix((x + 1.364mm, y + 2mm)) p3
  p4 := point
  fix((x + 0.9904mm, y + 2.5103mm)) p4
  p5 := point
  fix((x + 0.6432mm, y + 3.0097mm)) p5
  p6 := point
  fix((x + 0.2571mm, y + 3.4959mm)) p6
  p7 := point
  fix((x + 0mm, y + 4.0456mm)) p7
  p8 := point
  fix((x + 0.241mm, y + 4.7296mm)) p8
  p9 := point
  fix((x + 0.9459mm, y + 4.6069mm)) p9
  p10 := point
  fix((x + 1.5347mm, y + 4.6405mm)) p10
  p11 := point
  fix((x + 2.1598mm, y + 4.6285mm)) p11
  p12 := point
  fix((x + 2.7556mm, y + 4.6428mm)) p12
  p13 := point
  fix((x + 3.4322mm, y + 4.5976mm)) p13
  p14 := point
  fix((x + 3.4747mm, y + 3.759mm)) p14
  p15 := point
  fix((x + 2.815mm, y + 3.6286mm)) p15
  p16 := point
  fix((x + 2.2676mm, y + 3.6302mm)) p16
  p17 := point
  fix((x + 1.7106mm, y + 3.7128mm)) p17
  p18 := point
  fix((x + 1.6054mm, y + 3.6506mm)) p18
  p19 := point
  fix((x + 1.5002mm, y + 3.5884mm)) p19
  p20 := point
  fix((x + 1.6365mm, y + 3.2572mm)) p20
  p21 := point
  fix((x + 2.0302mm, y + 2.7538mm)) p21
  p22 := point
  fix((x + 2.374mm, y + 2.2522mm)) p22
  p23 := point
  fix((x + 2.7282mm, y + 1.7499mm)) p23
  p24 := point
  fix((x + 3.0907mm, y + 1.2488mm)) p24
  p25 := point
  fix((x + 3.4094mm, y + 0.7436mm)) p25
  p26 := point
  fix((x + 3.2815mm, y + 0mm)) p26
  p27 := point
  fix((x + 2.5762mm, y + 0.0444mm)) p27
  p28 := point
  fix((x + 1.9873mm, y + 0.031mm)) p28
  p29 := point
  fix((x + 1.3631mm, y + 0.0402mm)) p29
  p30 := point
  fix((x + 0.7637mm, y + 0.0169mm)) p30
  p31 := point
  fix((x + 0.1005mm, y + 0.1009mm)) p31
  p32 := point
  fix((x + 0.0889mm, y + 0.9435mm)) p32
  p33 := point
  fix((x + 0.7718mm, y + 1.0274mm)) p33
  p34 := point
  fix((x + 1.2902mm, y + 1.0497mm)) p34
  p35 := point
  fix((x + 1.9093mm, y + 0.9343mm)) p35
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  e0_1 := spline(p18, p19, p20, p21, p22, p23, p24, p25, p26, p27, p28, p29, p30, p31, p32, p33, p34, p35, p0) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  outline := face(e0_0, e0_1)
}
component K3(x: Length, y: Length) {
  p0 := point
  fix((x + 3.3563mm, y + 4.8771mm)) p0
  p1 := point
  fix((x + 3.2415mm, y + 5.0689mm)) p1
  p2 := point
  fix((x + 2.7654mm, y + 5.247mm)) p2
  p3 := point
  fix((x + 2.0526mm, y + 5.2023mm)) p3
  p4 := point
  fix((x + 1.4207mm, y + 4.8295mm)) p4
  p5 := point
  fix((x + 1.1008mm, y + 4.1789mm)) p5
  p6 := point
  fix((x + 1.0013mm, y + 3.4779mm)) p6
  p7 := point
  fix((x + 1.0011mm, y + 2.7714mm)) p7
  p8 := point
  fix((x + 1.0962mm, y + 2.0703mm)) p8
  p9 := point
  fix((x + 1.412mm, y + 1.416mm)) p9
  p10 := point
  fix((x + 2.0233mm, y + 1.0323mm)) p10
  p11 := point
  fix((x + 2.7851mm, y + 0.9736mm)) p11
  p12 := point
  fix((x + 3.3165mm, y + 1.4047mm)) p12
  p13 := point
  fix((x + 4.0026mm, y + 1.6915mm)) p13
  p14 := point
  fix((x + 4.4541mm, y + 0.9836mm)) p14
  p15 := point
  fix((x + 3.896mm, y + 0.378mm)) p15
  p16 := point
  fix((x + 3.2794mm, y + 0.0732mm)) p16
  p17 := point
  fix((x + 2.5632mm, y + 0mm)) p17
  p18 := point
  fix((x + 1.8587mm, y + 0.0669mm)) p18
  p19 := point
  fix((x + 1.199mm, y + 0.3418mm)) p19
  p20 := point
  fix((x + 0.6568mm, y + 0.8065mm)) p20
  p21 := point
  fix((x + 0.2806mm, y + 1.4115mm)) p21
  p22 := point
  fix((x + 0.0788mm, y + 2.0921mm)) p22
  p23 := point
  fix((x + 0mm, y + 2.7944mm)) p23
  p24 := point
  fix((x + 0.0033mm, y + 3.5007mm)) p24
  p25 := point
  fix((x + 0.0909mm, y + 4.2019mm)) p25
  p26 := point
  fix((x + 0.305mm, y + 4.8794mm)) p26
  p27 := point
  fix((x + 0.6995mm, y + 5.4728mm)) p27
  p28 := point
  fix((x + 1.2546mm, y + 5.922mm)) p28
  p29 := point
  fix((x + 1.9214mm, y + 6.1776mm)) p29
  p30 := point
  fix((x + 2.6289mm, y + 6.2281mm)) p30
  p31 := point
  fix((x + 3.3359mm, y + 6.1416mm)) p31
  p32 := point
  fix((x + 3.9717mm, y + 5.8073mm)) p32
  p33 := point
  fix((x + 4.2463mm, y + 5.3959mm)) p33
  p34 := point
  fix((x + 4.3113mm, y + 5.1724mm)) p34
  p35 := point
  fix((x + 4.3405mm, y + 4.7335mm)) p35
  p36 := point
  fix((x + 3.5973mm, y + 4.5039mm)) p36
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18, p19, p20, p21, p22, p23, p24, p25, p26, p27, p28, p29, p30, p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 32, 32, 32]
  e0_1 := spline(p34, p35, p36, p0) knots [0, 0, 0, 0, 1, 1, 1, 1]
  outline := face(e0_0, e0_1)
}
component K4(x: Length, y: Length) {
  p0 := point
  fix((x + 1.6029mm, y + 3.3853mm)) p0
  p1 := point
  fix((x + 1.7055mm, y + 3.3702mm)) p1
  p2 := point
  fix((x + 1.9248mm, y + 3.8659mm)) p2
  p3 := point
  fix((x + 2.195mm, y + 4.2932mm)) p3
  p4 := point
  fix((x + 2.4898mm, y + 4.8635mm)) p4
  p5 := point
  fix((x + 3.2229mm, y + 4.7191mm)) p5
  p6 := point
  fix((x + 3.2388mm, y + 4.057mm)) p6
  p7 := point
  fix((x + 2.8695mm, y + 3.5947mm)) p7
  p8 := point
  fix((x + 2.6326mm, y + 3.0795mm)) p8
  p9 := point
  fix((x + 2.2448mm, y + 2.5799mm)) p9
  p10 := point
  fix((x + 2.3284mm, y + 2.0705mm)) p10
  p11 := point
  fix((x + 2.6815mm, y + 1.5724mm)) p11
  p12 := point
  fix((x + 2.9481mm, y + 1.0847mm)) p12
  p13 := point
  fix((x + 3.2915mm, y + 0.5444mm)) p13
  p14 := point
  fix((x + 2.7824mm, y + 0mm)) p14
  p15 := point
  fix((x + 2.2643mm, y + 0.4136mm)) p15
  p16 := point
  fix((x + 2.0288mm, y + 0.8533mm)) p16
  p17 := point
  fix((x + 1.8312mm, y + 1.4005mm)) p17
  p18 := point
  fix((x + 1.7259mm, y + 1.4156mm)) p18
  p19 := point
  fix((x + 1.6206mm, y + 1.4308mm)) p19
  p20 := point
  fix((x + 1.3972mm, y + 0.9444mm)) p20
  p21 := point
  fix((x + 1.1587mm, y + 0.4849mm)) p21
  p22 := point
  fix((x + 0.7399mm, y + 0.0313mm)) p22
  p23 := point
  fix((x + 0.0784mm, y + 0.346mm)) p23
  p24 := point
  fix((x + 0.2662mm, y + 0.9713mm)) p24
  p25 := point
  fix((x + 0.588mm, y + 1.4427mm)) p25
  p26 := point
  fix((x + 0.8232mm, y + 1.9517mm)) p26
  p27 := point
  fix((x + 1.2708mm, y + 2.4638mm)) p27
  p28 := point
  fix((x + 0.7768mm, y + 2.9562mm)) p28
  p29 := point
  fix((x + 0.5417mm, y + 3.4634mm)) p29
  p30 := point
  fix((x + 0.2128mm, y + 3.9311mm)) p30
  p31 := point
  fix((x + 0mm, y + 4.5421mm)) p31
  p32 := point
  fix((x + 0.6631mm, y + 4.9067mm)) p32
  p33 := point
  fix((x + 1.0365mm, y + 4.3607mm)) p33
  p34 := point
  fix((x + 1.3088mm, y + 3.9564mm)) p34
  p35 := point
  fix((x + 1.5002mm, y + 3.4004mm)) p35
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  e0_1 := spline(p18, p19, p20, p21, p22, p23, p24, p25, p26, p27, p28, p29, p30, p31, p32, p33, p34, p35, p0) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  outline := face(e0_0, e0_1)
}
component K5(x: Length, y: Length) {
  p0 := point
  fix((x + 3.6324mm, y + 5.362mm)) p0
  p1 := point
  fix((x + 3.7792mm, y + 5.2399mm)) p1
  p2 := point
  fix((x + 4.0402mm, y + 4.957mm)) p2
  p3 := point
  fix((x + 4.3139mm, y + 4.4498mm)) p3
  p4 := point
  fix((x + 4.4796mm, y + 3.8993mm)) p4
  p5 := point
  fix((x + 4.557mm, y + 3.3307mm)) p5
  p6 := point
  fix((x + 4.5666mm, y + 2.7574mm)) p6
  p7 := point
  fix((x + 4.5171mm, y + 2.186mm)) p7
  p8 := point
  fix((x + 4.3855mm, y + 1.6267mm)) p8
  p9 := point
  fix((x + 4.1494mm, y + 1.1015mm)) p9
  p10 := point
  fix((x + 3.8011mm, y + 0.6421mm)) p10
  p11 := point
  fix((x + 3.3357mm, y + 0.294mm)) p11
  p12 := point
  fix((x + 2.7817mm, y + 0.1277mm)) p12
  p13 := point
  fix((x + 2.2132mm, y + 0.0569mm)) p13
  p14 := point
  fix((x + 1.6396mm, y + 0.0416mm)) p14
  p15 := point
  fix((x + 1.0698mm, y + 0.0606mm)) p15
  p16 := point
  fix((x + 0.4872mm, y + 0mm)) p16
  p17 := point
  fix((x + 0.1305mm, y + 0.1491mm)) p17
  p18 := point
  fix((x + 0.0652mm, y + 0.2973mm)) p18
  p19 := point
  fix((x + 0mm, y + 0.4456mm)) p19
  p20 := point
  fix((x + 0.0955mm, y + 0.8897mm)) p20
  p21 := point
  fix((x + 0.0571mm, y + 1.4372mm)) p21
  p22 := point
  fix((x + 0.0674mm, y + 2.0165mm)) p22
  p23 := point
  fix((x + 0.0647mm, y + 2.5872mm)) p23
  p24 := point
  fix((x + 0.0652mm, y + 3.1603mm)) p24
  p25 := point
  fix((x + 0.0661mm, y + 3.7326mm)) p25
  p26 := point
  fix((x + 0.062mm, y + 4.3058mm)) p26
  p27 := point
  fix((x + 0.0775mm, y + 4.8763mm)) p27
  p28 := point
  fix((x + 0.0196mm, y + 5.4567mm)) p28
  p29 := point
  fix((x + 0.2355mm, y + 6.0001mm)) p29
  p30 := point
  fix((x + 0.9037mm, y + 5.8511mm)) p30
  p31 := point
  fix((x + 1.4505mm, y + 5.8882mm)) p31
  p32 := point
  fix((x + 2.0304mm, y + 5.8844mm)) p32
  p33 := point
  fix((x + 2.5991mm, y + 5.833mm)) p33
  p34 := point
  fix((x + 3.1593mm, y + 5.6896mm)) p34
  p35 := point
  fix((x + 3.4856mm, y + 5.4841mm)) p35
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  e0_1 := spline(p18, p19, p20, p21, p22, p23, p24, p25, p26, p27, p28, p29, p30, p31, p32, p33, p34, p35, p0) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  p36 := point
  fix((x + 3.0983mm, y + 1.3891mm)) p36
  p37 := point
  fix((x + 3.1798mm, y + 1.4719mm)) p37
  p38 := point
  fix((x + 3.3112mm, y + 1.6675mm)) p38
  p39 := point
  fix((x + 3.4427mm, y + 1.9921mm)) p39
  p40 := point
  fix((x + 3.5208mm, y + 2.3336mm)) p40
  p41 := point
  fix((x + 3.5577mm, y + 2.6813mm)) p41
  p42 := point
  fix((x + 3.5631mm, y + 3.0309mm)) p42
  p43 := point
  fix((x + 3.5427mm, y + 3.3799mm)) p43
  p44 := point
  fix((x + 3.4862mm, y + 3.7252mm)) p44
  p45 := point
  fix((x + 3.3838mm, y + 4.0602mm)) p45
  p46 := point
  fix((x + 3.2209mm, y + 4.3715mm)) p46
  p47 := point
  fix((x + 2.981mm, y + 4.6316mm)) p47
  p48 := point
  fix((x + 2.6661mm, y + 4.7943mm)) p48
  p49 := point
  fix((x + 2.3202mm, y + 4.8527mm)) p49
  p50 := point
  fix((x + 1.9701mm, y + 4.8875mm)) p50
  p51 := point
  fix((x + 1.6289mm, y + 4.8652mm)) p51
  p52 := point
  fix((x + 1.2482mm, y + 4.9396mm)) p52
  p53 := point
  fix((x + 1.0946mm, y + 4.7415mm)) p53
  p54 := point
  fix((x + 1.0664mm, y + 4.6314mm)) p54
  p55 := point
  fix((x + 1.0383mm, y + 4.5214mm)) p55
  p56 := point
  fix((x + 1.0793mm, y + 4.2792mm)) p56
  p57 := point
  fix((x + 1.0627mm, y + 3.9336mm)) p57
  p58 := point
  fix((x + 1.067mm, y + 3.5833mm)) p58
  p59 := point
  fix((x + 1.0657mm, y + 3.2343mm)) p59
  p60 := point
  fix((x + 1.0659mm, y + 2.885mm)) p60
  p61 := point
  fix((x + 1.0655mm, y + 2.5354mm)) p61
  p62 := point
  fix((x + 1.066mm, y + 2.1873mm)) p62
  p63 := point
  fix((x + 1.0638mm, y + 1.8335mm)) p63
  p64 := point
  fix((x + 1.0712mm, y + 1.501mm)) p64
  p65 := point
  fix((x + 1.043mm, y + 1.089mm)) p65
  p66 := point
  fix((x + 1.441mm, y + 1.0366mm)) p66
  p67 := point
  fix((x + 1.7772mm, y + 1.0485mm)) p67
  p68 := point
  fix((x + 2.1302mm, y + 1.0576mm)) p68
  p69 := point
  fix((x + 2.4756mm, y + 1.0987mm)) p69
  p70 := point
  fix((x + 2.8219mm, y + 1.1705mm)) p70
  p71 := point
  fix((x + 3.0167mm, y + 1.3062mm)) p71
  e1_0 := spline(p36, p37, p38, p39, p40, p41, p42, p43, p44, p45, p46, p47, p48, p49, p50, p51, p52, p53, p54) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  e1_1 := spline(p54, p55, p56, p57, p58, p59, p60, p61, p62, p63, p64, p65, p66, p67, p68, p69, p70, p71, p36) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  hole1 := face(e1_0, e1_1)
  outline := face(e0_0, e0_1, holes: hole1)
}
component K6(x: Length, y: Length) {
  p0 := point
  fix((x + 2.6182mm, y + 5.9519mm)) p0
  p1 := point
  fix((x + 2.8063mm, y + 5.8867mm)) p1
  p2 := point
  fix((x + 2.9858mm, y + 5.5356mm)) p2
  p3 := point
  fix((x + 2.9136mm, y + 4.8781mm)) p3
  p4 := point
  fix((x + 2.933mm, y + 4.2559mm)) p4
  p5 := point
  fix((x + 2.9276mm, y + 3.6233mm)) p5
  p6 := point
  fix((x + 2.93mm, y + 2.9968mm)) p6
  p7 := point
  fix((x + 2.9257mm, y + 2.3567mm)) p7
  p8 := point
  fix((x + 2.9404mm, y + 1.7647mm)) p8
  p9 := point
  fix((x + 2.886mm, y + 0.9937mm)) p9
  p10 := point
  fix((x + 3.6756mm, y + 1.0842mm)) p10
  p11 := point
  fix((x + 4.2636mm, y + 1.0858mm)) p11
  p12 := point
  fix((x + 4.9009mm, y + 0.9887mm)) p12
  p13 := point
  fix((x + 4.8636mm, y + 0.0637mm)) p13
  p14 := point
  fix((x + 4.1356mm, y + 0.1324mm)) p14
  p15 := point
  fix((x + 3.5322mm, y + 0.1142mm)) p15
  p16 := point
  fix((x + 2.8949mm, y + 0.1184mm)) p16
  p17 := point
  fix((x + 2.4774mm, y + 0.1194mm)) p17
  p18 := point
  fix((x + 2.2669mm, y + 0.1179mm)) p18
  p19 := point
  fix((x + 2.0565mm, y + 0.1165mm)) p19
  p20 := point
  fix((x + 1.6322mm, y + 0.1095mm)) p20
  p21 := point
  fix((x + 1.0254mm, y + 0.1495mm)) p21
  p22 := point
  fix((x + 0.3099mm, y + 0mm)) p22
  p23 := point
  fix((x + 0mm, y + 0.5582mm)) p23
  p24 := point
  fix((x + 0.2581mm, y + 1.2006mm)) p24
  p25 := point
  fix((x + 0.9756mm, y + 1.0544mm)) p25
  p26 := point
  fix((x + 1.6263mm, y + 0.9979mm)) p26
  p27 := point
  fix((x + 2.0849mm, y + 1.3701mm)) p27
  p28 := point
  fix((x + 1.962mm, y + 2.069mm)) p28
  p29 := point
  fix((x + 1.9951mm, y + 2.6801mm)) p29
  p30 := point
  fix((x + 1.9854mm, y + 3.3155mm)) p30
  p31 := point
  fix((x + 1.991mm, y + 3.9417mm)) p31
  p32 := point
  fix((x + 1.9785mm, y + 4.5804mm)) p32
  p33 := point
  fix((x + 2.023mm, y + 5.1783mm)) p33
  p34 := point
  fix((x + 1.8573mm, y + 5.9271mm)) p34
  p35 := point
  fix((x + 2.4301mm, y + 6.0172mm)) p35
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  e0_1 := spline(p18, p19, p20, p21, p22, p23, p24, p25, p26, p27, p28, p29, p30, p31, p32, p33, p34, p35, p0) knots [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 16, 16, 16]
  outline := face(e0_0, e0_1)
}
component W0(x: Length, y: Length) {
  p0 := point
  fix((x + 0.0642mm, y + 0.1891mm)) p0
  p1 := point
  fix((x + 0.3405mm, y + 0.1891mm)) p1
  p2 := point
  fix((x + 0.3405mm, y + 0.2234mm)) p2
  p3 := point
  fix((x + 0.3405mm, y + 0.27787mm)) p3
  p4 := point
  fix((x + 0.3268mm, y + 0.3199mm)) p4
  p5 := point
  fix((x + 0.272mm, y + 0.3791mm)) p5
  p6 := point
  fix((x + 0.233mm, y + 0.3939mm)) p6
  p7 := point
  fix((x + 0.1824mm, y + 0.3939mm)) p7
  p8 := point
  fix((x + 0.12773mm, y + 0.3939mm)) p8
  p9 := point
  fix((x + 0.08367mm, y + 0.3759mm)) p9
  p10 := point
  fix((x + 0.01673mm, y + 0.3039mm)) p10
  p11 := point
  fix((x + 0mm, y + 0.25523mm)) p11
  p12 := point
  fix((x + 0mm, y + 0.1939mm)) p12
  p13 := point
  fix((x + 0mm, y + 0.13197mm)) p13
  p14 := point
  fix((x + 0.01747mm, y + 0.08417mm)) p14
  p15 := point
  fix((x + 0.08733mm, y + 0.01683mm)) p15
  p16 := point
  fix((x + 0.13593mm, y + 0mm)) p16
  p17 := point
  fix((x + 0.1982mm, y + 0mm)) p17
  p18 := point
  fix((x + 0.2226mm, y + 0mm)) p18
  p19 := point
  fix((x + 0.24587mm, y + 0.00302mm)) p19
  p20 := point
  fix((x + 0.29013mm, y + 0.01508mm)) p20
  p21 := point
  fix((x + 0.31183mm, y + 0.02257mm)) p21
  p22 := point
  fix((x + 0.3331mm, y + 0.0315mm)) p22
  p23 := point
  fix((x + 0.3331mm, y + 0.1002mm)) p23
  p24 := point
  fix((x + 0.3298mm, y + 0.1002mm)) p24
  p25 := point
  fix((x + 0.3188mm, y + 0.09027mm)) p25
  p26 := point
  fix((x + 0.30038mm, y + 0.08015mm)) p26
  p27 := point
  fix((x + 0.24872mm, y + 0.05955mm)) p27
  p28 := point
  fix((x + 0.22303mm, y + 0.0544mm)) p28
  p29 := point
  fix((x + 0.1975mm, y + 0.0544mm)) p29
  p30 := point
  fix((x + 0.17823mm, y + 0.0544mm)) p30
  p31 := point
  fix((x + 0.1606mm, y + 0.05708mm)) p31
  p32 := point
  fix((x + 0.1286mm, y + 0.06782mm)) p32
  p33 := point
  fix((x + 0.11477mm, y + 0.07587mm)) p33
  p34 := point
  fix((x + 0.1031mm, y + 0.0866mm)) p34
  p35 := point
  fix((x + 0.09103mm, y + 0.0976mm)) p35
  p36 := point
  fix((x + 0.08153mm, y + 0.11167mm)) p36
  p37 := point
  fix((x + 0.06767mm, y + 0.14593mm)) p37
  p38 := point
  fix((x + 0.0642mm, y + 0.16603mm)) p38
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := spline(p2, p3, p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p12, p13, p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := line(p22, p23)
  e0_7 := line(p23, p24)
  e0_8 := spline(p24, p25, p26, p27, p28, p29) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_9 := spline(p29, p30, p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := spline(p34, p35, p36, p37, p38, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  p39 := point
  fix((x + 0.2791mm, y + 0.2378mm)) p39
  p40 := point
  fix((x + 0.0642mm, y + 0.2378mm)) p40
  p41 := point
  fix((x + 0.06687mm, y + 0.26747mm)) p41
  p42 := point
  fix((x + 0.07822mm, y + 0.29232mm)) p42
  p43 := point
  fix((x + 0.11828mm, y + 0.33238mm)) p43
  p44 := point
  fix((x + 0.1452mm, y + 0.3424mm)) p44
  p45 := point
  fix((x + 0.179mm, y + 0.3424mm)) p45
  p46 := point
  fix((x + 0.2126mm, y + 0.3424mm)) p46
  p47 := point
  fix((x + 0.23762mm, y + 0.33328mm)) p47
  p48 := point
  fix((x + 0.27048mm, y + 0.29682mm)) p48
  p49 := point
  fix((x + 0.27883mm, y + 0.27107mm)) p49
  e1_0 := line(p39, p40)
  e1_1 := spline(p40, p41, p42, p43, p44, p45) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_2 := spline(p45, p46, p47, p48, p49, p39) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  hole1 := face(e1_0, e1_1, e1_2)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, holes: hole1)
}
component W1(x: Length, y: Length) {
  p0 := point
  fix((x + 0.05mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.1417mm, y + 0.1261mm)) p1
  p2 := point
  fix((x + 0.0601mm, y + 0.1261mm)) p2
  p3 := point
  fix((x + 0mm, y + 0mm)) p3
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3)
}
component W2(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2307mm, y + 0.3065mm)) p0
  p1 := point
  fix((x + 0.2341mm, y + 0.3065mm)) p1
  p2 := point
  fix((x + 0.2341mm, y + 0.3713mm)) p2
  p3 := point
  fix((x + 0.22423mm, y + 0.37283mm)) p3
  p4 := point
  fix((x + 0.21683mm, y + 0.37388mm)) p4
  p5 := point
  fix((x + 0.20697mm, y + 0.37502mm)) p5
  p6 := point
  fix((x + 0.19903mm, y + 0.3753mm)) p6
  p7 := point
  fix((x + 0.1881mm, y + 0.3753mm)) p7
  p8 := point
  fix((x + 0.16817mm, y + 0.3753mm)) p8
  p9 := point
  fix((x + 0.14863mm, y + 0.3711mm)) p9
  p10 := point
  fix((x + 0.11037mm, y + 0.3543mm)) p10
  p11 := point
  fix((x + 0.08827mm, y + 0.34003mm)) p11
  p12 := point
  fix((x + 0.0632mm, y + 0.3199mm)) p12
  p13 := point
  fix((x + 0.0632mm, y + 0.3753mm)) p13
  p14 := point
  fix((x + 0mm, y + 0.3753mm)) p14
  p15 := point
  fix((x + 0mm, y + 0mm)) p15
  p16 := point
  fix((x + 0.0632mm, y + 0mm)) p16
  p17 := point
  fix((x + 0.0632mm, y + 0.266mm)) p17
  p18 := point
  fix((x + 0.07993mm, y + 0.2796mm)) p18
  p19 := point
  fix((x + 0.09737mm, y + 0.29072mm)) p19
  p20 := point
  fix((x + 0.13363mm, y + 0.30798mm)) p20
  p21 := point
  fix((x + 0.15247mm, y + 0.3123mm)) p21
  p22 := point
  fix((x + 0.172mm, y + 0.3123mm)) p22
  p23 := point
  fix((x + 0.18407mm, y + 0.3123mm)) p23
  p24 := point
  fix((x + 0.19452mm, y + 0.31185mm)) p24
  p25 := point
  fix((x + 0.21218mm, y + 0.31005mm)) p25
  p26 := point
  fix((x + 0.2213mm, y + 0.30857mm)) p26
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := spline(p2, p3, p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := line(p12, p13)
  e0_5 := line(p13, p14)
  e0_6 := line(p14, p15)
  e0_7 := line(p15, p16)
  e0_8 := line(p16, p17)
  e0_9 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := spline(p22, p23, p24, p25, p26, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10)
}
component W3(x: Length, y: Length) {
  p0 := point
  fix((x + 0.1733mm, y + 0.3954mm)) p0
  p1 := point
  fix((x + 0.12023mm, y + 0.3954mm)) p1
  p2 := point
  fix((x + 0.07808mm, y + 0.37768mm)) p2
  p3 := point
  fix((x + 0.01562mm, y + 0.30682mm)) p3
  p4 := point
  fix((x + 0mm, y + 0.25858mm)) p4
  p5 := point
  fix((x + 0mm, y + 0.13652mm)) p5
  p6 := point
  fix((x + 0.01562mm, y + 0.08833mm)) p6
  p7 := point
  fix((x + 0.07808mm, y + 0.01767mm)) p7
  p8 := point
  fix((x + 0.12023mm, y + 0mm)) p8
  p9 := point
  fix((x + 0.1733mm, y + 0mm)) p9
  p10 := point
  fix((x + 0.2259mm, y + 0mm)) p10
  p11 := point
  fix((x + 0.26787mm, y + 0.01767mm)) p11
  p12 := point
  fix((x + 0.33053mm, y + 0.08833mm)) p12
  p13 := point
  fix((x + 0.3462mm, y + 0.13652mm)) p13
  p14 := point
  fix((x + 0.3462mm, y + 0.25858mm)) p14
  p15 := point
  fix((x + 0.33053mm, y + 0.30682mm)) p15
  p16 := point
  fix((x + 0.26787mm, y + 0.37768mm)) p16
  p17 := point
  fix((x + 0.2259mm, y + 0.3954mm)) p17
  e0_0 := spline(p0, p1, p2, p3, p4, p5, p6, p7, p8, p9) knots [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4, 4]
  e0_1 := spline(p9, p10, p11, p12, p13, p14, p15, p16, p17, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4, 4]
  p18 := point
  fix((x + 0.2811mm, y + 0.1976mm)) p18
  p19 := point
  fix((x + 0.2811mm, y + 0.1502mm)) p19
  p20 := point
  fix((x + 0.27152mm, y + 0.1145mm)) p20
  p21 := point
  fix((x + 0.23318mm, y + 0.0665mm)) p21
  p22 := point
  fix((x + 0.20683mm, y + 0.0545mm)) p22
  p23 := point
  fix((x + 0.1733mm, y + 0.0545mm)) p23
  p24 := point
  fix((x + 0.13923mm, y + 0.0545mm)) p24
  p25 := point
  fix((x + 0.11268mm, y + 0.06662mm)) p25
  p26 := point
  fix((x + 0.07462mm, y + 0.11508mm)) p26
  p27 := point
  fix((x + 0.0651mm, y + 0.15067mm)) p27
  p28 := point
  fix((x + 0.0651mm, y + 0.1976mm)) p28
  p29 := point
  fix((x + 0.0651mm, y + 0.24607mm)) p29
  p30 := point
  fix((x + 0.07457mm, y + 0.28208mm)) p30
  p31 := point
  fix((x + 0.11243mm, y + 0.32922mm)) p31
  p32 := point
  fix((x + 0.13903mm, y + 0.341mm)) p32
  p33 := point
  fix((x + 0.1733mm, y + 0.341mm)) p33
  p34 := point
  fix((x + 0.2071mm, y + 0.341mm)) p34
  p35 := point
  fix((x + 0.23352mm, y + 0.32922mm)) p35
  p36 := point
  fix((x + 0.27158mm, y + 0.28208mm)) p36
  p37 := point
  fix((x + 0.2811mm, y + 0.24607mm)) p37
  e1_0 := spline(p18, p19, p20, p21, p22, p23) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_1 := spline(p23, p24, p25, p26, p27, p28) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_2 := spline(p28, p29, p30, p31, p32, p33) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_3 := spline(p33, p34, p35, p36, p37, p18) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  hole1 := face(e1_0, e1_1, e1_2, e1_3)
  outline := face(e0_0, e0_1, holes: hole1)
}
component W4(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2992mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.3815mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.3815mm, y + 0.5mm)) p2
  p3 := point
  fix((x + 0.3194mm, y + 0.5mm)) p3
  p4 := point
  fix((x + 0.3194mm, y + 0.0916mm)) p4
  p5 := point
  fix((x + 0.1031mm, y + 0.5mm)) p5
  p6 := point
  fix((x + 0mm, y + 0.5mm)) p6
  p7 := point
  fix((x + 0mm, y + 0mm)) p7
  p8 := point
  fix((x + 0.0622mm, y + 0mm)) p8
  p9 := point
  fix((x + 0.0622mm, y + 0.4472mm)) p9
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p4)
  e0_4 := line(p4, p5)
  e0_5 := line(p5, p6)
  e0_6 := line(p6, p7)
  e0_7 := line(p7, p8)
  e0_8 := line(p8, p9)
  e0_9 := line(p9, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9)
}
component W5(x: Length, y: Length) {
  p0 := point
  fix((x + 0mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.0631mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.0631mm, y + 0.5229mm)) p2
  p3 := point
  fix((x + 0mm, y + 0.5229mm)) p3
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3)
}
component W6(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2559mm, y + 0.01mm)) p0
  p1 := point
  fix((x + 0.3187mm, y + 0.01mm)) p1
  p2 := point
  fix((x + 0.3187mm, y + 0.2653mm)) p2
  p3 := point
  fix((x + 0.3187mm, y + 0.28957mm)) p3
  p4 := point
  fix((x + 0.315mm, y + 0.3099mm)) p4
  p5 := point
  fix((x + 0.3002mm, y + 0.3427mm)) p5
  p6 := point
  fix((x + 0.28947mm, y + 0.35607mm)) p6
  p7 := point
  fix((x + 0.2754mm, y + 0.3664mm)) p7
  p8 := point
  fix((x + 0.26107mm, y + 0.37693mm)) p8
  p9 := point
  fix((x + 0.2441mm, y + 0.3844mm)) p9
  p10 := point
  fix((x + 0.2049mm, y + 0.3932mm)) p10
  p11 := point
  fix((x + 0.1819mm, y + 0.3954mm)) p11
  p12 := point
  fix((x + 0.1555mm, y + 0.3954mm)) p12
  p13 := point
  fix((x + 0.1329mm, y + 0.3954mm)) p13
  p14 := point
  fix((x + 0.10995mm, y + 0.39337mm)) p14
  p15 := point
  fix((x + 0.06335mm, y + 0.38523mm)) p15
  p16 := point
  fix((x + 0.04557mm, y + 0.38153mm)) p16
  p17 := point
  fix((x + 0.0333mm, y + 0.3782mm)) p17
  p18 := point
  fix((x + 0.0333mm, y + 0.3137mm)) p18
  p19 := point
  fix((x + 0.0366mm, y + 0.3137mm)) p19
  p20 := point
  fix((x + 0.05833mm, y + 0.32257mm)) p20
  p21 := point
  fix((x + 0.07938mm, y + 0.32932mm)) p21
  p22 := point
  fix((x + 0.12012mm, y + 0.33858mm)) p22
  p23 := point
  fix((x + 0.13857mm, y + 0.3409mm)) p23
  p24 := point
  fix((x + 0.1551mm, y + 0.3409mm)) p24
  p25 := point
  fix((x + 0.16877mm, y + 0.3409mm)) p25
  p26 := point
  fix((x + 0.18187mm, y + 0.34mm)) p26
  p27 := point
  fix((x + 0.20693mm, y + 0.3364mm)) p27
  p28 := point
  fix((x + 0.2177mm, y + 0.3329mm)) p28
  p29 := point
  fix((x + 0.2267mm, y + 0.3277mm)) p29
  p30 := point
  fix((x + 0.2361mm, y + 0.32223mm)) p30
  p31 := point
  fix((x + 0.24332mm, y + 0.31473mm)) p31
  p32 := point
  fix((x + 0.25338mm, y + 0.29567mm)) p32
  p33 := point
  fix((x + 0.2559mm, y + 0.28363mm)) p33
  p34 := point
  fix((x + 0.2559mm, y + 0.2691mm)) p34
  p35 := point
  fix((x + 0.2559mm, y + 0.2593mm)) p35
  p36 := point
  fix((x + 0.21917mm, y + 0.2575mm)) p36
  p37 := point
  fix((x + 0.1848mm, y + 0.2548mm)) p37
  p38 := point
  fix((x + 0.1208mm, y + 0.2476mm)) p38
  p39 := point
  fix((x + 0.09337mm, y + 0.24073mm)) p39
  p40 := point
  fix((x + 0.0705mm, y + 0.2306mm)) p40
  p41 := point
  fix((x + 0.0479mm, y + 0.22047mm)) p41
  p42 := point
  fix((x + 0.0305mm, y + 0.20658mm)) p42
  p43 := point
  fix((x + 0.0061mm, y + 0.17132mm)) p43
  p44 := point
  fix((x + 0mm, y + 0.14823mm)) p44
  p45 := point
  fix((x + 0mm, y + 0.1197mm)) p45
  p46 := point
  fix((x + 0mm, y + 0.08483mm)) p46
  p47 := point
  fix((x + 0.01175mm, y + 0.05617mm)) p47
  p48 := point
  fix((x + 0.05875mm, y + 0.01123mm)) p48
  p49 := point
  fix((x + 0.0874mm, y + 0mm)) p49
  p50 := point
  fix((x + 0.1212mm, y + 0mm)) p50
  p51 := point
  fix((x + 0.1396mm, y + 0mm)) p51
  p52 := point
  fix((x + 0.15562mm, y + 0.00173mm)) p52
  p53 := point
  fix((x + 0.18288mm, y + 0.00867mm)) p53
  p54 := point
  fix((x + 0.19497mm, y + 0.013mm)) p54
  p55 := point
  fix((x + 0.2055mm, y + 0.0182mm)) p55
  p56 := point
  fix((x + 0.21443mm, y + 0.02227mm)) p56
  p57 := point
  fix((x + 0.22367mm, y + 0.02772mm)) p57
  p58 := point
  fix((x + 0.24273mm, y + 0.04138mm)) p58
  p59 := point
  fix((x + 0.2503mm, y + 0.04673mm)) p59
  p60 := point
  fix((x + 0.2559mm, y + 0.0506mm)) p60
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := spline(p2, p3, p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p12, p13, p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := line(p17, p18)
  e0_6 := line(p18, p19)
  e0_7 := spline(p19, p20, p21, p22, p23, p24) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_8 := spline(p24, p25, p26, p27, p28, p29) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_9 := spline(p29, p30, p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := line(p34, p35)
  e0_11 := spline(p35, p36, p37, p38, p39, p40) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := spline(p40, p41, p42, p43, p44, p45) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_13 := spline(p45, p46, p47, p48, p49, p50) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_14 := spline(p50, p51, p52, p53, p54, p55) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_15 := spline(p55, p56, p57, p58, p59, p60) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_16 := line(p60, p0)
  p61 := point
  fix((x + 0.2559mm, y + 0.2077mm)) p61
  p62 := point
  fix((x + 0.2559mm, y + 0.1029mm)) p62
  p63 := point
  fix((x + 0.24023mm, y + 0.09077mm)) p63
  p64 := point
  fix((x + 0.22322mm, y + 0.08037mm)) p64
  p65 := point
  fix((x + 0.18648mm, y + 0.06303mm)) p65
  p66 := point
  fix((x + 0.16623mm, y + 0.0587mm)) p66
  p67 := point
  fix((x + 0.1441mm, y + 0.0587mm)) p67
  p68 := point
  fix((x + 0.11743mm, y + 0.0587mm)) p68
  p69 := point
  fix((x + 0.09762mm, y + 0.06415mm)) p69
  p70 := point
  fix((x + 0.07168mm, y + 0.08595mm)) p70
  p71 := point
  fix((x + 0.0652mm, y + 0.1022mm)) p71
  p72 := point
  fix((x + 0.0652mm, y + 0.1238mm)) p72
  p73 := point
  fix((x + 0.0652mm, y + 0.14287mm)) p73
  p74 := point
  fix((x + 0.07078mm, y + 0.15785mm)) p74
  p75 := point
  fix((x + 0.09312mm, y + 0.17965mm)) p75
  p76 := point
  fix((x + 0.10777mm, y + 0.1877mm)) p76
  p77 := point
  fix((x + 0.1259mm, y + 0.1929mm)) p77
  p78 := point
  fix((x + 0.14117mm, y + 0.19717mm)) p78
  p79 := point
  fix((x + 0.16183mm, y + 0.20042mm)) p79
  p80 := point
  fix((x + 0.21397mm, y + 0.20488mm)) p80
  p81 := point
  fix((x + 0.23663mm, y + 0.20657mm)) p81
  e1_0 := line(p61, p62)
  e1_1 := spline(p62, p63, p64, p65, p66, p67) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_2 := spline(p67, p68, p69, p70, p71, p72) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_3 := spline(p72, p73, p74, p75, p76, p77) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_4 := spline(p77, p78, p79, p80, p81, p61) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, holes: hole1)
}
component W7(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2931mm, y + 0.1174mm)) p0
  p1 := point
  fix((x + 0.2931mm, y + 0.1448mm)) p1
  p2 := point
  fix((x + 0.28517mm, y + 0.1668mm)) p2
  p3 := point
  fix((x + 0.2693mm, y + 0.1834mm)) p3
  p4 := point
  fix((x + 0.25337mm, y + 0.19973mm)) p4
  p5 := point
  fix((x + 0.23073mm, y + 0.21127mm)) p5
  p6 := point
  fix((x + 0.2014mm, y + 0.218mm)) p6
  p7 := point
  fix((x + 0.1918mm, y + 0.22027mm)) p7
  p8 := point
  fix((x + 0.17978mm, y + 0.22275mm)) p8
  p9 := point
  fix((x + 0.15092mm, y + 0.22815mm)) p9
  p10 := point
  fix((x + 0.13787mm, y + 0.23083mm)) p10
  p11 := point
  fix((x + 0.1262mm, y + 0.2335mm)) p11
  p12 := point
  fix((x + 0.1052mm, y + 0.23843mm)) p12
  p13 := point
  fix((x + 0.09mm, y + 0.24483mm)) p13
  p14 := point
  fix((x + 0.0806mm, y + 0.2527mm)) p14
  p15 := point
  fix((x + 0.07093mm, y + 0.26057mm)) p15
  p16 := point
  fix((x + 0.0661mm, y + 0.27223mm)) p16
  p17 := point
  fix((x + 0.0661mm, y + 0.2877mm)) p17
  p18 := point
  fix((x + 0.0661mm, y + 0.30537mm)) p18
  p19 := point
  fix((x + 0.07405mm, y + 0.31867mm)) p19
  p20 := point
  fix((x + 0.10585mm, y + 0.33653mm)) p20
  p21 := point
  fix((x + 0.12533mm, y + 0.341mm)) p21
  p22 := point
  fix((x + 0.1484mm, y + 0.341mm)) p22
  p23 := point
  fix((x + 0.17053mm, y + 0.341mm)) p23
  p24 := point
  fix((x + 0.19313mm, y + 0.33685mm)) p24
  p25 := point
  fix((x + 0.23927mm, y + 0.32025mm)) p25
  p26 := point
  fix((x + 0.25887mm, y + 0.31007mm)) p26
  p27 := point
  fix((x + 0.275mm, y + 0.298mm)) p27
  p28 := point
  fix((x + 0.2783mm, y + 0.298mm)) p28
  p29 := point
  fix((x + 0.2783mm, y + 0.3657mm)) p29
  p30 := point
  fix((x + 0.2631mm, y + 0.37357mm)) p30
  p31 := point
  fix((x + 0.24403mm, y + 0.38025mm)) p31
  p32 := point
  fix((x + 0.19817mm, y + 0.39125mm)) p32
  p33 := point
  fix((x + 0.1755mm, y + 0.394mm)) p33
  p34 := point
  fix((x + 0.1531mm, y + 0.394mm)) p34
  p35 := point
  fix((x + 0.12917mm, y + 0.394mm)) p35
  p36 := point
  fix((x + 0.10752mm, y + 0.39092mm)) p36
  p37 := point
  fix((x + 0.06878mm, y + 0.37858mm)) p37
  p38 := point
  fix((x + 0.05283mm, y + 0.37023mm)) p38
  p39 := point
  fix((x + 0.0403mm, y + 0.3597mm)) p39
  p40 := point
  fix((x + 0.0273mm, y + 0.3489mm)) p40
  p41 := point
  fix((x + 0.0176mm, y + 0.33667mm)) p41
  p42 := point
  fix((x + 0.0048mm, y + 0.30933mm)) p42
  p43 := point
  fix((x + 0.0016mm, y + 0.29477mm)) p43
  p44 := point
  fix((x + 0.0016mm, y + 0.2793mm)) p44
  p45 := point
  fix((x + 0.0016mm, y + 0.25463mm)) p45
  p46 := point
  fix((x + 0.00848mm, y + 0.23382mm)) p46
  p47 := point
  fix((x + 0.03602mm, y + 0.19988mm)) p47
  p48 := point
  fix((x + 0.05937mm, y + 0.18703mm)) p48
  p49 := point
  fix((x + 0.0923mm, y + 0.1783mm)) p49
  p50 := point
  fix((x + 0.10417mm, y + 0.17517mm)) p50
  p51 := point
  fix((x + 0.11732mm, y + 0.17225mm)) p51
  p52 := point
  fix((x + 0.14618mm, y + 0.16685mm)) p52
  p53 := point
  fix((x + 0.1579mm, y + 0.1645mm)) p53
  p54 := point
  fix((x + 0.1669mm, y + 0.1625mm)) p54
  p55 := point
  fix((x + 0.19103mm, y + 0.1571mm)) p55
  p56 := point
  fix((x + 0.20735mm, y + 0.1506mm)) p56
  p57 := point
  fix((x + 0.22435mm, y + 0.1354mm)) p57
  p58 := point
  fix((x + 0.2286mm, y + 0.1242mm)) p58
  p59 := point
  fix((x + 0.2286mm, y + 0.1094mm)) p59
  p60 := point
  fix((x + 0.2286mm, y + 0.08993mm)) p60
  p61 := point
  fix((x + 0.22077mm, y + 0.07567mm)) p61
  p62 := point
  fix((x + 0.18943mm, y + 0.05753mm)) p62
  p63 := point
  fix((x + 0.16773mm, y + 0.053mm)) p63
  p64 := point
  fix((x + 0.14mm, y + 0.053mm)) p64
  p65 := point
  fix((x + 0.1176mm, y + 0.053mm)) p65
  p66 := point
  fix((x + 0.0942mm, y + 0.0574mm)) p66
  p67 := point
  fix((x + 0.0454mm, y + 0.075mm)) p67
  p68 := point
  fix((x + 0.02323mm, y + 0.08683mm)) p68
  p69 := point
  fix((x + 0.0033mm, y + 0.1017mm)) p69
  p70 := point
  fix((x + 0mm, y + 0.1017mm)) p70
  p71 := point
  fix((x + 0mm, y + 0.0313mm)) p71
  p72 := point
  fix((x + 0.01567mm, y + 0.02357mm)) p72
  p73 := point
  fix((x + 0.03508mm, y + 0.01642mm)) p73
  p74 := point
  fix((x + 0.08142mm, y + 0.00328mm)) p74
  p75 := point
  fix((x + 0.10687mm, y + 0mm)) p75
  p76 := point
  fix((x + 0.1346mm, y + 0mm)) p76
  p77 := point
  fix((x + 0.18367mm, y + 0mm)) p77
  p78 := point
  fix((x + 0.22235mm, y + 0.01098mm)) p78
  p79 := point
  fix((x + 0.27895mm, y + 0.05492mm)) p79
  p80 := point
  fix((x + 0.2931mm, y + 0.08307mm)) p80
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := spline(p3, p4, p5, p6) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_2 := spline(p6, p7, p8, p9, p10, p11) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p11, p12, p13, p14) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := spline(p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_5 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := spline(p22, p23, p24, p25, p26, p27) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_7 := line(p27, p28)
  e0_8 := line(p28, p29)
  e0_9 := spline(p29, p30, p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := spline(p34, p35, p36, p37, p38, p39) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p39, p40, p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := spline(p44, p45, p46, p47, p48, p49) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_13 := spline(p49, p50, p51, p52, p53, p54) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_14 := spline(p54, p55, p56, p57, p58, p59) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_15 := spline(p59, p60, p61, p62, p63, p64) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_16 := spline(p64, p65, p66, p67, p68, p69) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_17 := line(p69, p70)
  e0_18 := line(p70, p71)
  e0_19 := spline(p71, p72, p73, p74, p75, p76) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_20 := spline(p76, p77, p78, p79, p80, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19, e0_20)
}
component W8(x: Length, y: Length) {
  p0 := point
  fix((x + 0mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.0711mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.0711mm, y + 0.0659mm)) p2
  p3 := point
  fix((x + 0mm, y + 0.0659mm)) p3
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3)
}
component W9(x: Length, y: Length) {
  p0 := point
  fix((x + 0mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.0631mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.0631mm, y + 0.3753mm)) p2
  p3 := point
  fix((x + 0mm, y + 0.3753mm)) p3
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3)
}
component W10(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2505mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.3136mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.3136mm, y + 0.2433mm)) p2
  p3 := point
  fix((x + 0.3136mm, y + 0.28923mm)) p3
  p4 := point
  fix((x + 0.30297mm, y + 0.32438mm)) p4
  p5 := point
  fix((x + 0.26043mm, y + 0.37312mm)) p5
  p6 := point
  fix((x + 0.22953mm, y + 0.3853mm)) p6
  p7 := point
  fix((x + 0.189mm, y + 0.3853mm)) p7
  p8 := point
  fix((x + 0.16687mm, y + 0.3853mm)) p8
  p9 := point
  fix((x + 0.14528mm, y + 0.38072mm)) p9
  p10 := point
  fix((x + 0.10322mm, y + 0.36238mm)) p10
  p11 := point
  fix((x + 0.08283mm, y + 0.34963mm)) p11
  p12 := point
  fix((x + 0.0631mm, y + 0.3333mm)) p12
  p13 := point
  fix((x + 0.0631mm, y + 0.3753mm)) p13
  p14 := point
  fix((x + 0mm, y + 0.3753mm)) p14
  p15 := point
  fix((x + 0mm, y + 0mm)) p15
  p16 := point
  fix((x + 0.0631mm, y + 0mm)) p16
  p17 := point
  fix((x + 0.0631mm, y + 0.2799mm)) p17
  p18 := point
  fix((x + 0.08037mm, y + 0.2931mm)) p18
  p19 := point
  fix((x + 0.0984mm, y + 0.30395mm)) p19
  p20 := point
  fix((x + 0.136mm, y + 0.32095mm)) p20
  p21 := point
  fix((x + 0.154mm, y + 0.3252mm)) p21
  p22 := point
  fix((x + 0.1712mm, y + 0.3252mm)) p22
  p23 := point
  fix((x + 0.188mm, y + 0.3252mm)) p23
  p24 := point
  fix((x + 0.20167mm, y + 0.3229mm)) p24
  p25 := point
  fix((x + 0.22273mm, y + 0.3137mm)) p25
  p26 := point
  fix((x + 0.2308mm, y + 0.3067mm)) p26
  p27 := point
  fix((x + 0.2364mm, y + 0.2973mm)) p27
  p28 := point
  fix((x + 0.24173mm, y + 0.28883mm)) p28
  p29 := point
  fix((x + 0.24542mm, y + 0.27705mm)) p29
  p30 := point
  fix((x + 0.24948mm, y + 0.24685mm)) p30
  p31 := point
  fix((x + 0.2505mm, y + 0.23067mm)) p31
  p32 := point
  fix((x + 0.2505mm, y + 0.2134mm)) p32
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := spline(p2, p3, p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := line(p12, p13)
  e0_5 := line(p13, p14)
  e0_6 := line(p14, p15)
  e0_7 := line(p15, p16)
  e0_8 := line(p16, p17)
  e0_9 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := spline(p22, p23, p24, p25, p26, p27) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p27, p28, p29, p30, p31, p32) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := line(p32, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12)
}
component W11(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2143mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.366mm, y + 0.3754mm)) p1
  p2 := point
  fix((x + 0.2999mm, y + 0.3754mm)) p2
  p3 := point
  fix((x + 0.1847mm, y + 0.0766mm)) p3
  p4 := point
  fix((x + 0.0685mm, y + 0.3754mm)) p4
  p5 := point
  fix((x + 0mm, y + 0.3754mm)) p5
  p6 := point
  fix((x + 0.1508mm, y + 0mm)) p6
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p4)
  e0_4 := line(p4, p5)
  e0_5 := line(p5, p6)
  e0_6 := line(p6, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6)
}
component W12(x: Length, y: Length) {
  p0 := point
  fix((x + 0.4224mm, y + 0.2494mm)) p0
  p1 := point
  fix((x + 0.4224mm, y + 0.298mm)) p1
  p2 := point
  fix((x + 0.4129mm, y + 0.33998mm)) p2
  p3 := point
  fix((x + 0.3749mm, y + 0.41072mm)) p3
  p4 := point
  fix((x + 0.34837mm, y + 0.43903mm)) p4
  p5 := point
  fix((x + 0.3143mm, y + 0.4603mm)) p5
  p6 := point
  fix((x + 0.29437mm, y + 0.47263mm)) p6
  p7 := point
  fix((x + 0.27002mm, y + 0.48233mm)) p7
  p8 := point
  fix((x + 0.21248mm, y + 0.49647mm)) p8
  p9 := point
  fix((x + 0.1737mm, y + 0.5mm)) p9
  p10 := point
  fix((x + 0.1249mm, y + 0.5mm)) p10
  p11 := point
  fix((x + 0mm, y + 0.5mm)) p11
  p12 := point
  fix((x + 0mm, y + 0mm)) p12
  p13 := point
  fix((x + 0.1263mm, y + 0mm)) p13
  p14 := point
  fix((x + 0.17217mm, y + 0mm)) p14
  p15 := point
  fix((x + 0.20915mm, y + 0.00313mm)) p15
  p16 := point
  fix((x + 0.26535mm, y + 0.01567mm)) p16
  p17 := point
  fix((x + 0.2908mm, y + 0.02583mm)) p17
  p18 := point
  fix((x + 0.3136mm, y + 0.0399mm)) p18
  p19 := point
  fix((x + 0.34653mm, y + 0.0603mm)) p19
  p20 := point
  fix((x + 0.3729mm, y + 0.08897mm)) p20
  p21 := point
  fix((x + 0.4125mm, y + 0.16283mm)) p21
  p22 := point
  fix((x + 0.4224mm, y + 0.204mm)) p22
  e0_0 := spline(p0, p1, p2, p3, p4, p5) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_1 := spline(p5, p6, p7, p8, p9, p10) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_2 := line(p10, p11)
  e0_3 := line(p11, p12)
  e0_4 := line(p12, p13)
  e0_5 := spline(p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := spline(p18, p19, p20, p21, p22, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  p23 := point
  fix((x + 0.3529mm, y + 0.2504mm)) p23
  p24 := point
  fix((x + 0.3529mm, y + 0.21153mm)) p24
  p25 := point
  fix((x + 0.3467mm, y + 0.17913mm)) p25
  p26 := point
  fix((x + 0.3219mm, y + 0.12727mm)) p26
  p27 := point
  fix((x + 0.30327mm, y + 0.10637mm)) p27
  p28 := point
  fix((x + 0.2784mm, y + 0.0905mm)) p28
  p29 := point
  fix((x + 0.25847mm, y + 0.0777mm)) p29
  p30 := point
  fix((x + 0.23658mm, y + 0.06897mm)) p30
  p31 := point
  fix((x + 0.18892mm, y + 0.05963mm)) p31
  p32 := point
  fix((x + 0.161mm, y + 0.0573mm)) p32
  p33 := point
  fix((x + 0.129mm, y + 0.0573mm)) p33
  p34 := point
  fix((x + 0.0665mm, y + 0.0573mm)) p34
  p35 := point
  fix((x + 0.0665mm, y + 0.4426mm)) p35
  p36 := point
  fix((x + 0.129mm, y + 0.4426mm)) p36
  p37 := point
  fix((x + 0.15987mm, y + 0.4426mm)) p37
  p38 := point
  fix((x + 0.18638mm, y + 0.44043mm)) p38
  p39 := point
  fix((x + 0.23072mm, y + 0.43177mm)) p39
  p40 := point
  fix((x + 0.25163mm, y + 0.424mm)) p40
  p41 := point
  fix((x + 0.2713mm, y + 0.4128mm)) p41
  p42 := point
  fix((x + 0.29843mm, y + 0.3974mm)) p42
  p43 := point
  fix((x + 0.31882mm, y + 0.37628mm)) p43
  p44 := point
  fix((x + 0.34608mm, y + 0.32262mm)) p44
  p45 := point
  fix((x + 0.3529mm, y + 0.2896mm)) p45
  e1_0 := spline(p23, p24, p25, p26, p27, p28) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_1 := spline(p28, p29, p30, p31, p32, p33) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_2 := line(p33, p34)
  e1_3 := line(p34, p35)
  e1_4 := line(p35, p36)
  e1_5 := spline(p36, p37, p38, p39, p40, p41) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_6 := spline(p41, p42, p43, p44, p45, p23) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4, e1_5, e1_6)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, holes: hole1)
}
component W13(x: Length, y: Length) {
  p0 := point
  fix((x + 0.147mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.366mm, y + 0.5143mm)) p1
  p2 := point
  fix((x + 0.2998mm, y + 0.5143mm)) p2
  p3 := point
  fix((x + 0.1836mm, y + 0.2363mm)) p3
  p4 := point
  fix((x + 0.0685mm, y + 0.5143mm)) p4
  p5 := point
  fix((x + 0mm, y + 0.5143mm)) p5
  p6 := point
  fix((x + 0.1494mm, y + 0.1567mm)) p6
  p7 := point
  fix((x + 0.0795mm, y + 0mm)) p7
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p4)
  e0_4 := line(p4, p5)
  e0_5 := line(p5, p6)
  e0_6 := line(p6, p7)
  e0_7 := line(p7, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7)
}
component W14(x: Length, y: Length) {
  p0 := point
  fix((x + 0.3838mm, y + 0.211mm)) p0
  p1 := point
  fix((x + 0.3838mm, y + 0.51mm)) p1
  p2 := point
  fix((x + 0.3173mm, y + 0.51mm)) p2
  p3 := point
  fix((x + 0.3173mm, y + 0.2062mm)) p3
  p4 := point
  fix((x + 0.3173mm, y + 0.1818mm)) p4
  p5 := point
  fix((x + 0.31545mm, y + 0.16138mm)) p5
  p6 := point
  fix((x + 0.30805mm, y + 0.12852mm)) p6
  p7 := point
  fix((x + 0.30183mm, y + 0.11393mm)) p7
  p8 := point
  fix((x + 0.2931mm, y + 0.1012mm)) p8
  p9 := point
  fix((x + 0.28303mm, y + 0.08647mm)) p9
  p10 := point
  fix((x + 0.26962mm, y + 0.07547mm)) p10
  p11 := point
  fix((x + 0.23608mm, y + 0.06093mm)) p11
  p12 := point
  fix((x + 0.2157mm, y + 0.0573mm)) p12
  p13 := point
  fix((x + 0.1917mm, y + 0.0573mm)) p13
  p14 := point
  fix((x + 0.16797mm, y + 0.0573mm)) p14
  p15 := point
  fix((x + 0.14765mm, y + 0.06098mm)) p15
  p16 := point
  fix((x + 0.11385mm, y + 0.07572mm)) p16
  p17 := point
  fix((x + 0.1005mm, y + 0.08667mm)) p17
  p18 := point
  fix((x + 0.0907mm, y + 0.1012mm)) p18
  p19 := point
  fix((x + 0.08197mm, y + 0.11393mm)) p19
  p20 := point
  fix((x + 0.07575mm, y + 0.12813mm)) p20
  p21 := point
  fix((x + 0.06835mm, y + 0.15947mm)) p21
  p22 := point
  fix((x + 0.0665mm, y + 0.1808mm)) p22
  p23 := point
  fix((x + 0.0665mm, y + 0.2078mm)) p23
  p24 := point
  fix((x + 0.0665mm, y + 0.51mm)) p24
  p25 := point
  fix((x + 0mm, y + 0.51mm)) p25
  p26 := point
  fix((x + 0mm, y + 0.211mm)) p26
  p27 := point
  fix((x + 0mm, y + 0.1732mm)) p27
  p28 := point
  fix((x + 0.00397mm, y + 0.14133mm)) p28
  p29 := point
  fix((x + 0.01983mm, y + 0.08947mm)) p29
  p30 := point
  fix((x + 0.03287mm, y + 0.0673mm)) p30
  p31 := point
  fix((x + 0.051mm, y + 0.0489mm)) p31
  p32 := point
  fix((x + 0.06693mm, y + 0.03283mm)) p32
  p33 := point
  fix((x + 0.08653mm, y + 0.02067mm)) p33
  p34 := point
  fix((x + 0.13307mm, y + 0.00413mm)) p34
  p35 := point
  fix((x + 0.16037mm, y + 0mm)) p35
  p36 := point
  fix((x + 0.1917mm, y + 0mm)) p36
  p37 := point
  fix((x + 0.22237mm, y + 0mm)) p37
  p38 := point
  fix((x + 0.24923mm, y + 0.0039mm)) p38
  p39 := point
  fix((x + 0.29537mm, y + 0.0195mm)) p39
  p40 := point
  fix((x + 0.31553mm, y + 0.0319mm)) p40
  p41 := point
  fix((x + 0.3328mm, y + 0.0489mm)) p41
  p42 := point
  fix((x + 0.35093mm, y + 0.06683mm)) p42
  p43 := point
  fix((x + 0.36397mm, y + 0.08928mm)) p43
  p44 := point
  fix((x + 0.37983mm, y + 0.14322mm)) p44
  p45 := point
  fix((x + 0.3838mm, y + 0.1748mm)) p45
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := spline(p3, p4, p5, p6, p7, p8) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p8, p9, p10, p11, p12, p13) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := spline(p13, p14, p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := spline(p18, p19, p20, p21, p22, p23) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_7 := line(p23, p24)
  e0_8 := line(p24, p25)
  e0_9 := line(p25, p26)
  e0_10 := spline(p26, p27, p28, p29, p30, p31) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p31, p32, p33, p34, p35, p36) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := spline(p36, p37, p38, p39, p40, p41) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_13 := spline(p41, p42, p43, p44, p45, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13)
}
component W15(x: Length, y: Length) {
  p0 := point
  fix((x + 0.33mm, y + 0.2006mm)) p0
  p1 := point
  fix((x + 0.33mm, y + 0.26253mm)) p1
  p2 := point
  fix((x + 0.31718mm, y + 0.31048mm)) p2
  p3 := point
  fix((x + 0.26592mm, y + 0.37842mm)) p3
  p4 := point
  fix((x + 0.23097mm, y + 0.3954mm)) p4
  p5 := point
  fix((x + 0.1867mm, y + 0.3954mm)) p5
  p6 := point
  fix((x + 0.16183mm, y + 0.3954mm)) p6
  p7 := point
  fix((x + 0.13943mm, y + 0.39077mm)) p7
  p8 := point
  fix((x + 0.09957mm, y + 0.37223mm)) p8
  p9 := point
  fix((x + 0.08077mm, y + 0.36033mm)) p9
  p10 := point
  fix((x + 0.0631mm, y + 0.3458mm)) p10
  p11 := point
  fix((x + 0.0631mm, y + 0.533mm)) p11
  p12 := point
  fix((x + 0mm, y + 0.533mm)) p12
  p13 := point
  fix((x + 0mm, y + 0.0101mm)) p13
  p14 := point
  fix((x + 0.0591mm, y + 0.0101mm)) p14
  p15 := point
  fix((x + 0.0631mm, y + 0.0279mm)) p15
  p16 := point
  fix((x + 0.07857mm, y + 0.01937mm)) p16
  p17 := point
  fix((x + 0.09423mm, y + 0.01258mm)) p17
  p18 := point
  fix((x + 0.12597mm, y + 0.00252mm)) p18
  p19 := point
  fix((x + 0.14453mm, y + 0mm)) p19
  p20 := point
  fix((x + 0.1658mm, y + 0mm)) p20
  p21 := point
  fix((x + 0.18867mm, y + 0mm)) p21
  p22 := point
  fix((x + 0.20962mm, y + 0.00442mm)) p22
  p23 := point
  fix((x + 0.24768mm, y + 0.02208mm)) p23
  p24 := point
  fix((x + 0.26513mm, y + 0.03533mm)) p24
  p25 := point
  fix((x + 0.281mm, y + 0.053mm)) p25
  p26 := point
  fix((x + 0.296mm, y + 0.07mm)) p26
  p27 := point
  fix((x + 0.30792mm, y + 0.09102mm)) p27
  p28 := point
  fix((x + 0.32558mm, y + 0.14108mm)) p28
  p29 := point
  fix((x + 0.33mm, y + 0.16927mm)) p29
  e0_0 := spline(p0, p1, p2, p3, p4, p5) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_1 := spline(p5, p6, p7, p8, p9, p10) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_2 := line(p10, p11)
  e0_3 := line(p11, p12)
  e0_4 := line(p12, p13)
  e0_5 := line(p13, p14)
  e0_6 := line(p14, p15)
  e0_7 := spline(p15, p16, p17, p18, p19, p20) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_8 := spline(p20, p21, p22, p23, p24, p25) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_9 := spline(p25, p26, p27, p28, p29, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  p30 := point
  fix((x + 0.2649mm, y + 0.1991mm)) p30
  p31 := point
  fix((x + 0.2649mm, y + 0.1503mm)) p31
  p32 := point
  fix((x + 0.255mm, y + 0.11447mm)) p32
  p33 := point
  fix((x + 0.2154mm, y + 0.06873mm)) p33
  p34 := point
  fix((x + 0.18803mm, y + 0.0573mm)) p34
  p35 := point
  fix((x + 0.1531mm, y + 0.0573mm)) p35
  p36 := point
  fix((x + 0.13677mm, y + 0.0573mm)) p36
  p37 := point
  fix((x + 0.12217mm, y + 0.05887mm)) p37
  p38 := point
  fix((x + 0.09643mm, y + 0.06513mm)) p38
  p39 := point
  fix((x + 0.08103mm, y + 0.0707mm)) p39
  p40 := point
  fix((x + 0.0631mm, y + 0.0787mm)) p40
  p41 := point
  fix((x + 0.0631mm, y + 0.2928mm)) p41
  p42 := point
  fix((x + 0.07923mm, y + 0.30527mm)) p42
  p43 := point
  fix((x + 0.0967mm, y + 0.31547mm)) p43
  p44 := point
  fix((x + 0.1343mm, y + 0.33133mm)) p44
  p45 := point
  fix((x + 0.15287mm, y + 0.3353mm)) p45
  p46 := point
  fix((x + 0.1712mm, y + 0.3353mm)) p46
  p47 := point
  fix((x + 0.20413mm, y + 0.3353mm)) p47
  p48 := point
  fix((x + 0.22798mm, y + 0.32375mm)) p48
  p49 := point
  fix((x + 0.25752mm, y + 0.27755mm)) p49
  p50 := point
  fix((x + 0.2649mm, y + 0.2437mm)) p50
  e1_0 := spline(p30, p31, p32, p33, p34, p35) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_1 := spline(p35, p36, p37, p38, p39, p40) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_2 := line(p40, p41)
  e1_3 := spline(p41, p42, p43, p44, p45, p46) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_4 := spline(p46, p47, p48, p49, p50, p30) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, holes: hole1)
}
component W16(x: Length, y: Length) {
  p0 := point
  fix((x + 0.3458mm, y + 0.2603mm)) p0
  p1 := point
  fix((x + 0.3458mm, y + 0.3473mm)) p1
  p2 := point
  fix((x + 0.33198mm, y + 0.41233mm)) p2
  p3 := point
  fix((x + 0.27672mm, y + 0.49847mm)) p3
  p4 := point
  fix((x + 0.2329mm, y + 0.52mm)) p4
  p5 := point
  fix((x + 0.1729mm, y + 0.52mm)) p5
  p6 := point
  fix((x + 0.11357mm, y + 0.52mm)) p6
  p7 := point
  fix((x + 0.06992mm, y + 0.49882mm)) p7
  p8 := point
  fix((x + 0.01398mm, y + 0.41408mm)) p8
  p9 := point
  fix((x + 0mm, y + 0.3485mm)) p9
  p10 := point
  fix((x + 0mm, y + 0.2597mm)) p10
  p11 := point
  fix((x + 0mm, y + 0.17157mm)) p11
  p12 := point
  fix((x + 0.01382mm, y + 0.10625mm)) p12
  p13 := point
  fix((x + 0.06908mm, y + 0.02125mm)) p13
  p14 := point
  fix((x + 0.1129mm, y + 0mm)) p14
  p15 := point
  fix((x + 0.1729mm, y + 0mm)) p15
  p16 := point
  fix((x + 0.23197mm, y + 0mm)) p16
  p17 := point
  fix((x + 0.27555mm, y + 0.02097mm)) p17
  p18 := point
  fix((x + 0.33175mm, y + 0.10483mm)) p18
  p19 := point
  fix((x + 0.3458mm, y + 0.17063mm)) p19
  e0_0 := spline(p0, p1, p2, p3, p4, p5) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_1 := spline(p5, p6, p7, p8, p9, p10) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_2 := spline(p10, p11, p12, p13, p14, p15) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p15, p16, p17, p18, p19, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  p20 := point
  fix((x + 0.2575mm, y + 0.1084mm)) p20
  p21 := point
  fix((x + 0.2499mm, y + 0.09073mm)) p21
  p22 := point
  fix((x + 0.23915mm, y + 0.07755mm)) p22
  p23 := point
  fix((x + 0.21135mm, y + 0.06015mm)) p23
  p24 := point
  fix((x + 0.1939mm, y + 0.0558mm)) p24
  p25 := point
  fix((x + 0.1729mm, y + 0.0558mm)) p25
  p26 := point
  fix((x + 0.1505mm, y + 0.0558mm)) p26
  p27 := point
  fix((x + 0.13253mm, y + 0.06038mm)) p27
  p28 := point
  fix((x + 0.10547mm, y + 0.07872mm)) p28
  p29 := point
  fix((x + 0.095mm, y + 0.092mm)) p29
  p30 := point
  fix((x + 0.0876mm, y + 0.1094mm)) p30
  p31 := point
  fix((x + 0.07953mm, y + 0.12793mm)) p31
  p32 := point
  fix((x + 0.07427mm, y + 0.14892mm)) p32
  p33 := point
  fix((x + 0.06933mm, y + 0.19578mm)) p33
  p34 := point
  fix((x + 0.0681mm, y + 0.2249mm)) p34
  p35 := point
  fix((x + 0.0681mm, y + 0.2597mm)) p35
  p36 := point
  fix((x + 0.0681mm, y + 0.29137mm)) p36
  p37 := point
  fix((x + 0.0695mm, y + 0.32047mm)) p37
  p38 := point
  fix((x + 0.0751mm, y + 0.37353mm)) p38
  p39 := point
  fix((x + 0.0803mm, y + 0.39507mm)) p39
  p40 := point
  fix((x + 0.0879mm, y + 0.4116mm)) p40
  p41 := point
  fix((x + 0.09597mm, y + 0.4292mm)) p41
  p42 := point
  fix((x + 0.10688mm, y + 0.44235mm)) p42
  p43 := point
  fix((x + 0.13442mm, y + 0.45975mm)) p43
  p44 := point
  fix((x + 0.15183mm, y + 0.4641mm)) p44
  p45 := point
  fix((x + 0.1729mm, y + 0.4641mm)) p45
  p46 := point
  fix((x + 0.19417mm, y + 0.4641mm)) p46
  p47 := point
  fix((x + 0.21157mm, y + 0.45975mm)) p47
  p48 := point
  fix((x + 0.23863mm, y + 0.44235mm)) p48
  p49 := point
  fix((x + 0.24933mm, y + 0.42943mm)) p49
  p50 := point
  fix((x + 0.2572mm, y + 0.4123mm)) p50
  p51 := point
  fix((x + 0.26527mm, y + 0.3949mm)) p51
  p52 := point
  fix((x + 0.27068mm, y + 0.3737mm)) p52
  p53 := point
  fix((x + 0.27622mm, y + 0.3237mm)) p53
  p54 := point
  fix((x + 0.2776mm, y + 0.29423mm)) p54
  p55 := point
  fix((x + 0.2776mm, y + 0.2603mm)) p55
  p56 := point
  fix((x + 0.2776mm, y + 0.22597mm)) p56
  p57 := point
  fix((x + 0.27622mm, y + 0.19658mm)) p57
  p58 := point
  fix((x + 0.27068mm, y + 0.14772mm)) p58
  p59 := point
  fix((x + 0.26537mm, y + 0.12647mm)) p59
  e1_0 := spline(p20, p21, p22, p23, p24, p25) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_1 := spline(p25, p26, p27, p28, p29, p30) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_2 := spline(p30, p31, p32, p33, p34, p35) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_3 := spline(p35, p36, p37, p38, p39, p40) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_4 := spline(p40, p41, p42, p43, p44, p45) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_5 := spline(p45, p46, p47, p48, p49, p50) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_6 := spline(p50, p51, p52, p53, p54, p55) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_7 := spline(p55, p56, p57, p58, p59, p20) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4, e1_5, e1_6, e1_7)
  outline := face(e0_0, e0_1, e0_2, e0_3, holes: hole1)
}
component W17(x: Length, y: Length) {
  p0 := point
  fix((x + 0mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.0802mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.0802mm, y + 0.096mm)) p2
  p3 := point
  fix((x + 0mm, y + 0.096mm)) p3
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3)
}
component W18(x: Length, y: Length) {
  p0 := point
  fix((x + 0mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.2707mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.2707mm, y + 0.0516mm)) p2
  p3 := point
  fix((x + 0.1686mm, y + 0.0516mm)) p3
  p4 := point
  fix((x + 0.1686mm, y + 0.5mm)) p4
  p5 := point
  fix((x + 0.1165mm, y + 0.5mm)) p5
  p6 := point
  fix((x + 0.11563mm, y + 0.4854mm)) p6
  p7 := point
  fix((x + 0.11223mm, y + 0.47377mm)) p7
  p8 := point
  fix((x + 0.10037mm, y + 0.45643mm)) p8
  p9 := point
  fix((x + 0.09227mm, y + 0.44927mm)) p9
  p10 := point
  fix((x + 0.082mm, y + 0.4436mm)) p10
  p11 := point
  fix((x + 0.07367mm, y + 0.43913mm)) p11
  p12 := point
  fix((x + 0.06145mm, y + 0.43572mm)) p12
  p13 := point
  fix((x + 0.02925mm, y + 0.43098mm)) p13
  p14 := point
  fix((x + 0.01413mm, y + 0.4298mm)) p14
  p15 := point
  fix((x + 0mm, y + 0.4298mm)) p15
  p16 := point
  fix((x + 0mm, y + 0.3839mm)) p16
  p17 := point
  fix((x + 0.1041mm, y + 0.3839mm)) p17
  p18 := point
  fix((x + 0.1041mm, y + 0.0516mm)) p18
  p19 := point
  fix((x + 0mm, y + 0.0516mm)) p19
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := line(p2, p3)
  e0_3 := line(p3, p4)
  e0_4 := line(p4, p5)
  e0_5 := spline(p5, p6, p7, p8, p9, p10) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := spline(p10, p11, p12, p13, p14, p15) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_7 := line(p15, p16)
  e0_8 := line(p16, p17)
  e0_9 := line(p17, p18)
  e0_10 := line(p18, p19)
  e0_11 := line(p19, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11)
}
component W19(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2505mm, y + 0mm)) p0
  p1 := point
  fix((x + 0.3136mm, y + 0mm)) p1
  p2 := point
  fix((x + 0.3136mm, y + 0.2433mm)) p2
  p3 := point
  fix((x + 0.3136mm, y + 0.28923mm)) p3
  p4 := point
  fix((x + 0.30297mm, y + 0.32438mm)) p4
  p5 := point
  fix((x + 0.26043mm, y + 0.37312mm)) p5
  p6 := point
  fix((x + 0.22953mm, y + 0.3853mm)) p6
  p7 := point
  fix((x + 0.189mm, y + 0.3853mm)) p7
  p8 := point
  fix((x + 0.16687mm, y + 0.3853mm)) p8
  p9 := point
  fix((x + 0.14528mm, y + 0.38072mm)) p9
  p10 := point
  fix((x + 0.10322mm, y + 0.36238mm)) p10
  p11 := point
  fix((x + 0.08283mm, y + 0.34963mm)) p11
  p12 := point
  fix((x + 0.0631mm, y + 0.3333mm)) p12
  p13 := point
  fix((x + 0.0631mm, y + 0.5229mm)) p13
  p14 := point
  fix((x + 0mm, y + 0.5229mm)) p14
  p15 := point
  fix((x + 0mm, y + 0mm)) p15
  p16 := point
  fix((x + 0.0631mm, y + 0mm)) p16
  p17 := point
  fix((x + 0.0631mm, y + 0.2799mm)) p17
  p18 := point
  fix((x + 0.08037mm, y + 0.2931mm)) p18
  p19 := point
  fix((x + 0.0984mm, y + 0.30395mm)) p19
  p20 := point
  fix((x + 0.136mm, y + 0.32095mm)) p20
  p21 := point
  fix((x + 0.154mm, y + 0.3252mm)) p21
  p22 := point
  fix((x + 0.1712mm, y + 0.3252mm)) p22
  p23 := point
  fix((x + 0.188mm, y + 0.3252mm)) p23
  p24 := point
  fix((x + 0.20167mm, y + 0.3229mm)) p24
  p25 := point
  fix((x + 0.22273mm, y + 0.3137mm)) p25
  p26 := point
  fix((x + 0.2308mm, y + 0.3067mm)) p26
  p27 := point
  fix((x + 0.2364mm, y + 0.2973mm)) p27
  p28 := point
  fix((x + 0.24173mm, y + 0.28883mm)) p28
  p29 := point
  fix((x + 0.24542mm, y + 0.27705mm)) p29
  p30 := point
  fix((x + 0.24948mm, y + 0.24685mm)) p30
  p31 := point
  fix((x + 0.2505mm, y + 0.23067mm)) p31
  p32 := point
  fix((x + 0.2505mm, y + 0.2134mm)) p32
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := spline(p2, p3, p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := line(p12, p13)
  e0_5 := line(p13, p14)
  e0_6 := line(p14, p15)
  e0_7 := line(p15, p16)
  e0_8 := line(p16, p17)
  e0_9 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := spline(p22, p23, p24, p25, p26, p27) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p27, p28, p29, p30, p31, p32) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := line(p32, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12)
}
component W20(x: Length, y: Length) {
  p0 := point
  fix((x + 0.3042mm, y + 0.0319mm)) p0
  p1 := point
  fix((x + 0.3042mm, y + 0.1017mm)) p1
  p2 := point
  fix((x + 0.3008mm, y + 0.1017mm)) p2
  p3 := point
  fix((x + 0.29613mm, y + 0.09783mm)) p3
  p4 := point
  fix((x + 0.28977mm, y + 0.09323mm)) p4
  p5 := point
  fix((x + 0.27363mm, y + 0.08257mm)) p5
  p6 := point
  fix((x + 0.265mm, y + 0.07753mm)) p6
  p7 := point
  fix((x + 0.2558mm, y + 0.0728mm)) p7
  p8 := point
  fix((x + 0.24533mm, y + 0.06733mm)) p8
  p9 := point
  fix((x + 0.23348mm, y + 0.0629mm)) p9
  p10 := point
  fix((x + 0.20702mm, y + 0.0561mm)) p10
  p11 := point
  fix((x + 0.19403mm, y + 0.0544mm)) p11
  p12 := point
  fix((x + 0.1813mm, y + 0.0544mm)) p12
  p13 := point
  fix((x + 0.14457mm, y + 0.0544mm)) p13
  p14 := point
  fix((x + 0.11607mm, y + 0.06665mm)) p14
  p15 := point
  fix((x + 0.07553mm, y + 0.11565mm)) p15
  p16 := point
  fix((x + 0.0654mm, y + 0.1507mm)) p16
  p17 := point
  fix((x + 0.0654mm, y + 0.1963mm)) p17
  p18 := point
  fix((x + 0.0654mm, y + 0.24323mm)) p18
  p19 := point
  fix((x + 0.07577mm, y + 0.27883mm)) p19
  p20 := point
  fix((x + 0.11723mm, y + 0.32737mm)) p20
  p21 := point
  fix((x + 0.1455mm, y + 0.3395mm)) p21
  p22 := point
  fix((x + 0.1813mm, y + 0.3395mm)) p22
  p23 := point
  fix((x + 0.20077mm, y + 0.3395mm)) p23
  p24 := point
  fix((x + 0.22075mm, y + 0.33542mm)) p24
  p25 := point
  fix((x + 0.26175mm, y + 0.31908mm)) p25
  p26 := point
  fix((x + 0.2816mm, y + 0.3074mm)) p26
  p27 := point
  fix((x + 0.3008mm, y + 0.2922mm)) p27
  p28 := point
  fix((x + 0.3042mm, y + 0.2922mm)) p28
  p29 := point
  fix((x + 0.3042mm, y + 0.3626mm)) p29
  p30 := point
  fix((x + 0.28693mm, y + 0.37133mm)) p30
  p31 := point
  fix((x + 0.26795mm, y + 0.37873mm)) p31
  p32 := point
  fix((x + 0.22655mm, y + 0.39087mm)) p32
  p33 := point
  fix((x + 0.20547mm, y + 0.3939mm)) p33
  p34 := point
  fix((x + 0.184mm, y + 0.3939mm)) p34
  p35 := point
  fix((x + 0.12867mm, y + 0.3939mm)) p35
  p36 := point
  fix((x + 0.08417mm, y + 0.37637mm)) p36
  p37 := point
  fix((x + 0.01683mm, y + 0.30623mm)) p37
  p38 := point
  fix((x + 0mm, y + 0.2579mm)) p38
  p39 := point
  fix((x + 0mm, y + 0.1963mm)) p39
  p40 := point
  fix((x + 0mm, y + 0.16323mm)) p40
  p41 := point
  fix((x + 0.00447mm, y + 0.13433mm)) p41
  p42 := point
  fix((x + 0.02233mm, y + 0.08487mm)) p42
  p43 := point
  fix((x + 0.03497mm, y + 0.0644mm)) p43
  p44 := point
  fix((x + 0.0513mm, y + 0.0482mm)) p44
  p45 := point
  fix((x + 0.06743mm, y + 0.032mm)) p45
  p46 := point
  fix((x + 0.0868mm, y + 0.01992mm)) p46
  p47 := point
  fix((x + 0.132mm, y + 0.00398mm)) p47
  p48 := point
  fix((x + 0.15687mm, y + 0mm)) p48
  p49 := point
  fix((x + 0.184mm, y + 0mm)) p49
  p50 := point
  fix((x + 0.20527mm, y + 0mm)) p50
  p51 := point
  fix((x + 0.22535mm, y + 0.0028mm)) p51
  p52 := point
  fix((x + 0.26315mm, y + 0.014mm)) p52
  p53 := point
  fix((x + 0.28313mm, y + 0.02183mm)) p53
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := spline(p2, p3, p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p12, p13, p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := spline(p22, p23, p24, p25, p26, p27) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_7 := line(p27, p28)
  e0_8 := line(p28, p29)
  e0_9 := spline(p29, p30, p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := spline(p34, p35, p36, p37, p38, p39) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p39, p40, p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := spline(p44, p45, p46, p47, p48, p49) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_13 := spline(p49, p50, p51, p52, p53, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13)
}
component W21(x: Length, y: Length) {
  p0 := point
  fix((x + 0.4147mm, y + 0.0453mm)) p0
  p1 := point
  fix((x + 0.4147mm, y + 0.1232mm)) p1
  p2 := point
  fix((x + 0.41mm, y + 0.1232mm)) p2
  p3 := point
  fix((x + 0.3856mm, y + 0.1012mm)) p3
  p4 := point
  fix((x + 0.3594mm, y + 0.08472mm)) p4
  p5 := point
  fix((x + 0.3034mm, y + 0.06278mm)) p5
  p6 := point
  fix((x + 0.2734mm, y + 0.0573mm)) p6
  p7 := point
  fix((x + 0.2414mm, y + 0.0573mm)) p7
  p8 := point
  fix((x + 0.21813mm, y + 0.0573mm)) p8
  p9 := point
  fix((x + 0.19603mm, y + 0.06128mm)) p9
  p10 := point
  fix((x + 0.15417mm, y + 0.07722mm)) p10
  p11 := point
  fix((x + 0.13587mm, y + 0.0895mm)) p11
  p12 := point
  fix((x + 0.1202mm, y + 0.1061mm)) p12
  p13 := point
  fix((x + 0.1052mm, y + 0.1221mm)) p13
  p14 := point
  fix((x + 0.09293mm, y + 0.14278mm)) p14
  p15 := point
  fix((x + 0.07387mm, y + 0.19352mm)) p15
  p16 := point
  fix((x + 0.0691mm, y + 0.22383mm)) p16
  p17 := point
  fix((x + 0.0691mm, y + 0.2591mm)) p17
  p18 := point
  fix((x + 0.0691mm, y + 0.29283mm)) p18
  p19 := point
  fix((x + 0.07342mm, y + 0.32257mm)) p19
  p20 := point
  fix((x + 0.09068mm, y + 0.37403mm)) p20
  p21 := point
  fix((x + 0.10273mm, y + 0.39533mm)) p21
  p22 := point
  fix((x + 0.1182mm, y + 0.4122mm)) p22
  p23 := point
  fix((x + 0.13407mm, y + 0.42947mm)) p23
  p24 := point
  fix((x + 0.15213mm, y + 0.4422mm)) p24
  p25 := point
  fix((x + 0.19267mm, y + 0.4586mm)) p25
  p26 := point
  fix((x + 0.21543mm, y + 0.4627mm)) p26
  p27 := point
  fix((x + 0.2407mm, y + 0.4627mm)) p27
  p28 := point
  fix((x + 0.27163mm, y + 0.4627mm)) p28
  p29 := point
  fix((x + 0.30063mm, y + 0.45747mm)) p29
  p30 := point
  fix((x + 0.35477mm, y + 0.43653mm)) p30
  p31 := point
  fix((x + 0.38207mm, y + 0.4198mm)) p31
  p32 := point
  fix((x + 0.4096mm, y + 0.3968mm)) p32
  p33 := point
  fix((x + 0.4147mm, y + 0.3968mm)) p33
  p34 := point
  fix((x + 0.4147mm, y + 0.4759mm)) p34
  p35 := point
  fix((x + 0.38197mm, y + 0.4923mm)) p35
  p36 := point
  fix((x + 0.35223mm, y + 0.50375mm)) p36
  p37 := point
  fix((x + 0.29877mm, y + 0.51675mm)) p37
  p38 := point
  fix((x + 0.27197mm, y + 0.52mm)) p38
  p39 := point
  fix((x + 0.2451mm, y + 0.52mm)) p39
  p40 := point
  fix((x + 0.20837mm, y + 0.52mm)) p40
  p41 := point
  fix((x + 0.17495mm, y + 0.51427mm)) p41
  p42 := point
  fix((x + 0.11475mm, y + 0.49133mm)) p42
  p43 := point
  fix((x + 0.08907mm, y + 0.47473mm)) p43
  p44 := point
  fix((x + 0.0678mm, y + 0.453mm)) p44
  p45 := point
  fix((x + 0.04587mm, y + 0.43047mm)) p45
  p46 := point
  fix((x + 0.02908mm, y + 0.40292mm)) p46
  p47 := point
  fix((x + 0.00582mm, y + 0.33778mm)) p47
  p48 := point
  fix((x + 0mm, y + 0.30083mm)) p48
  p49 := point
  fix((x + 0mm, y + 0.2595mm)) p49
  p50 := point
  fix((x + 0mm, y + 0.2159mm)) p50
  p51 := point
  fix((x + 0.00603mm, y + 0.17763mm)) p51
  p52 := point
  fix((x + 0.03017mm, y + 0.11177mm)) p52
  p53 := point
  fix((x + 0.04697mm, y + 0.08463mm)) p53
  p54 := point
  fix((x + 0.0685mm, y + 0.0633mm)) p54
  p55 := point
  fix((x + 0.09043mm, y + 0.0415mm)) p55
  p56 := point
  fix((x + 0.11623mm, y + 0.0255mm)) p56
  p57 := point
  fix((x + 0.17557mm, y + 0.0051mm)) p57
  p58 := point
  fix((x + 0.20853mm, y + 0mm)) p58
  p59 := point
  fix((x + 0.2448mm, y + 0mm)) p59
  p60 := point
  fix((x + 0.264mm, y + 0mm)) p60
  p61 := point
  fix((x + 0.2816mm, y + 0.0015mm)) p61
  p62 := point
  fix((x + 0.3136mm, y + 0.0075mm)) p62
  p63 := point
  fix((x + 0.32843mm, y + 0.01113mm)) p63
  p64 := point
  fix((x + 0.3421mm, y + 0.0154mm)) p64
  p65 := point
  fix((x + 0.35823mm, y + 0.02053mm)) p65
  p66 := point
  fix((x + 0.37128mm, y + 0.02545mm)) p66
  p67 := point
  fix((x + 0.39122mm, y + 0.03485mm)) p67
  p68 := point
  fix((x + 0.40237mm, y + 0.0399mm)) p68
  e0_0 := line(p0, p1)
  e0_1 := line(p1, p2)
  e0_2 := spline(p2, p3, p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p12, p13, p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := spline(p22, p23, p24, p25, p26, p27) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_7 := spline(p27, p28, p29, p30, p31, p32) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_8 := line(p32, p33)
  e0_9 := line(p33, p34)
  e0_10 := spline(p34, p35, p36, p37, p38, p39) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p39, p40, p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := spline(p44, p45, p46, p47, p48, p49) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_13 := spline(p49, p50, p51, p52, p53, p54) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_14 := spline(p54, p55, p56, p57, p58, p59) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_15 := spline(p59, p60, p61, p62, p63, p64) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_16 := spline(p64, p65, p66, p67, p68, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16)
}
component W22(x: Length, y: Length) {
  p0 := point
  fix((x + 0.3771mm, y + 0.1539mm)) p0
  p1 := point
  fix((x + 0.3771mm, y + 0.18863mm)) p1
  p2 := point
  fix((x + 0.36737mm, y + 0.21737mm)) p2
  p3 := point
  fix((x + 0.32843mm, y + 0.26283mm)) p3
  p4 := point
  fix((x + 0.3018mm, y + 0.2777mm)) p4
  p5 := point
  fix((x + 0.268mm, y + 0.2847mm)) p5
  p6 := point
  fix((x + 0.268mm, y + 0.2874mm)) p6
  p7 := point
  fix((x + 0.28813mm, y + 0.29767mm)) p7
  p8 := point
  fix((x + 0.30425mm, y + 0.31112mm)) p8
  p9 := point
  fix((x + 0.32845mm, y + 0.34438mm)) p9
  p10 := point
  fix((x + 0.3345mm, y + 0.36453mm)) p10
  p11 := point
  fix((x + 0.3345mm, y + 0.3882mm)) p11
  p12 := point
  fix((x + 0.3345mm, y + 0.40913mm)) p12
  p13 := point
  fix((x + 0.33035mm, y + 0.42713mm)) p13
  p14 := point
  fix((x + 0.31375mm, y + 0.45727mm)) p14
  p15 := point
  fix((x + 0.30043mm, y + 0.4696mm)) p15
  p16 := point
  fix((x + 0.2821mm, y + 0.4792mm)) p16
  p17 := point
  fix((x + 0.26557mm, y + 0.48767mm)) p17
  p18 := point
  fix((x + 0.24823mm, y + 0.49325mm)) p18
  p19 := point
  fix((x + 0.21197mm, y + 0.49865mm)) p19
  p20 := point
  fix((x + 0.18463mm, y + 0.5mm)) p20
  p21 := point
  fix((x + 0.1481mm, y + 0.5mm)) p21
  p22 := point
  fix((x + 0mm, y + 0.5mm)) p22
  p23 := point
  fix((x + 0mm, y + 0mm)) p23
  p24 := point
  fix((x + 0.1773mm, y + 0mm)) p24
  p25 := point
  fix((x + 0.21203mm, y + 0mm)) p25
  p26 := point
  fix((x + 0.24065mm, y + 0.00313mm)) p26
  p27 := point
  fix((x + 0.28565mm, y + 0.01567mm)) p27
  p28 := point
  fix((x + 0.3063mm, y + 0.0262mm)) p28
  p29 := point
  fix((x + 0.3251mm, y + 0.041mm)) p29
  p30 := point
  fix((x + 0.34097mm, y + 0.05333mm)) p30
  p31 := point
  fix((x + 0.3536mm, y + 0.06902mm)) p31
  p32 := point
  fix((x + 0.3724mm, y + 0.10708mm)) p32
  p33 := point
  fix((x + 0.3771mm, y + 0.12903mm)) p33
  e0_0 := spline(p0, p1, p2, p3, p4, p5) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_1 := line(p5, p6)
  e0_2 := spline(p6, p7, p8, p9, p10, p11) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p11, p12, p13, p14, p15, p16) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p16, p17, p18, p19, p20, p21) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := line(p21, p22)
  e0_6 := line(p22, p23)
  e0_7 := line(p23, p24)
  e0_8 := spline(p24, p25, p26, p27, p28, p29) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_9 := spline(p29, p30, p31, p32, p33, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  p34 := point
  fix((x + 0.308mm, y + 0.151mm)) p34
  p35 := point
  fix((x + 0.308mm, y + 0.1334mm)) p35
  p36 := point
  fix((x + 0.30508mm, y + 0.11905mm)) p36
  p37 := point
  fix((x + 0.29342mm, y + 0.09685mm)) p37
  p38 := point
  fix((x + 0.28423mm, y + 0.08697mm)) p38
  p39 := point
  fix((x + 0.2717mm, y + 0.0783mm)) p39
  p40 := point
  fix((x + 0.25983mm, y + 0.0703mm)) p40
  p41 := point
  fix((x + 0.24462mm, y + 0.0648mm)) p41
  p42 := point
  fix((x + 0.20748mm, y + 0.0588mm)) p42
  p43 := point
  fix((x + 0.18363mm, y + 0.0573mm)) p43
  p44 := point
  fix((x + 0.1545mm, y + 0.0573mm)) p44
  p45 := point
  fix((x + 0.0665mm, y + 0.0573mm)) p45
  p46 := point
  fix((x + 0.0665mm, y + 0.2421mm)) p46
  p47 := point
  fix((x + 0.171mm, y + 0.2421mm)) p47
  p48 := point
  fix((x + 0.19293mm, y + 0.2421mm)) p48
  p49 := point
  fix((x + 0.21157mm, y + 0.24127mm)) p49
  p50 := point
  fix((x + 0.24223mm, y + 0.23793mm)) p50
  p51 := point
  fix((x + 0.25527mm, y + 0.2343mm)) p51
  p52 := point
  fix((x + 0.266mm, y + 0.2287mm)) p52
  p53 := point
  fix((x + 0.28187mm, y + 0.2205mm)) p53
  p54 := point
  fix((x + 0.29283mm, y + 0.2105mm)) p54
  p55 := point
  fix((x + 0.30497mm, y + 0.1869mm)) p55
  p56 := point
  fix((x + 0.308mm, y + 0.171mm)) p56
  e1_0 := spline(p34, p35, p36, p37, p38, p39) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_1 := spline(p39, p40, p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_2 := line(p44, p45)
  e1_3 := line(p45, p46)
  e1_4 := line(p46, p47)
  e1_5 := spline(p47, p48, p49, p50, p51, p52) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_6 := spline(p52, p53, p54, p55, p56, p34) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  p57 := point
  fix((x + 0.2653mm, y + 0.379mm)) p57
  p58 := point
  fix((x + 0.2653mm, y + 0.3646mm)) p58
  p59 := point
  fix((x + 0.26312mm, y + 0.35212mm)) p59
  p60 := point
  fix((x + 0.25438mm, y + 0.33098mm)) p60
  p61 := point
  fix((x + 0.24695mm, y + 0.32237mm)) p61
  p62 := point
  fix((x + 0.22595mm, y + 0.30903mm)) p62
  p63 := point
  fix((x + 0.21453mm, y + 0.30465mm)) p63
  p64 := point
  fix((x + 0.18987mm, y + 0.30045mm)) p64
  p65 := point
  fix((x + 0.1733mm, y + 0.2994mm)) p65
  p66 := point
  fix((x + 0.1525mm, y + 0.2994mm)) p66
  p67 := point
  fix((x + 0.0665mm, y + 0.2994mm)) p67
  p68 := point
  fix((x + 0.0665mm, y + 0.4426mm)) p68
  p69 := point
  fix((x + 0.1458mm, y + 0.4426mm)) p69
  p70 := point
  fix((x + 0.16793mm, y + 0.4426mm)) p70
  p71 := point
  fix((x + 0.1865mm, y + 0.44188mm)) p71
  p72 := point
  fix((x + 0.2165mm, y + 0.43902mm)) p72
  p73 := point
  fix((x + 0.22927mm, y + 0.4353mm)) p73
  p74 := point
  fix((x + 0.2398mm, y + 0.4293mm)) p74
  p75 := point
  fix((x + 0.24873mm, y + 0.42423mm)) p75
  p76 := point
  fix((x + 0.25522mm, y + 0.41758mm)) p76
  p77 := point
  fix((x + 0.26328mm, y + 0.40112mm)) p77
  p78 := point
  fix((x + 0.2653mm, y + 0.391mm)) p78
  e2_0 := spline(p57, p58, p59, p60, p61, p62, p63, p64, p65, p66) knots [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4, 4]
  e2_1 := line(p66, p67)
  e2_2 := line(p67, p68)
  e2_3 := line(p68, p69)
  e2_4 := spline(p69, p70, p71, p72, p73, p74) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e2_5 := spline(p74, p75, p76, p77, p78, p57) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4, e1_5, e1_6)
  hole2 := face(e2_0, e2_1, e2_2, e2_3, e2_4, e2_5)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, holes: hole1, hole2)
}
component W23(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2925mm, y + 0.251mm)) p0
  p1 := point
  fix((x + 0.28283mm, y + 0.25953mm)) p1
  p2 := point
  fix((x + 0.27107mm, y + 0.26665mm)) p2
  p3 := point
  fix((x + 0.24333mm, y + 0.27805mm)) p3
  p4 := point
  fix((x + 0.23103mm, y + 0.2818mm)) p4
  p5 := point
  fix((x + 0.2203mm, y + 0.2836mm)) p5
  p6 := point
  fix((x + 0.2203mm, y + 0.2883mm)) p6
  p7 := point
  fix((x + 0.24697mm, y + 0.29363mm)) p7
  p8 := point
  fix((x + 0.27008mm, y + 0.30663mm)) p8
  p9 := point
  fix((x + 0.30922mm, y + 0.34797mm)) p9
  p10 := point
  fix((x + 0.319mm, y + 0.37213mm)) p10
  p11 := point
  fix((x + 0.319mm, y + 0.3998mm)) p11
  p12 := point
  fix((x + 0.319mm, y + 0.42013mm)) p12
  p13 := point
  fix((x + 0.31487mm, y + 0.4379mm)) p13
  p14 := point
  fix((x + 0.29833mm, y + 0.4683mm)) p14
  p15 := point
  fix((x + 0.28613mm, y + 0.48123mm)) p15
  p16 := point
  fix((x + 0.27mm, y + 0.4919mm)) p16
  p17 := point
  fix((x + 0.255mm, y + 0.50177mm)) p17
  p18 := point
  fix((x + 0.23822mm, y + 0.50893mm)) p18
  p19 := point
  fix((x + 0.20108mm, y + 0.51787mm)) p19
  p20 := point
  fix((x + 0.1796mm, y + 0.5201mm)) p20
  p21 := point
  fix((x + 0.1552mm, y + 0.5201mm)) p21
  p22 := point
  fix((x + 0.13033mm, y + 0.5201mm)) p22
  p23 := point
  fix((x + 0.10463mm, y + 0.5168mm)) p23
  p24 := point
  fix((x + 0.05157mm, y + 0.5036mm)) p24
  p25 := point
  fix((x + 0.03037mm, y + 0.49637mm)) p25
  p26 := point
  fix((x + 0.0145mm, y + 0.4885mm)) p26
  p27 := point
  fix((x + 0.0145mm, y + 0.4184mm)) p27
  p28 := point
  fix((x + 0.0178mm, y + 0.4184mm)) p28
  p29 := point
  fix((x + 0.03907mm, y + 0.43247mm)) p29
  p30 := point
  fix((x + 0.06168mm, y + 0.44338mm)) p30
  p31 := point
  fix((x + 0.10962mm, y + 0.45892mm)) p31
  p32 := point
  fix((x + 0.13223mm, y + 0.4628mm)) p32
  p33 := point
  fix((x + 0.1535mm, y + 0.4628mm)) p33
  p34 := point
  fix((x + 0.16737mm, y + 0.4628mm)) p34
  p35 := point
  fix((x + 0.17978mm, y + 0.46168mm)) p35
  p36 := point
  fix((x + 0.20172mm, y + 0.45722mm)) p36
  p37 := point
  fix((x + 0.212mm, y + 0.45317mm)) p37
  p38 := point
  fix((x + 0.2216mm, y + 0.4473mm)) p38
  p39 := point
  fix((x + 0.2308mm, y + 0.4415mm)) p39
  p40 := point
  fix((x + 0.23797mm, y + 0.43405mm)) p40
  p41 := point
  fix((x + 0.24823mm, y + 0.41585mm)) p41
  p42 := point
  fix((x + 0.2508mm, y + 0.40527mm)) p42
  p43 := point
  fix((x + 0.2508mm, y + 0.3932mm)) p43
  p44 := point
  fix((x + 0.2508mm, y + 0.36587mm)) p44
  p45 := point
  fix((x + 0.24068mm, y + 0.34508mm)) p45
  p46 := point
  fix((x + 0.20022mm, y + 0.31662mm)) p46
  p47 := point
  fix((x + 0.17307mm, y + 0.3095mm)) p47
  p48 := point
  fix((x + 0.139mm, y + 0.3095mm)) p48
  p49 := point
  fix((x + 0.1155mm, y + 0.3095mm)) p49
  p50 := point
  fix((x + 0.1155mm, y + 0.2536mm)) p50
  p51 := point
  fix((x + 0.1457mm, y + 0.2536mm)) p51
  p52 := point
  fix((x + 0.1623mm, y + 0.2536mm)) p52
  p53 := point
  fix((x + 0.17777mm, y + 0.25232mm)) p53
  p54 := point
  fix((x + 0.20643mm, y + 0.24718mm)) p54
  p55 := point
  fix((x + 0.21863mm, y + 0.2424mm)) p55
  p56 := point
  fix((x + 0.2287mm, y + 0.2354mm)) p56
  p57 := point
  fix((x + 0.23877mm, y + 0.22867mm)) p57
  p58 := point
  fix((x + 0.24665mm, y + 0.21942mm)) p58
  p59 := point
  fix((x + 0.25805mm, y + 0.19588mm)) p59
  p60 := point
  fix((x + 0.2609mm, y + 0.181mm)) p60
  p61 := point
  fix((x + 0.2609mm, y + 0.163mm)) p61
  p62 := point
  fix((x + 0.2609mm, y + 0.14487mm)) p62
  p63 := point
  fix((x + 0.25838mm, y + 0.12985mm)) p63
  p64 := point
  fix((x + 0.24832mm, y + 0.10605mm)) p64
  p65 := point
  fix((x + 0.24067mm, y + 0.09517mm)) p65
  p66 := point
  fix((x + 0.2304mm, y + 0.0853mm)) p66
  p67 := point
  fix((x + 0.22053mm, y + 0.0761mm)) p67
  p68 := point
  fix((x + 0.20765mm, y + 0.06913mm)) p68
  p69 := point
  fix((x + 0.17585mm, y + 0.05967mm)) p69
  p70 := point
  fix((x + 0.16087mm, y + 0.0573mm)) p70
  p71 := point
  fix((x + 0.1468mm, y + 0.0573mm)) p71
  p72 := point
  fix((x + 0.1228mm, y + 0.0573mm)) p72
  p73 := point
  fix((x + 0.09793mm, y + 0.06152mm)) p73
  p74 := point
  fix((x + 0.04647mm, y + 0.07838mm)) p74
  p75 := point
  fix((x + 0.0241mm, y + 0.08897mm)) p75
  p76 := point
  fix((x + 0.0051mm, y + 0.1017mm)) p76
  p77 := point
  fix((x + 0mm, y + 0.1017mm)) p77
  p78 := point
  fix((x + 0mm, y + 0.0316mm)) p78
  p79 := point
  fix((x + 0.01727mm, y + 0.02373mm)) p79
  p80 := point
  fix((x + 0.03933mm, y + 0.0165mm)) p80
  p81 := point
  fix((x + 0.09307mm, y + 0.0033mm)) p81
  p82 := point
  fix((x + 0.12037mm, y + 0mm)) p82
  p83 := point
  fix((x + 0.1481mm, y + 0mm)) p83
  p84 := point
  fix((x + 0.17517mm, y + 0mm)) p84
  p85 := point
  fix((x + 0.20007mm, y + 0.00375mm)) p85
  p86 := point
  fix((x + 0.24553mm, y + 0.01875mm)) p86
  p87 := point
  fix((x + 0.2653mm, y + 0.03033mm)) p87
  p88 := point
  fix((x + 0.2821mm, y + 0.046mm)) p88
  p89 := point
  fix((x + 0.2971mm, y + 0.06007mm)) p89
  p90 := point
  fix((x + 0.30873mm, y + 0.07662mm)) p90
  p91 := point
  fix((x + 0.32527mm, y + 0.11468mm)) p91
  p92 := point
  fix((x + 0.3294mm, y + 0.1356mm)) p92
  p93 := point
  fix((x + 0.3294mm, y + 0.1584mm)) p93
  p94 := point
  fix((x + 0.3294mm, y + 0.18147mm)) p94
  p95 := point
  fix((x + 0.32593mm, y + 0.20027mm)) p95
  p96 := point
  fix((x + 0.31207mm, y + 0.22933mm)) p96
  p97 := point
  fix((x + 0.30323mm, y + 0.2414mm)) p97
  e0_0 := spline(p0, p1, p2, p3, p4, p5) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_1 := line(p5, p6)
  e0_2 := spline(p6, p7, p8, p9, p10, p11) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_3 := spline(p11, p12, p13, p14, p15, p16) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p16, p17, p18, p19, p20, p21) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := spline(p21, p22, p23, p24, p25, p26) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_6 := line(p26, p27)
  e0_7 := line(p27, p28)
  e0_8 := spline(p28, p29, p30, p31, p32, p33) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_9 := spline(p33, p34, p35, p36, p37, p38) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_10 := spline(p38, p39, p40, p41, p42, p43) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p43, p44, p45, p46, p47, p48) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := line(p48, p49)
  e0_13 := line(p49, p50)
  e0_14 := line(p50, p51)
  e0_15 := spline(p51, p52, p53, p54, p55, p56) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_16 := spline(p56, p57, p58, p59, p60, p61) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_17 := spline(p61, p62, p63, p64, p65, p66) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_18 := spline(p66, p67, p68, p69, p70, p71) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_19 := spline(p71, p72, p73, p74, p75, p76) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_20 := line(p76, p77)
  e0_21 := line(p77, p78)
  e0_22 := spline(p78, p79, p80, p81, p82, p83) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_23 := spline(p83, p84, p85, p86, p87, p88) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_24 := spline(p88, p89, p90, p91, p92, p93) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_25 := spline(p93, p94, p95, p96, p97, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19, e0_20, e0_21, e0_22, e0_23, e0_24, e0_25)
}
component S0(x: Length, y: Length) {
  p0 := point
  fix((x + 0.0308mm, y + 0.6505mm)) p0
  p1 := point
  fix((x + 0.04447mm, y + 0.6241mm)) p1
  p2 := point
  fix((x + 0.08253mm, y + 0.6109mm)) p2
  p3 := point
  fix((x + 0.145mm, y + 0.6109mm)) p3
  p4 := point
  fix((x + 0.7853mm, y + 0.6109mm)) p4
  p5 := point
  fix((x + 0.7848mm, y + 0.5084mm)) p5
  p6 := point
  fix((x + 0.7842mm, y + 0.3892mm)) p6
  p7 := point
  fix((x + 0.76777mm, y + 0.31057mm)) p7
  p8 := point
  fix((x + 0.7355mm, y + 0.2725mm)) p8
  p9 := point
  fix((x + 0.7023mm, y + 0.2305mm)) p9
  p10 := point
  fix((x + 0.62953mm, y + 0.20937mm)) p10
  p11 := point
  fix((x + 0.5172mm, y + 0.2091mm)) p11
  p12 := point
  fix((x + 0.1113mm, y + 0.2081mm)) p12
  p13 := point
  fix((x + 0.0879mm, y + 0.20803mm)) p13
  p14 := point
  fix((x + 0.06837mm, y + 0.20313mm)) p14
  p15 := point
  fix((x + 0.0527mm, y + 0.1934mm)) p15
  p16 := point
  fix((x + 0.01757mm, y + 0.17287mm)) p16
  p17 := point
  fix((x + 0mm, y + 0.14307mm)) p17
  p18 := point
  fix((x + 0mm, y + 0.06493mm)) p18
  p19 := point
  fix((x + 0.01757mm, y + 0.03513mm)) p19
  p20 := point
  fix((x + 0.0527mm, y + 0.0146mm)) p20
  p21 := point
  fix((x + 0.06837mm, y + 0.00487mm)) p21
  p22 := point
  fix((x + 0.0879mm, y + 0mm)) p22
  p23 := point
  fix((x + 0.1113mm, y + 0mm)) p23
  p24 := point
  fix((x + 0.5216mm, y + 0.001mm)) p24
  p25 := point
  fix((x + 0.6408mm, y + 0.00127mm)) p25
  p26 := point
  fix((x + 0.7326mm, y + 0.0156mm)) p26
  p27 := point
  fix((x + 0.797mm, y + 0.044mm)) p27
  p28 := point
  fix((x + 0.88987mm, y + 0.085mm)) p28
  p29 := point
  fix((x + 0.9482mm, y + 0.1626mm)) p29
  p30 := point
  fix((x + 0.972mm, y + 0.2768mm)) p30
  p31 := point
  fix((x + 0.98627mm, y + 0.3452mm)) p31
  p32 := point
  fix((x + 0.9934mm, y + 0.40873mm)) p32
  p33 := point
  fix((x + 0.9934mm, y + 0.4674mm)) p33
  p34 := point
  fix((x + 0.9934mm, y + 0.9069mm)) p34
  p35 := point
  fix((x + 0.9934mm, y + 1.0075mm)) p35
  p36 := point
  fix((x + 0.97023mm, y + 1.09823mm)) p36
  p37 := point
  fix((x + 0.9239mm, y + 1.1791mm)) p37
  p38 := point
  fix((x + 0.87843mm, y + 1.25843mm)) p38
  p39 := point
  fix((x + 0.8171mm, y + 1.32007mm)) p39
  p40 := point
  fix((x + 0.7399mm, y + 1.364mm)) p40
  p41 := point
  fix((x + 0.66763mm, y + 1.40507mm)) p41
  p42 := point
  fix((x + 0.58853mm, y + 1.4256mm)) p42
  p43 := point
  fix((x + 0.5026mm, y + 1.4256mm)) p43
  p44 := point
  fix((x + 0.3746mm, y + 1.4256mm)) p44
  p45 := point
  fix((x + 0.26417mm, y + 1.38317mm)) p45
  p46 := point
  fix((x + 0.1713mm, y + 1.2983mm)) p46
  p47 := point
  fix((x + 0.06103mm, y + 1.19757mm)) p47
  p48 := point
  fix((x + 0.0059mm, y + 1.04853mm)) p48
  p49 := point
  fix((x + 0.0059mm, y + 0.8512mm)) p49
  p50 := point
  fix((x + 0.0059mm, y + 0.74673mm)) p50
  p51 := point
  fix((x + 0.0142mm, y + 0.67983mm)) p51
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := line(p3, p4)
  e0_2 := line(p4, p5)
  e0_3 := spline(p5, p6, p7, p8) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := spline(p8, p9, p10, p11) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_5 := line(p11, p12)
  e0_6 := spline(p12, p13, p14, p15) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_7 := spline(p15, p16, p17, p18, p19, p20) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_8 := spline(p20, p21, p22, p23) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_9 := line(p23, p24)
  e0_10 := spline(p24, p25, p26, p27) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_11 := spline(p27, p28, p29, p30) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_12 := spline(p30, p31, p32, p33) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_13 := line(p33, p34)
  e0_14 := spline(p34, p35, p36, p37) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_15 := spline(p37, p38, p39, p40) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_16 := spline(p40, p41, p42, p43) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_17 := spline(p43, p44, p45, p46) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_18 := spline(p46, p47, p48, p49) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_19 := spline(p49, p50, p51, p0) knots [0, 0, 0, 0, 1, 1, 1, 1]
  p52 := point
  fix((x + 0.2154mm, y + 0.819mm)) p52
  p53 := point
  fix((x + 0.2154mm, y + 0.89127mm)) p53
  p54 := point
  fix((x + 0.21907mm, y + 0.9467mm)) p54
  p55 := point
  fix((x + 0.23373mm, y + 1.0239mm)) p55
  p56 := point
  fix((x + 0.24813mm, y + 1.06177mm)) p56
  p57 := point
  fix((x + 0.2696mm, y + 1.0989mm)) p57
  p58 := point
  fix((x + 0.31553mm, y + 1.17797mm)) p58
  p59 := point
  fix((x + 0.39123mm, y + 1.2175mm)) p59
  p60 := point
  fix((x + 0.4967mm, y + 1.2175mm)) p60
  p61 := point
  fix((x + 0.64123mm, y + 1.2175mm)) p61
  p62 := point
  fix((x + 0.73257mm, y + 1.1467mm)) p62
  p63 := point
  fix((x + 0.7707mm, y + 1.0051mm)) p63
  p64 := point
  fix((x + 0.78043mm, y + 0.96897mm)) p64
  p65 := point
  fix((x + 0.7853mm, y + 0.90693mm)) p65
  p66 := point
  fix((x + 0.7853mm, y + 0.819mm)) p66
  e1_0 := spline(p52, p53, p54, p55, p56, p57) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e1_1 := spline(p57, p58, p59, p60) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_2 := spline(p60, p61, p62, p63) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_3 := spline(p63, p64, p65, p66) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_4 := line(p66, p52)
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19, holes: hole1)
}
component S1(x: Length, y: Length) {
  p0 := point
  fix((x + 0.8158mm, y + 0.9611mm)) p0
  p1 := point
  fix((x + 0.816mm, y + 1.26883mm)) p1
  p2 := point
  fix((x + 0.6691mm, y + 1.423mm)) p2
  p3 := point
  fix((x + 0.3751mm, y + 1.4236mm)) p3
  p4 := point
  fix((x + 0.1114mm, y + 1.4241mm)) p4
  p5 := point
  fix((x + 0.08307mm, y + 1.4241mm)) p5
  p6 := point
  fix((x + 0.0562mm, y + 1.41337mm)) p6
  p7 := point
  fix((x + 0.0308mm, y + 1.3919mm)) p7
  p8 := point
  fix((x + 0.01027mm, y + 1.37337mm)) p8
  p9 := point
  fix((x + 0mm, y + 1.34993mm)) p9
  p10 := point
  fix((x + 0mm, y + 1.29327mm)) p10
  p11 := point
  fix((x + 0.01223mm, y + 1.26837mm)) p11
  p12 := point
  fix((x + 0.0367mm, y + 1.2469mm)) p12
  p13 := point
  fix((x + 0.0601mm, y + 1.22637mm)) p13
  p14 := point
  fix((x + 0.08547mm, y + 1.2161mm)) p14
  p15 := point
  fix((x + 0.1128mm, y + 1.2161mm)) p15
  p16 := point
  fix((x + 0.359mm, y + 1.2161mm)) p16
  p17 := point
  fix((x + 0.44493mm, y + 1.2161mm)) p17
  p18 := point
  fix((x + 0.50697mm, y + 1.199mm)) p18
  p19 := point
  fix((x + 0.5451mm, y + 1.1648mm)) p19
  p20 := point
  fix((x + 0.57243mm, y + 1.14133mm)) p20
  p21 := point
  fix((x + 0.59007mm, y + 1.10813mm)) p21
  p22 := point
  fix((x + 0.598mm, y + 1.0652mm)) p22
  p23 := point
  fix((x + 0.60373mm, y + 1.03393mm)) p23
  p24 := point
  fix((x + 0.6066mm, y + 0.99483mm)) p24
  p25 := point
  fix((x + 0.6066mm, y + 0.9479mm)) p25
  p26 := point
  fix((x + 0.6066mm, y + 0.4761mm)) p26
  p27 := point
  fix((x + 0.6066mm, y + 0.41557mm)) p27
  p28 := point
  fix((x + 0.60197mm, y + 0.36918mm)) p28
  p29 := point
  fix((x + 0.58343mm, y + 0.30472mm)) p29
  p30 := point
  fix((x + 0.56763mm, y + 0.27873mm)) p30
  p31 := point
  fix((x + 0.5453mm, y + 0.259mm)) p31
  p32 := point
  fix((x + 0.50703mm, y + 0.225mm)) p32
  p33 := point
  fix((x + 0.44493mm, y + 0.208mm)) p33
  p34 := point
  fix((x + 0.359mm, y + 0.208mm)) p34
  p35 := point
  fix((x + 0.107mm, y + 0.208mm)) p35
  p36 := point
  fix((x + 0.07867mm, y + 0.208mm)) p36
  p37 := point
  fix((x + 0.05373mm, y + 0.19727mm)) p37
  p38 := point
  fix((x + 0.0322mm, y + 0.1758mm)) p38
  p39 := point
  fix((x + 0.01073mm, y + 0.15627mm)) p39
  p40 := point
  fix((x + 0mm, y + 0.13137mm)) p40
  p41 := point
  fix((x + 0mm, y + 0.1011mm)) p41
  p42 := point
  fix((x + 0mm, y + 0.0669mm)) p42
  p43 := point
  fix((x + 0.01467mm, y + 0.04003mm)) p43
  p44 := point
  fix((x + 0.044mm, y + 0.0205mm)) p44
  p45 := point
  fix((x + 0.06447mm, y + 0.00683mm)) p45
  p46 := point
  fix((x + 0.09377mm, y + 0mm)) p46
  p47 := point
  fix((x + 0.1319mm, y + 0mm)) p47
  p48 := point
  fix((x + 0.3751mm, y + 0.0005mm)) p48
  p49 := point
  fix((x + 0.6691mm, y + 0.0011mm)) p49
  p50 := point
  fix((x + 0.81587mm, y + 0.15527mm)) p50
  p51 := point
  fix((x + 0.8154mm, y + 0.463mm)) p51
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := line(p3, p4)
  e0_2 := spline(p4, p5, p6, p7) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_3 := spline(p7, p8, p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_4 := spline(p12, p13, p14, p15) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_5 := line(p15, p16)
  e0_6 := spline(p16, p17, p18, p19) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_7 := spline(p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_8 := spline(p22, p23, p24, p25) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_9 := line(p25, p26)
  e0_10 := spline(p26, p27, p28, p29, p30, p31) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_12 := line(p34, p35)
  e0_13 := spline(p35, p36, p37, p38) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_14 := spline(p38, p39, p40, p41) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_15 := spline(p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_16 := spline(p44, p45, p46, p47) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_17 := line(p47, p48)
  e0_18 := spline(p48, p49, p50, p51) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_19 := line(p51, p0)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19)
}
component S2(x: Length, y: Length) {
  p0 := point
  fix((x + 0.7737mm, y + 0.2637mm)) p0
  p1 := point
  fix((x + 0.76977mm, y + 0.27343mm)) p1
  p2 := point
  fix((x + 0.75937mm, y + 0.30367mm)) p2
  p3 := point
  fix((x + 0.7425mm, y + 0.3544mm)) p3
  p4 := point
  fix((x + 0.6066mm, y + 0.7633mm)) p4
  p5 := point
  fix((x + 1.0022mm, y + 1.8798mm)) p5
  p6 := point
  fix((x + 1.00713mm, y + 1.89447mm)) p6
  p7 := point
  fix((x + 1.0096mm, y + 1.90813mm)) p7
  p8 := point
  fix((x + 1.0096mm, y + 1.9208mm)) p8
  p9 := point
  fix((x + 1.0096mm, y + 1.9462mm)) p9
  p10 := point
  fix((x + 1.0003mm, y + 1.96963mm)) p10
  p11 := point
  fix((x + 0.9817mm, y + 1.9911mm)) p11
  p12 := point
  fix((x + 0.96217mm, y + 2.01363mm)) p12
  p13 := point
  fix((x + 0.93677mm, y + 2.0249mm)) p13
  p14 := point
  fix((x + 0.9055mm, y + 2.0249mm)) p14
  p15 := point
  fix((x + 0.8557mm, y + 2.0249mm)) p15
  p16 := point
  fix((x + 0.8222mm, y + 1.99943mm)) p16
  p17 := point
  fix((x + 0.805mm, y + 1.9485mm)) p17
  p18 := point
  fix((x + 0.4982mm, y + 1.0402mm)) p18
  p19 := point
  fix((x + 0.2053mm, y + 1.9473mm)) p19
  p20 := point
  fix((x + 0.18857mm, y + 1.99903mm)) p20
  p21 := point
  fix((x + 0.15483mm, y + 2.0249mm)) p21
  p22 := point
  fix((x + 0.1041mm, y + 2.0249mm)) p22
  p23 := point
  fix((x + 0.07377mm, y + 2.0249mm)) p23
  p24 := point
  fix((x + 0.04837mm, y + 2.01363mm)) p24
  p25 := point
  fix((x + 0.0279mm, y + 1.9911mm)) p25
  p26 := point
  fix((x + 0.0093mm, y + 1.97063mm)) p26
  p27 := point
  fix((x + 0mm, y + 1.9472mm)) p27
  p28 := point
  fix((x + 0mm, y + 1.9208mm)) p28
  p29 := point
  fix((x + 0mm, y + 1.90913mm)) p29
  p30 := point
  fix((x + 0.00293mm, y + 1.89547mm)) p30
  p31 := point
  fix((x + 0.0088mm, y + 1.8798mm)) p31
  p32 := point
  fix((x + 0.538mm, y + 0.3238mm)) p32
  p33 := point
  fix((x + 0.57987mm, y + 0.20067mm)) p33
  p34 := point
  fix((x + 0.6242mm, y + 0.11663mm)) p34
  p35 := point
  fix((x + 0.671mm, y + 0.0717mm)) p35
  p36 := point
  fix((x + 0.72087mm, y + 0.0239mm)) p36
  p37 := point
  fix((x + 0.78537mm, y + 0mm)) p37
  p38 := point
  fix((x + 0.8645mm, y + 0mm)) p38
  p39 := point
  fix((x + 0.96123mm, y + 0mm)) p39
  p40 := point
  fix((x + 1.0096mm, y + 0.0332mm)) p40
  p41 := point
  fix((x + 1.0096mm, y + 0.0996mm)) p41
  p42 := point
  fix((x + 1.0096mm, y + 0.12887mm)) p42
  p43 := point
  fix((x + 0.99593mm, y + 0.1533mm)) p43
  p44 := point
  fix((x + 0.9686mm, y + 0.1729mm)) p44
  p45 := point
  fix((x + 0.9578mm, y + 0.1807mm)) p45
  p46 := point
  fix((x + 0.91873mm, y + 0.19203mm)) p46
  p47 := point
  fix((x + 0.8514mm, y + 0.2069mm)) p47
  p48 := point
  fix((x + 0.81713mm, y + 0.2145mm)) p48
  p49 := point
  fix((x + 0.79123mm, y + 0.23343mm)) p49
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := line(p3, p4)
  e0_2 := line(p4, p5)
  e0_3 := spline(p5, p6, p7, p8) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := spline(p8, p9, p10, p11) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_5 := spline(p11, p12, p13, p14) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_6 := spline(p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_7 := line(p17, p18)
  e0_8 := line(p18, p19)
  e0_9 := spline(p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_10 := spline(p22, p23, p24, p25) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_11 := spline(p25, p26, p27, p28) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_12 := spline(p28, p29, p30, p31) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_13 := line(p31, p32)
  e0_14 := spline(p32, p33, p34, p35) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_15 := spline(p35, p36, p37, p38) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_16 := spline(p38, p39, p40, p41) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_17 := spline(p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_18 := spline(p44, p45, p46, p47) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_19 := spline(p47, p48, p49, p0) knots [0, 0, 0, 0, 1, 1, 1, 1]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19)
}
component S3(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2758mm, y + 1.16mm)) p0
  p1 := point
  fix((x + 0.31953mm, y + 1.1984mm)) p1
  p2 := point
  fix((x + 0.39317mm, y + 1.2176mm)) p2
  p3 := point
  fix((x + 0.4967mm, y + 1.2176mm)) p3
  p4 := point
  fix((x + 0.8059mm, y + 1.2176mm)) p4
  p5 := point
  fix((x + 0.8059mm, y + 0.1113mm)) p5
  p6 := point
  fix((x + 0.8059mm, y + 0.0879mm)) p6
  p7 := point
  fix((x + 0.81077mm, y + 0.06837mm)) p7
  p8 := point
  fix((x + 0.8205mm, y + 0.0527mm)) p8
  p9 := point
  fix((x + 0.84103mm, y + 0.01757mm)) p9
  p10 := point
  fix((x + 0.87083mm, y + 0mm)) p10
  p11 := point
  fix((x + 0.94897mm, y + 0mm)) p11
  p12 := point
  fix((x + 0.97877mm, y + 0.01757mm)) p12
  p13 := point
  fix((x + 0.9993mm, y + 0.0527mm)) p13
  p14 := point
  fix((x + 1.00903mm, y + 0.06837mm)) p14
  p15 := point
  fix((x + 1.0139mm, y + 0.0879mm)) p15
  p16 := point
  fix((x + 1.0139mm, y + 0.1113mm)) p16
  p17 := point
  fix((x + 1.0139mm, y + 1.2762mm)) p17
  p18 := point
  fix((x + 1.0139mm, y + 1.32993mm)) p18
  p19 := point
  fix((x + 1.0047mm, y + 1.36663mm)) p19
  p20 := point
  fix((x + 0.9863mm, y + 1.3863mm)) p20
  p21 := point
  fix((x + 0.9627mm, y + 1.41157mm)) p21
  p22 := point
  fix((x + 0.91133mm, y + 1.4243mm)) p22
  p23 := point
  fix((x + 0.8322mm, y + 1.4245mm)) p23
  p24 := point
  fix((x + 0.4484mm, y + 1.4243mm)) p24
  p25 := point
  fix((x + 0.27647mm, y + 1.42423mm)) p25
  p26 := point
  fix((x + 0.1543mm, y + 1.37637mm)) p26
  p27 := point
  fix((x + 0.0819mm, y + 1.2807mm)) p27
  p28 := point
  fix((x + 0.02923mm, y + 1.21123mm)) p28
  p29 := point
  fix((x + 0.00267mm, y + 1.08713mm)) p29
  p30 := point
  fix((x + 0.0022mm, y + 0.9084mm)) p30
  p31 := point
  fix((x + 0.0001mm, y + 0.1113mm)) p31
  p32 := point
  fix((x + 0.00003mm, y + 0.0879mm)) p32
  p33 := point
  fix((x + 0.0049mm, y + 0.06837mm)) p33
  p34 := point
  fix((x + 0.0147mm, y + 0.0527mm)) p34
  p35 := point
  fix((x + 0.03517mm, y + 0.01757mm)) p35
  p36 := point
  fix((x + 0.06495mm, y + 0mm)) p36
  p37 := point
  fix((x + 0.14315mm, y + 0mm)) p37
  p38 := point
  fix((x + 0.17293mm, y + 0.01757mm)) p38
  p39 := point
  fix((x + 0.1934mm, y + 0.0527mm)) p39
  p40 := point
  fix((x + 0.2032mm, y + 0.06837mm)) p40
  p41 := point
  fix((x + 0.2081mm, y + 0.0879mm)) p41
  p42 := point
  fix((x + 0.2081mm, y + 0.1113mm)) p42
  p43 := point
  fix((x + 0.2092mm, y + 0.8923mm)) p43
  p44 := point
  fix((x + 0.2094mm, y + 1.03197mm)) p44
  p45 := point
  fix((x + 0.2316mm, y + 1.1212mm)) p45
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := line(p3, p4)
  e0_2 := line(p4, p5)
  e0_3 := spline(p5, p6, p7, p8) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := spline(p8, p9, p10, p11, p12, p13) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := spline(p13, p14, p15, p16) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_6 := line(p16, p17)
  e0_7 := spline(p17, p18, p19, p20) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_8 := spline(p20, p21, p22, p23) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_9 := line(p23, p24)
  e0_10 := spline(p24, p25, p26, p27) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_11 := spline(p27, p28, p29, p30) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_12 := line(p30, p31)
  e0_13 := spline(p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_14 := spline(p34, p35, p36, p37, p38, p39) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_15 := spline(p39, p40, p41, p42) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_16 := line(p42, p43)
  e0_17 := spline(p43, p44, p45, p0) knots [0, 0, 0, 0, 1, 1, 1, 1]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17)
}
component S4(x: Length, y: Length) {
  p0 := point
  fix((x + 0.8205mm, y + 1.9502mm)) p0
  p1 := point
  fix((x + 0.81077mm, y + 1.93453mm)) p1
  p2 := point
  fix((x + 0.8059mm, y + 1.915mm)) p2
  p3 := point
  fix((x + 0.8059mm, y + 1.8916mm)) p3
  p4 := point
  fix((x + 0.8059mm, y + 1.4256mm)) p4
  p5 := point
  fix((x + 0.4469mm, y + 1.4246mm)) p5
  p6 := point
  fix((x + 0.35117mm, y + 1.42433mm)) p6
  p7 := point
  fix((x + 0.278mm, y + 1.41227mm)) p7
  p8 := point
  fix((x + 0.2274mm, y + 1.3884mm)) p8
  p9 := point
  fix((x + 0.12853mm, y + 1.34193mm)) p9
  p10 := point
  fix((x + 0.06353mm, y + 1.2708mm)) p10
  p11 := point
  fix((x + 0.0324mm, y + 1.175mm)) p11
  p12 := point
  fix((x + 0.0118mm, y + 1.11153mm)) p12
  p13 := point
  fix((x + 0.0014mm, y + 1.02267mm)) p13
  p14 := point
  fix((x + 0.0012mm, y + 0.9084mm)) p14
  p15 := point
  fix((x + 0.0001mm, y + 0.1113mm)) p15
  p16 := point
  fix((x + 0.00003mm, y + 0.0879mm)) p16
  p17 := point
  fix((x + 0.0049mm, y + 0.06837mm)) p17
  p18 := point
  fix((x + 0.0147mm, y + 0.0527mm)) p18
  p19 := point
  fix((x + 0.03517mm, y + 0.01757mm)) p19
  p20 := point
  fix((x + 0.06495mm, y + 0mm)) p20
  p21 := point
  fix((x + 0.14315mm, y + 0mm)) p21
  p22 := point
  fix((x + 0.17293mm, y + 0.01757mm)) p22
  p23 := point
  fix((x + 0.1934mm, y + 0.0527mm)) p23
  p24 := point
  fix((x + 0.2032mm, y + 0.06837mm)) p24
  p25 := point
  fix((x + 0.2081mm, y + 0.0879mm)) p25
  p26 := point
  fix((x + 0.2081mm, y + 0.1113mm)) p26
  p27 := point
  fix((x + 0.2081mm, y + 0.8923mm)) p27
  p28 := point
  fix((x + 0.2081mm, y + 0.96557mm)) p28
  p29 := point
  fix((x + 0.212mm, y + 1.02075mm)) p29
  p30 := point
  fix((x + 0.2276mm, y + 1.09495mm)) p30
  p31 := point
  fix((x + 0.2413mm, y + 1.12473mm)) p31
  p32 := point
  fix((x + 0.2609mm, y + 1.1472mm)) p32
  p33 := point
  fix((x + 0.3009mm, y + 1.19313mm)) p33
  p34 := point
  fix((x + 0.3795mm, y + 1.21627mm)) p34
  p35 := point
  fix((x + 0.4967mm, y + 1.2166mm)) p35
  p36 := point
  fix((x + 0.8059mm, y + 1.2176mm)) p36
  p37 := point
  fix((x + 0.8059mm, y + 0.1113mm)) p37
  p38 := point
  fix((x + 0.8059mm, y + 0.0879mm)) p38
  p39 := point
  fix((x + 0.81077mm, y + 0.06837mm)) p39
  p40 := point
  fix((x + 0.8205mm, y + 0.0527mm)) p40
  p41 := point
  fix((x + 0.84103mm, y + 0.01757mm)) p41
  p42 := point
  fix((x + 0.87083mm, y + 0mm)) p42
  p43 := point
  fix((x + 0.94897mm, y + 0mm)) p43
  p44 := point
  fix((x + 0.97877mm, y + 0.01757mm)) p44
  p45 := point
  fix((x + 0.9993mm, y + 0.0527mm)) p45
  p46 := point
  fix((x + 1.00903mm, y + 0.06837mm)) p46
  p47 := point
  fix((x + 1.0139mm, y + 0.085mm)) p47
  p48 := point
  fix((x + 1.0139mm, y + 0.1026mm)) p48
  p49 := point
  fix((x + 1.0139mm, y + 1.8916mm)) p49
  p50 := point
  fix((x + 1.0139mm, y + 1.915mm)) p50
  p51 := point
  fix((x + 1.00903mm, y + 1.93453mm)) p51
  p52 := point
  fix((x + 0.9993mm, y + 1.9502mm)) p52
  p53 := point
  fix((x + 0.97877mm, y + 1.98533mm)) p53
  p54 := point
  fix((x + 0.94897mm, y + 2.0029mm)) p54
  p55 := point
  fix((x + 0.87083mm, y + 2.0029mm)) p55
  p56 := point
  fix((x + 0.84103mm, y + 1.98533mm)) p56
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := line(p3, p4)
  e0_2 := line(p4, p5)
  e0_3 := spline(p5, p6, p7, p8) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := spline(p8, p9, p10, p11) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_5 := spline(p11, p12, p13, p14) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_6 := line(p14, p15)
  e0_7 := spline(p15, p16, p17, p18) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_8 := spline(p18, p19, p20, p21, p22, p23) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_9 := spline(p23, p24, p25, p26) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_10 := line(p26, p27)
  e0_11 := spline(p27, p28, p29, p30, p31, p32) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := spline(p32, p33, p34, p35) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_13 := line(p35, p36)
  e0_14 := line(p36, p37)
  e0_15 := spline(p37, p38, p39, p40) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_16 := spline(p40, p41, p42, p43, p44, p45) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_17 := spline(p45, p46, p47, p48) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_18 := line(p48, p49)
  e0_19 := spline(p49, p50, p51, p52) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_20 := spline(p52, p53, p54, p55, p56, p0) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19, e0_20)
}
component S5(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2462mm, y + 1.0989mm)) p0
  p1 := point
  fix((x + 0.2218mm, y + 1.1311mm)) p1
  p2 := point
  fix((x + 0.2014mm, y + 1.16mm)) p2
  p3 := point
  fix((x + 0.185mm, y + 1.1856mm)) p3
  p4 := point
  fix((x + 0.12613mm, y + 1.27727mm)) p4
  p5 := point
  fix((x + 0.0967mm, y + 1.37927mm)) p5
  p6 := point
  fix((x + 0.0967mm, y + 1.4916mm)) p6
  p7 := point
  fix((x + 0.0967mm, y + 1.5746mm)) p7
  p8 := point
  fix((x + 0.1148mm, y + 1.65273mm)) p8
  p9 := point
  fix((x + 0.151mm, y + 1.726mm)) p9
  p10 := point
  fix((x + 0.19787mm, y + 1.82073mm)) p10
  p11 := point
  fix((x + 0.2634mm, y + 1.8914mm)) p11
  p12 := point
  fix((x + 0.3476mm, y + 1.938mm)) p12
  p13 := point
  fix((x + 0.39233mm, y + 1.96273mm)) p13
  p14 := point
  fix((x + 0.4396mm, y + 1.9795mm)) p14
  p15 := point
  fix((x + 0.5392mm, y + 1.9971mm)) p15
  p16 := point
  fix((x + 0.61003mm, y + 2.0015mm)) p16
  p17 := point
  fix((x + 0.7019mm, y + 2.0015mm)) p17
  p18 := point
  fix((x + 1.0828mm, y + 2.0015mm)) p18
  p19 := point
  fix((x + 1.12287mm, y + 2.00243mm)) p19
  p20 := point
  fix((x + 1.15413mm, y + 1.99363mm)) p20
  p21 := point
  fix((x + 1.1766mm, y + 1.9751mm)) p21
  p22 := point
  fix((x + 1.201mm, y + 1.9507mm)) p22
  p23 := point
  fix((x + 1.21223mm, y + 1.917mm)) p23
  p24 := point
  fix((x + 1.2103mm, y + 1.874mm)) p24
  p25 := point
  fix((x + 1.2103mm, y + 0.1289mm)) p25
  p26 := point
  fix((x + 1.2113mm, y + 0.09183mm)) p26
  p27 := point
  fix((x + 1.203mm, y + 0.06107mm)) p27
  p28 := point
  fix((x + 1.1854mm, y + 0.0366mm)) p28
  p29 := point
  fix((x + 1.16193mm, y + 0.0122mm)) p29
  p30 := point
  fix((x + 1.12773mm, y + 0.0005mm)) p30
  p31 := point
  fix((x + 1.0828mm, y + 0.0015mm)) p31
  p32 := point
  fix((x + 0.7165mm, y + 0.0015mm)) p32
  p33 := point
  fix((x + 0.46643mm, y + 0.0015mm)) p33
  p34 := point
  fix((x + 0.28237mm, y + 0.06307mm)) p34
  p35 := point
  fix((x + 0.1643mm, y + 0.1862mm)) p35
  p36 := point
  fix((x + 0.05477mm, y + 0.3004mm)) p36
  p37 := point
  fix((x + 0mm, y + 0.43663mm)) p37
  p38 := point
  fix((x + 0mm, y + 0.5949mm)) p38
  p39 := point
  fix((x + 0mm, y + 0.78243mm)) p39
  p40 := point
  fix((x + 0.08207mm, y + 0.95043mm)) p40
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := spline(p3, p4, p5, p6) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_2 := spline(p6, p7, p8, p9) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_3 := spline(p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := spline(p12, p13, p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_5 := line(p17, p18)
  e0_6 := spline(p18, p19, p20, p21) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_7 := spline(p21, p22, p23, p24) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_8 := line(p24, p25)
  e0_9 := spline(p25, p26, p27, p28) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_10 := spline(p28, p29, p30, p31) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_11 := line(p31, p32)
  e0_12 := spline(p32, p33, p34, p35) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_13 := spline(p35, p36, p37, p38) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_14 := spline(p38, p39, p40, p0) knots [0, 0, 0, 0, 1, 1, 1, 1]
  p41 := point
  fix((x + 0.3048mm, y + 1.4857mm)) p41
  p42 := point
  fix((x + 0.3048mm, y + 1.38997mm)) p42
  p43 := point
  fix((x + 0.34583mm, y + 1.29327mm)) p43
  p44 := point
  fix((x + 0.4279mm, y + 1.1956mm)) p44
  p45 := point
  fix((x + 1.0022mm, y + 1.1956mm)) p45
  p46 := point
  fix((x + 1.0022mm, y + 1.7934mm)) p46
  p47 := point
  fix((x + 0.6784mm, y + 1.7934mm)) p47
  p48 := point
  fix((x + 0.57587mm, y + 1.7934mm)) p48
  p49 := point
  fix((x + 0.49567mm, y + 1.7745mm)) p49
  p50 := point
  fix((x + 0.4378mm, y + 1.7367mm)) p50
  p51 := point
  fix((x + 0.397mm, y + 1.71003mm)) p51
  p52 := point
  fix((x + 0.36463mm, y + 1.67423mm)) p52
  p53 := point
  fix((x + 0.31677mm, y + 1.58437mm)) p53
  p54 := point
  fix((x + 0.3048mm, y + 1.5365mm)) p54
  e1_0 := spline(p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_1 := line(p44, p45)
  e1_2 := line(p45, p46)
  e1_3 := line(p46, p47)
  e1_4 := spline(p47, p48, p49, p50) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_5 := spline(p50, p51, p52, p53, p54, p41) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  p55 := point
  fix((x + 0.3937mm, y + 0.2732mm)) p55
  p56 := point
  fix((x + 0.46337mm, y + 0.23073mm)) p56
  p57 := point
  fix((x + 0.5529mm, y + 0.2095mm)) p57
  p58 := point
  fix((x + 0.6623mm, y + 0.2095mm)) p58
  p59 := point
  fix((x + 1.0022mm, y + 0.2095mm)) p59
  p60 := point
  fix((x + 1.0022mm, y + 0.9875mm)) p60
  p61 := point
  fix((x + 0.4308mm, y + 0.9875mm)) p61
  p62 := point
  fix((x + 0.3888mm, y + 0.9543mm)) p62
  p63 := point
  fix((x + 0.35467mm, y + 0.92203mm)) p63
  p64 := point
  fix((x + 0.3284mm, y + 0.8907mm)) p64
  p65 := point
  fix((x + 0.2482mm, y + 0.79503mm)) p65
  p66 := point
  fix((x + 0.2081mm, y + 0.69837mm)) p66
  p67 := point
  fix((x + 0.2081mm, y + 0.6007mm)) p67
  p68 := point
  fix((x + 0.2081mm, y + 0.5353mm)) p68
  p69 := point
  fix((x + 0.2275mm, y + 0.47027mm)) p69
  p70 := point
  fix((x + 0.2663mm, y + 0.4056mm)) p70
  p71 := point
  fix((x + 0.30077mm, y + 0.34813mm)) p71
  p72 := point
  fix((x + 0.34323mm, y + 0.304mm)) p72
  e2_0 := spline(p55, p56, p57, p58) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e2_1 := line(p58, p59)
  e2_2 := line(p59, p60)
  e2_3 := line(p60, p61)
  e2_4 := spline(p61, p62, p63, p64) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e2_5 := spline(p64, p65, p66, p67) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e2_6 := spline(p67, p68, p69, p70) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e2_7 := spline(p70, p71, p72, p55) knots [0, 0, 0, 0, 1, 1, 1, 1]
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4, e1_5)
  hole2 := face(e2_0, e2_1, e2_2, e2_3, e2_4, e2_5, e2_6, e2_7)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, holes: hole1, hole2)
}
component S6(x: Length, y: Length) {
  p0 := point
  fix((x + 0.2066mm, y + 1.0989mm)) p0
  p1 := point
  fix((x + 0.07373mm, y + 1.20143mm)) p1
  p2 := point
  fix((x + 0.0073mm, y + 1.33377mm)) p2
  p3 := point
  fix((x + 0.0073mm, y + 1.4959mm)) p3
  p4 := point
  fix((x + 0.0073mm, y + 1.5799mm)) p4
  p5 := point
  fix((x + 0.0271mm, y + 1.65963mm)) p5
  p6 := point
  fix((x + 0.0667mm, y + 1.7351mm)) p6
  p7 := point
  fix((x + 0.10917mm, y + 1.81597mm)) p7
  p8 := point
  fix((x + 0.1656mm, y + 1.87783mm)) p8
  p9 := point
  fix((x + 0.236mm, y + 1.9207mm)) p9
  p10 := point
  fix((x + 0.32287mm, y + 1.97357mm)) p10
  p11 := point
  fix((x + 0.44737mm, y + 2mm)) p11
  p12 := point
  fix((x + 0.6095mm, y + 2mm)) p12
  p13 := point
  fix((x + 0.9172mm, y + 2mm)) p13
  p14 := point
  fix((x + 0.94067mm, y + 2mm)) p14
  p15 := point
  fix((x + 0.9602mm, y + 1.9951mm)) p15
  p16 := point
  fix((x + 0.9758mm, y + 1.9853mm)) p16
  p17 := point
  fix((x + 1.011mm, y + 1.96477mm)) p17
  p18 := point
  fix((x + 1.0286mm, y + 1.93497mm)) p18
  p19 := point
  fix((x + 1.0286mm, y + 1.85683mm)) p19
  p20 := point
  fix((x + 1.011mm, y + 1.82707mm)) p20
  p21 := point
  fix((x + 0.9758mm, y + 1.8066mm)) p21
  p22 := point
  fix((x + 0.96113mm, y + 1.7968mm)) p22
  p23 := point
  fix((x + 0.9416mm, y + 1.7919mm)) p23
  p24 := point
  fix((x + 0.9172mm, y + 1.7919mm)) p24
  p25 := point
  fix((x + 0.5978mm, y + 1.7919mm)) p25
  p26 := point
  fix((x + 0.506mm, y + 1.7919mm)) p26
  p27 := point
  fix((x + 0.42687mm, y + 1.7778mm)) p27
  p28 := point
  fix((x + 0.3604mm, y + 1.7496mm)) p28
  p29 := point
  fix((x + 0.31647mm, y + 1.73093mm)) p29
  p30 := point
  fix((x + 0.28132mm, y + 1.69913mm)) p30
  p31 := point
  fix((x + 0.22858mm, y + 1.60927mm)) p31
  p32 := point
  fix((x + 0.2154mm, y + 1.55847mm)) p32
  p33 := point
  fix((x + 0.2154mm, y + 1.5018mm)) p33
  p34 := point
  fix((x + 0.2154mm, y + 1.38947mm)) p34
  p35 := point
  fix((x + 0.2632mm, y + 1.30487mm)) p35
  p36 := point
  fix((x + 0.3588mm, y + 1.248mm)) p36
  p37 := point
  fix((x + 0.41753mm, y + 1.21307mm)) p37
  p38 := point
  fix((x + 0.4884mm, y + 1.1956mm)) p38
  p39 := point
  fix((x + 0.5714mm, y + 1.1956mm)) p39
  p40 := point
  fix((x + 0.7033mm, y + 1.1956mm)) p40
  p41 := point
  fix((x + 0.7267mm, y + 1.1956mm)) p41
  p42 := point
  fix((x + 0.74623mm, y + 1.1907mm)) p42
  p43 := point
  fix((x + 0.7619mm, y + 1.1809mm)) p43
  p44 := point
  fix((x + 0.79703mm, y + 1.16037mm)) p44
  p45 := point
  fix((x + 0.8146mm, y + 1.13057mm)) p45
  p46 := point
  fix((x + 0.8146mm, y + 1.05243mm)) p46
  p47 := point
  fix((x + 0.79703mm, y + 1.02267mm)) p47
  p48 := point
  fix((x + 0.7619mm, y + 1.0022mm)) p48
  p49 := point
  fix((x + 0.74723mm, y + 0.9924mm)) p49
  p50 := point
  fix((x + 0.7277mm, y + 0.9875mm)) p50
  p51 := point
  fix((x + 0.7033mm, y + 0.9875mm)) p51
  p52 := point
  fix((x + 0.5699mm, y + 0.9875mm)) p52
  p53 := point
  fix((x + 0.32863mm, y + 0.9875mm)) p53
  p54 := point
  fix((x + 0.208mm, y + 0.85953mm)) p54
  p55 := point
  fix((x + 0.208mm, y + 0.6036mm)) p55
  p56 := point
  fix((x + 0.208mm, y + 0.5196mm)) p56
  p57 := point
  fix((x + 0.22383mm, y + 0.44203mm)) p57
  p58 := point
  fix((x + 0.2555mm, y + 0.3709mm)) p58
  p59 := point
  fix((x + 0.27957mm, y + 0.31703mm)) p59
  p60 := point
  fix((x + 0.31453mm, y + 0.2769mm)) p60
  p61 := point
  fix((x + 0.3604mm, y + 0.2505mm)) p61
  p62 := point
  fix((x + 0.4122mm, y + 0.22217mm)) p62
  p63 := point
  fix((x + 0.4928mm, y + 0.208mm)) p63
  p64 := point
  fix((x + 0.6022mm, y + 0.208mm)) p64
  p65 := point
  fix((x + 0.9172mm, y + 0.208mm)) p65
  p66 := point
  fix((x + 0.94067mm, y + 0.208mm)) p66
  p67 := point
  fix((x + 0.9602mm, y + 0.20313mm)) p67
  p68 := point
  fix((x + 0.9758mm, y + 0.1934mm)) p68
  p69 := point
  fix((x + 1.011mm, y + 0.17287mm)) p69
  p70 := point
  fix((x + 1.0286mm, y + 0.14307mm)) p70
  p71 := point
  fix((x + 1.0286mm, y + 0.06493mm)) p71
  p72 := point
  fix((x + 1.011mm, y + 0.03513mm)) p72
  p73 := point
  fix((x + 0.9758mm, y + 0.0146mm)) p73
  p74 := point
  fix((x + 0.9602mm, y + 0.00487mm)) p74
  p75 := point
  fix((x + 0.94067mm, y + 0mm)) p75
  p76 := point
  fix((x + 0.9172mm, y + 0mm)) p76
  p77 := point
  fix((x + 0.5494mm, y + 0mm)) p77
  p78 := point
  fix((x + 0.3824mm, y + 0mm)) p78
  p79 := point
  fix((x + 0.25487mm, y + 0.04487mm)) p79
  p80 := point
  fix((x + 0.1668mm, y + 0.1346mm)) p80
  p81 := point
  fix((x + 0.0556mm, y + 0.248mm)) p81
  p82 := point
  fix((x + 0mm, y + 0.41167mm)) p82
  p83 := point
  fix((x + 0mm, y + 0.6256mm)) p83
  p84 := point
  fix((x + 0mm, y + 0.84733mm)) p84
  p85 := point
  fix((x + 0.06887mm, y + 1.0051mm)) p85
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := spline(p3, p4, p5, p6) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_2 := spline(p6, p7, p8, p9) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_3 := spline(p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := line(p12, p13)
  e0_5 := spline(p13, p14, p15, p16) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_6 := spline(p16, p17, p18, p19, p20, p21) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_7 := spline(p21, p22, p23, p24) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_8 := line(p24, p25)
  e0_9 := spline(p25, p26, p27, p28) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_10 := spline(p28, p29, p30, p31, p32, p33) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_11 := spline(p33, p34, p35, p36) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_12 := spline(p36, p37, p38, p39) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_13 := line(p39, p40)
  e0_14 := spline(p40, p41, p42, p43) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_15 := spline(p43, p44, p45, p46, p47, p48) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_16 := spline(p48, p49, p50, p51) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_17 := line(p51, p52)
  e0_18 := spline(p52, p53, p54, p55) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_19 := spline(p55, p56, p57, p58) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_20 := spline(p58, p59, p60, p61) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_21 := spline(p61, p62, p63, p64) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_22 := line(p64, p65)
  e0_23 := spline(p65, p66, p67, p68) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_24 := spline(p68, p69, p70, p71, p72, p73) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_25 := spline(p73, p74, p75, p76) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_26 := line(p76, p77)
  e0_27 := spline(p77, p78, p79, p80) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_28 := spline(p80, p81, p82, p83) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_29 := spline(p83, p84, p85, p0) knots [0, 0, 0, 0, 1, 1, 1, 1]
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19, e0_20, e0_21, e0_22, e0_23, e0_24, e0_25, e0_26, e0_27, e0_28, e0_29)
}
component S7(x: Length, y: Length) {
  p0 := point
  fix((x + 0.652mm, y + 0.1289mm)) p0
  p1 := point
  fix((x + 0.65393mm, y + 0.1211mm)) p1
  p2 := point
  fix((x + 0.6549mm, y + 0.1133mm)) p2
  p3 := point
  fix((x + 0.6549mm, y + 0.1055mm)) p3
  p4 := point
  fix((x + 0.6549mm, y + 0.0713mm)) p4
  p5 := point
  fix((x + 0.6422mm, y + 0.04397mm)) p5
  p6 := point
  fix((x + 0.6168mm, y + 0.0235mm)) p6
  p7 := point
  fix((x + 0.59727mm, y + 0.00783mm)) p7
  p8 := point
  fix((x + 0.57577mm, y + 0mm)) p8
  p9 := point
  fix((x + 0.5523mm, y + 0mm)) p9
  p10 := point
  fix((x + 0.4937mm, y + 0mm)) p10
  p11 := point
  fix((x + 0.45897mm, y + 0.03083mm)) p11
  p12 := point
  fix((x + 0.4481mm, y + 0.0925mm)) p12
  p13 := point
  fix((x + 0.3824mm, y + 0.4645mm)) p13
  p14 := point
  fix((x + 0.1904mm, y + 0.4645mm)) p14
  p15 := point
  fix((x + 0.167mm, y + 0.4645mm)) p15
  p16 := point
  fix((x + 0.14747mm, y + 0.46937mm)) p16
  p17 := point
  fix((x + 0.1318mm, y + 0.4791mm)) p17
  p18 := point
  fix((x + 0.09667mm, y + 0.49963mm)) p18
  p19 := point
  fix((x + 0.0791mm, y + 0.52943mm)) p19
  p20 := point
  fix((x + 0.0791mm, y + 0.60757mm)) p20
  p21 := point
  fix((x + 0.09667mm, y + 0.63737mm)) p21
  p22 := point
  fix((x + 0.1318mm, y + 0.6579mm)) p22
  p23 := point
  fix((x + 0.14747mm, y + 0.66763mm)) p23
  p24 := point
  fix((x + 0.167mm, y + 0.6725mm)) p24
  p25 := point
  fix((x + 0.1904mm, y + 0.6725mm)) p25
  p26 := point
  fix((x + 0.3458mm, y + 0.6725mm)) p26
  p27 := point
  fix((x + 0.2974mm, y + 0.9451mm)) p27
  p28 := point
  fix((x + 0.1099mm, y + 0.9451mm)) p28
  p29 := point
  fix((x + 0.08643mm, y + 0.9451mm)) p29
  p30 := point
  fix((x + 0.06687mm, y + 0.94997mm)) p30
  p31 := point
  fix((x + 0.0512mm, y + 0.9597mm)) p31
  p32 := point
  fix((x + 0.01707mm, y + 0.98023mm)) p32
  p33 := point
  fix((x + 0mm, y + 1.01003mm)) p33
  p34 := point
  fix((x + 0mm, y + 1.08817mm)) p34
  p35 := point
  fix((x + 0.0171mm, y + 1.1179mm)) p35
  p36 := point
  fix((x + 0.0513mm, y + 1.1383mm)) p36
  p37 := point
  fix((x + 0.0679mm, y + 1.14817mm)) p37
  p38 := point
  fix((x + 0.08743mm, y + 1.1531mm)) p38
  p39 := point
  fix((x + 0.1099mm, y + 1.1531mm)) p39
  p40 := point
  fix((x + 0.2608mm, y + 1.1531mm)) p40
  p41 := point
  fix((x + 0.2122mm, y + 1.4271mm)) p41
  p42 := point
  fix((x + 0.20647mm, y + 1.45937mm)) p42
  p43 := point
  fix((x + 0.2036mm, y + 1.49013mm)) p43
  p44 := point
  fix((x + 0.2036mm, y + 1.5194mm)) p44
  p45 := point
  fix((x + 0.2036mm, y + 1.5536mm)) p45
  p46 := point
  fix((x + 0.21443mm, y + 1.5794mm)) p46
  p47 := point
  fix((x + 0.2361mm, y + 1.5968mm)) p47
  p48 := point
  fix((x + 0.2545mm, y + 1.6116mm)) p48
  p49 := point
  fix((x + 0.2764mm, y + 1.619mm)) p49
  p50 := point
  fix((x + 0.3018mm, y + 1.619mm)) p50
  p51 := point
  fix((x + 0.3604mm, y + 1.619mm)) p51
  p52 := point
  fix((x + 0.39513mm, y + 1.58827mm)) p52
  p53 := point
  fix((x + 0.406mm, y + 1.5268mm)) p53
  p54 := point
  fix((x + 0.4718mm, y + 1.1531mm)) p54
  p55 := point
  fix((x + 0.7208mm, y + 1.1531mm)) p55
  p56 := point
  fix((x + 0.6723mm, y + 1.4271mm)) p56
  p57 := point
  fix((x + 0.66657mm, y + 1.45937mm)) p57
  p58 := point
  fix((x + 0.6637mm, y + 1.49013mm)) p58
  p59 := point
  fix((x + 0.6637mm, y + 1.5194mm)) p59
  p60 := point
  fix((x + 0.6637mm, y + 1.5536mm)) p60
  p61 := point
  fix((x + 0.6745mm, y + 1.5794mm)) p61
  p62 := point
  fix((x + 0.6961mm, y + 1.5968mm)) p62
  p63 := point
  fix((x + 0.71457mm, y + 1.6116mm)) p63
  p64 := point
  fix((x + 0.7365mm, y + 1.619mm)) p64
  p65 := point
  fix((x + 0.7619mm, y + 1.619mm)) p65
  p66 := point
  fix((x + 0.8205mm, y + 1.619mm)) p66
  p67 := point
  fix((x + 0.8552mm, y + 1.58827mm)) p67
  p68 := point
  fix((x + 0.866mm, y + 1.5268mm)) p68
  p69 := point
  fix((x + 0.9318mm, y + 1.1531mm)) p69
  p70 := point
  fix((x + 1.1296mm, y + 1.1531mm)) p70
  p71 := point
  fix((x + 1.15307mm, y + 1.1531mm)) p71
  p72 := point
  fix((x + 1.1726mm, y + 1.14823mm)) p72
  p73 := point
  fix((x + 1.1882mm, y + 1.1385mm)) p73
  p74 := point
  fix((x + 1.2234mm, y + 1.11797mm)) p74
  p75 := point
  fix((x + 1.241mm, y + 1.08817mm)) p75
  p76 := point
  fix((x + 1.241mm, y + 1.01003mm)) p76
  p77 := point
  fix((x + 1.2234mm, y + 0.98023mm)) p77
  p78 := point
  fix((x + 1.1882mm, y + 0.9597mm)) p78
  p79 := point
  fix((x + 1.1726mm, y + 0.94997mm)) p79
  p80 := point
  fix((x + 1.15307mm, y + 0.9451mm)) p80
  p81 := point
  fix((x + 1.1296mm, y + 0.9451mm)) p81
  p82 := point
  fix((x + 0.9685mm, y + 0.9451mm)) p82
  p83 := point
  fix((x + 1.0168mm, y + 0.6725mm)) p83
  p84 := point
  fix((x + 1.2102mm, y + 0.6725mm)) p84
  p85 := point
  fix((x + 1.23367mm, y + 0.6725mm)) p85
  p86 := point
  fix((x + 1.2532mm, y + 0.66763mm)) p86
  p87 := point
  fix((x + 1.2688mm, y + 0.6579mm)) p87
  p88 := point
  fix((x + 1.304mm, y + 0.63737mm)) p88
  p89 := point
  fix((x + 1.3216mm, y + 0.60757mm)) p89
  p90 := point
  fix((x + 1.3216mm, y + 0.52943mm)) p90
  p91 := point
  fix((x + 1.304mm, y + 0.49963mm)) p91
  p92 := point
  fix((x + 1.2688mm, y + 0.4791mm)) p92
  p93 := point
  fix((x + 1.2532mm, y + 0.46937mm)) p93
  p94 := point
  fix((x + 1.23367mm, y + 0.4645mm)) p94
  p95 := point
  fix((x + 1.2102mm, y + 0.4645mm)) p95
  p96 := point
  fix((x + 1.0534mm, y + 0.4645mm)) p96
  p97 := point
  fix((x + 1.1121mm, y + 0.1289mm)) p97
  p98 := point
  fix((x + 1.11403mm, y + 0.1211mm)) p98
  p99 := point
  fix((x + 1.115mm, y + 0.1133mm)) p99
  p100 := point
  fix((x + 1.115mm, y + 0.1055mm)) p100
  p101 := point
  fix((x + 1.115mm, y + 0.0723mm)) p101
  p102 := point
  fix((x + 1.1023mm, y + 0.04493mm)) p102
  p103 := point
  fix((x + 1.0769mm, y + 0.0234mm)) p103
  p104 := point
  fix((x + 1.05737mm, y + 0.0078mm)) p104
  p105 := point
  fix((x + 1.03587mm, y + 0mm)) p105
  p106 := point
  fix((x + 1.0124mm, y + 0mm)) p106
  p107 := point
  fix((x + 0.9538mm, y + 0mm)) p107
  p108 := point
  fix((x + 0.91907mm, y + 0.03083mm)) p108
  p109 := point
  fix((x + 0.9082mm, y + 0.0925mm)) p109
  p110 := point
  fix((x + 0.8425mm, y + 0.4645mm)) p110
  p111 := point
  fix((x + 0.5934mm, y + 0.4645mm)) p111
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := spline(p3, p4, p5, p6) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_2 := spline(p6, p7, p8, p9) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_3 := spline(p9, p10, p11, p12) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := line(p12, p13)
  e0_5 := line(p13, p14)
  e0_6 := spline(p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_7 := spline(p17, p18, p19, p20, p21, p22) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_8 := spline(p22, p23, p24, p25) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_9 := line(p25, p26)
  e0_10 := line(p26, p27)
  e0_11 := line(p27, p28)
  e0_12 := spline(p28, p29, p30, p31) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_13 := spline(p31, p32, p33, p34, p35, p36) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_14 := spline(p36, p37, p38, p39) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_15 := line(p39, p40)
  e0_16 := line(p40, p41)
  e0_17 := spline(p41, p42, p43, p44) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_18 := spline(p44, p45, p46, p47) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_19 := spline(p47, p48, p49, p50) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_20 := spline(p50, p51, p52, p53) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_21 := line(p53, p54)
  e0_22 := line(p54, p55)
  e0_23 := line(p55, p56)
  e0_24 := spline(p56, p57, p58, p59) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_25 := spline(p59, p60, p61, p62) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_26 := spline(p62, p63, p64, p65) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_27 := spline(p65, p66, p67, p68) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_28 := line(p68, p69)
  e0_29 := line(p69, p70)
  e0_30 := spline(p70, p71, p72, p73) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_31 := spline(p73, p74, p75, p76, p77, p78) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_32 := spline(p78, p79, p80, p81) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_33 := line(p81, p82)
  e0_34 := line(p82, p83)
  e0_35 := line(p83, p84)
  e0_36 := spline(p84, p85, p86, p87) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_37 := spline(p87, p88, p89, p90, p91, p92) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_38 := spline(p92, p93, p94, p95) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_39 := line(p95, p96)
  e0_40 := line(p96, p97)
  e0_41 := spline(p97, p98, p99, p100) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_42 := spline(p100, p101, p102, p103) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_43 := spline(p103, p104, p105, p106) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_44 := spline(p106, p107, p108, p109) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_45 := line(p109, p110)
  e0_46 := line(p110, p111)
  e0_47 := line(p111, p0)
  p112 := point
  fix((x + 0.5567mm, y + 0.6725mm)) p112
  p113 := point
  fix((x + 0.8058mm, y + 0.6725mm)) p113
  p114 := point
  fix((x + 0.7575mm, y + 0.9451mm)) p114
  p115 := point
  fix((x + 0.5084mm, y + 0.9451mm)) p115
  e1_0 := line(p112, p113)
  e1_1 := line(p113, p114)
  e1_2 := line(p114, p115)
  e1_3 := line(p115, p112)
  hole1 := face(e1_0, e1_1, e1_2, e1_3)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, e0_14, e0_15, e0_16, e0_17, e0_18, e0_19, e0_20, e0_21, e0_22, e0_23, e0_24, e0_25, e0_26, e0_27, e0_28, e0_29, e0_30, e0_31, e0_32, e0_33, e0_34, e0_35, e0_36, e0_37, e0_38, e0_39, e0_40, e0_41, e0_42, e0_43, e0_44, e0_45, e0_46, e0_47, holes: hole1)
}
component S8(x: Length, y: Length) {
  p0 := point
  fix((x + 1.0886mm, y + 2.0015mm)) p0
  p1 := point
  fix((x + 1.12867mm, y + 2.00243mm)) p1
  p2 := point
  fix((x + 1.15993mm, y + 1.99363mm)) p2
  p3 := point
  fix((x + 1.1824mm, y + 1.9751mm)) p3
  p4 := point
  fix((x + 1.2068mm, y + 1.9507mm)) p4
  p5 := point
  fix((x + 1.21803mm, y + 1.917mm)) p5
  p6 := point
  fix((x + 1.2161mm, y + 1.874mm)) p6
  p7 := point
  fix((x + 1.2161mm, y + 0.1289mm)) p7
  p8 := point
  fix((x + 1.21703mm, y + 0.09183mm)) p8
  p9 := point
  fix((x + 1.20873mm, y + 0.06107mm)) p9
  p10 := point
  fix((x + 1.1912mm, y + 0.0366mm)) p10
  p11 := point
  fix((x + 1.16773mm, y + 0.0122mm)) p11
  p12 := point
  fix((x + 1.13353mm, y + 0.0005mm)) p12
  p13 := point
  fix((x + 1.0886mm, y + 0.0015mm)) p13
  p14 := point
  fix((x + 0.5626mm, y + 0.0015mm)) p14
  p15 := point
  fix((x + 0.4688mm, y + 0.0015mm)) p15
  p16 := point
  fix((x + 0.3975mm, y + 0.00733mm)) p16
  p17 := point
  fix((x + 0.3487mm, y + 0.019mm)) p17
  p18 := point
  fix((x + 0.2549mm, y + 0.03953mm)) p18
  p19 := point
  fix((x + 0.1778mm, y + 0.08113mm)) p19
  p20 := point
  fix((x + 0.1174mm, y + 0.1438mm)) p20
  p21 := point
  fix((x + 0.07427mm, y + 0.1886mm)) p21
  p22 := point
  fix((x + 0.04392mm, y + 0.24005mm)) p22
  p23 := point
  fix((x + 0.00878mm, y + 0.35625mm)) p23
  p24 := point
  fix((x + 0mm, y + 0.43367mm)) p24
  p25 := point
  fix((x + 0mm, y + 0.5304mm)) p25
  p26 := point
  fix((x + 0mm, y + 1.4725mm)) p26
  p27 := point
  fix((x + 0mm, y + 1.57117mm)) p27
  p28 := point
  fix((x + 0.00927mm, y + 1.6503mm)) p28
  p29 := point
  fix((x + 0.0278mm, y + 1.7099mm)) p29
  p30 := point
  fix((x + 0.04247mm, y + 1.76163mm)) p30
  p31 := point
  fix((x + 0.0708mm, y + 1.80997mm)) p31
  p32 := point
  fix((x + 0.1548mm, y + 1.89983mm)) p32
  p33 := point
  fix((x + 0.20317mm, y + 1.93347mm)) p33
  p34 := point
  fix((x + 0.2579mm, y + 1.9558mm)) p34
  p35 := point
  fix((x + 0.33017mm, y + 1.98527mm)) p35
  p36 := point
  fix((x + 0.43173mm, y + 2.00013mm)) p36
  p37 := point
  fix((x + 0.5626mm, y + 2.0004mm)) p37
  e0_0 := spline(p0, p1, p2, p3) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_1 := spline(p3, p4, p5, p6) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_2 := line(p6, p7)
  e0_3 := spline(p7, p8, p9, p10) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_4 := spline(p10, p11, p12, p13) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_5 := line(p13, p14)
  e0_6 := spline(p14, p15, p16, p17) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_7 := spline(p17, p18, p19, p20) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_8 := spline(p20, p21, p22, p23, p24, p25) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_9 := line(p25, p26)
  e0_10 := spline(p26, p27, p28, p29) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_11 := spline(p29, p30, p31, p32, p33, p34) knots [0, 0, 0, 0, 1, 1, 2, 2, 2, 2]
  e0_12 := spline(p34, p35, p36, p37) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e0_13 := line(p37, p0)
  p38 := point
  fix((x + 1.008mm, y + 0.2095mm)) p38
  p39 := point
  fix((x + 1.008mm, y + 1.7934mm)) p39
  p40 := point
  fix((x + 0.5216mm, y + 1.7934mm)) p40
  p41 := point
  fix((x + 0.42193mm, y + 1.7934mm)) p41
  p42 := point
  fix((x + 0.3469mm, y + 1.77023mm)) p42
  p43 := point
  fix((x + 0.2965mm, y + 1.7239mm)) p43
  p44 := point
  fix((x + 0.2385mm, y + 1.67057mm)) p44
  p45 := point
  fix((x + 0.20947mm, y + 1.57603mm)) p45
  p46 := point
  fix((x + 0.2094mm, y + 1.4403mm)) p46
  p47 := point
  fix((x + 0.2092mm, y + 0.5626mm)) p47
  p48 := point
  fix((x + 0.2094mm, y + 0.4376mm)) p48
  p49 := point
  fix((x + 0.23293mm, y + 0.34823mm)) p49
  p50 := point
  fix((x + 0.2798mm, y + 0.2945mm)) p50
  p51 := point
  fix((x + 0.33253mm, y + 0.23783mm)) p51
  p52 := point
  fix((x + 0.41313mm, y + 0.2095mm)) p52
  p53 := point
  fix((x + 0.5216mm, y + 0.2095mm)) p53
  e1_0 := line(p38, p39)
  e1_1 := line(p39, p40)
  e1_2 := spline(p40, p41, p42, p43) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_3 := spline(p43, p44, p45, p46) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_4 := line(p46, p47)
  e1_5 := spline(p47, p48, p49, p50) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_6 := spline(p50, p51, p52, p53) knots [0, 0, 0, 0, 1, 1, 1, 1]
  e1_7 := line(p53, p38)
  hole1 := face(e1_0, e1_1, e1_2, e1_3, e1_4, e1_5, e1_6, e1_7)
  outline := face(e0_0, e0_1, e0_2, e0_3, e0_4, e0_5, e0_6, e0_7, e0_8, e0_9, e0_10, e0_11, e0_12, e0_13, holes: hole1)
}

// what is engraved in the keel, seen from above
component Keel(from: Length, to: Length) {
  g0 := K0(x: -13.0417mm, y: -3.1411mm)
  g1 := K1(x: 2.9531mm, y: -1.7518mm)
  g2 := K2(x: 7.9379mm, y: -1.5516mm)
  g3 := K3(x: -24.1191mm, y: -3.1506mm)
  g4 := K4(x: -0.6916mm, y: -1.6762mm)
  g5 := K5(x: -8.1151mm, y: -3mm)
  g6 := K6(x: -18.8737mm, y: -3.0706mm)
  c := point
  fix((-2.40748mm, 2.36443mm)) c
  dot := circle(center: c) hint(r: 1)
  radius(1mm) dot
  s0 := solid(std.solids.Prism(g0.outline, from: from, to: to))
  s1 := solid(std.solids.Prism(g1.outline, from: from, to: to))
  s2 := solid(std.solids.Prism(g2.outline, from: from, to: to))
  s3 := solid(std.solids.Prism(g3.outline, from: from, to: to))
  s4 := solid(std.solids.Prism(g4.outline, from: from, to: to))
  s5 := solid(std.solids.Prism(g5.outline, from: from, to: to))
  s6 := solid(std.solids.Prism(g6.outline, from: from, to: to))
  s7 := solid(std.solids.Prism(face(dot), from: from, to: to))
  text := solid(s0)
  s1 union text
  s2 union text
  s3 union text
  s4 union text
  s5 union text
  s6 union text
  s7 union text
}

// what is engraved in the wheelhouse's back wall, seen from the room
component Wall(from: Length, to: Length) {
  g0 := W0(x: 4.2608mm, y: 35.5451mm)
  g1 := W0(x: 3.8511mm, y: 35.5451mm)
  g2 := W0(x: 1.7852mm, y: 35.5451mm)
  g3 := W0(x: 1.3022mm, y: 34.6369mm)
  g4 := W0(x: -3.1389mm, y: 35.5451mm)
  g5 := W1(x: 3.9962mm, y: 35.9906mm)
  g6 := W2(x: 3.5839mm, y: 35.5537mm)
  g7 := W2(x: 1.7385mm, y: 34.6455mm)
  g8 := W3(x: 3.1405mm, y: 35.5436mm)
  g9 := W4(x: 2.6577mm, y: 35.5537mm)
  g10 := W5(x: 2.8036mm, y: 34.6455mm)
  g11 := W5(x: 2.2221mm, y: 35.5537mm)
  g12 := W6(x: 2.3631mm, y: 34.6355mm)
  g13 := W6(x: 0.7473mm, y: 35.5436mm)
  g14 := W7(x: 2.007mm, y: 34.6369mm)
  g15 := W8(x: 1.6193mm, y: 35.9906mm)
  g16 := W8(x: 0.7351mm, y: 35.0825mm)
  g17 := W9(x: 1.6233mm, y: 35.5537mm)
  g18 := W9(x: 0.7391mm, y: 34.6455mm)
  g19 := W10(x: 1.1871mm, y: 35.5537mm)
  g20 := W10(x: 0.3029mm, y: 34.6455mm)
  g21 := W10(x: -2.7026mm, y: 35.5537mm)
  g22 := W11(x: 0.8859mm, y: 34.6455mm)
  g23 := W12(x: 0.2494mm, y: 35.5537mm)
  g24 := W12(x: -4.1087mm, y: 35.5537mm)
  g25 := W13(x: -0.4462mm, y: 35.4147mm)
  g26 := W13(x: -1.5222mm, y: 35.4147mm)
  g27 := W14(x: -0.2023mm, y: 34.6355mm)
  g28 := W15(x: -0.8315mm, y: 35.5436mm)
  g29 := W16(x: -0.8951mm, y: 34.6355mm)
  g30 := W16(x: -2.2619mm, y: 34.6355mm)
  g31 := W17(x: -1.1069mm, y: 34.6455mm)
  g32 := W18(x: -1.5355mm, y: 34.6455mm)
  g33 := W19(x: -1.9089mm, y: 35.5537mm)
  g34 := W20(x: -2.2939mm, y: 35.5451mm)
  g35 := W21(x: -2.7492mm, y: 34.6355mm)
  g36 := W21(x: -3.2292mm, y: 34.6355mm)
  g37 := W22(x: -3.5787mm, y: 35.5537mm)
  g38 := W23(x: -4.5568mm, y: 35.5436mm)
  s0 := solid(std.solids.Prism(g0.outline, from: from, to: to))
  s1 := solid(std.solids.Prism(g1.outline, from: from, to: to))
  s2 := solid(std.solids.Prism(g2.outline, from: from, to: to))
  s3 := solid(std.solids.Prism(g3.outline, from: from, to: to))
  s4 := solid(std.solids.Prism(g4.outline, from: from, to: to))
  s5 := solid(std.solids.Prism(g5.outline, from: from, to: to))
  s6 := solid(std.solids.Prism(g6.outline, from: from, to: to))
  s7 := solid(std.solids.Prism(g7.outline, from: from, to: to))
  s8 := solid(std.solids.Prism(g8.outline, from: from, to: to))
  s9 := solid(std.solids.Prism(g9.outline, from: from, to: to))
  s10 := solid(std.solids.Prism(g10.outline, from: from, to: to))
  s11 := solid(std.solids.Prism(g11.outline, from: from, to: to))
  s12 := solid(std.solids.Prism(g12.outline, from: from, to: to))
  s13 := solid(std.solids.Prism(g13.outline, from: from, to: to))
  s14 := solid(std.solids.Prism(g14.outline, from: from, to: to))
  s15 := solid(std.solids.Prism(g15.outline, from: from, to: to))
  s16 := solid(std.solids.Prism(g16.outline, from: from, to: to))
  s17 := solid(std.solids.Prism(g17.outline, from: from, to: to))
  s18 := solid(std.solids.Prism(g18.outline, from: from, to: to))
  s19 := solid(std.solids.Prism(g19.outline, from: from, to: to))
  s20 := solid(std.solids.Prism(g20.outline, from: from, to: to))
  s21 := solid(std.solids.Prism(g21.outline, from: from, to: to))
  s22 := solid(std.solids.Prism(g22.outline, from: from, to: to))
  s23 := solid(std.solids.Prism(g23.outline, from: from, to: to))
  s24 := solid(std.solids.Prism(g24.outline, from: from, to: to))
  s25 := solid(std.solids.Prism(g25.outline, from: from, to: to))
  s26 := solid(std.solids.Prism(g26.outline, from: from, to: to))
  s27 := solid(std.solids.Prism(g27.outline, from: from, to: to))
  s28 := solid(std.solids.Prism(g28.outline, from: from, to: to))
  s29 := solid(std.solids.Prism(g29.outline, from: from, to: to))
  s30 := solid(std.solids.Prism(g30.outline, from: from, to: to))
  s31 := solid(std.solids.Prism(g31.outline, from: from, to: to))
  s32 := solid(std.solids.Prism(g32.outline, from: from, to: to))
  s33 := solid(std.solids.Prism(g33.outline, from: from, to: to))
  s34 := solid(std.solids.Prism(g34.outline, from: from, to: to))
  s35 := solid(std.solids.Prism(g35.outline, from: from, to: to))
  s36 := solid(std.solids.Prism(g36.outline, from: from, to: to))
  s37 := solid(std.solids.Prism(g37.outline, from: from, to: to))
  s38 := solid(std.solids.Prism(g38.outline, from: from, to: to))
  text := solid(s0)
  s1 union text
  s2 union text
  s3 union text
  s4 union text
  s5 union text
  s6 union text
  s7 union text
  s8 union text
  s9 union text
  s10 union text
  s11 union text
  s12 union text
  s13 union text
  s14 union text
  s15 union text
  s16 union text
  s17 union text
  s18 union text
  s19 union text
  s20 union text
  s21 union text
  s22 union text
  s23 union text
  s24 union text
  s25 union text
  s26 union text
  s27 union text
  s28 union text
  s29 union text
  s30 union text
  s31 union text
  s32 union text
  s33 union text
  s34 union text
  s35 union text
  s36 union text
  s37 union text
  s38 union text
}

// the name on the transom, seen from astern
component Name(from: Length, to: Length) {
  g0 := S0(x: -1.2264mm, y: 16.0531mm)
  g1 := S1(x: -3.77mm, y: 16.0531mm)
  g2 := S2(x: -6.3312mm, y: 15.4553mm)
  g3 := S3(x: -2.5876mm, y: 16.0516mm)
  g4 := S4(x: -5.0594mm, y: 16.0516mm)
  g5 := S5(x: 0.0556mm, y: 16.0516mm)
  g6 := S6(x: 3.4139mm, y: 16.0531mm)
  g7 := S7(x: 4.6726mm, y: 16.2062mm)
  g8 := S8(x: 1.7304mm, y: 16.0516mm)
  s0 := solid(std.solids.Prism(g0.outline, from: from, to: to))
  s1 := solid(std.solids.Prism(g1.outline, from: from, to: to))
  s2 := solid(std.solids.Prism(g2.outline, from: from, to: to))
  s3 := solid(std.solids.Prism(g3.outline, from: from, to: to))
  s4 := solid(std.solids.Prism(g4.outline, from: from, to: to))
  s5 := solid(std.solids.Prism(g5.outline, from: from, to: to))
  s6 := solid(std.solids.Prism(g6.outline, from: from, to: to))
  s7 := solid(std.solids.Prism(g7.outline, from: from, to: to))
  s8 := solid(std.solids.Prism(g8.outline, from: from, to: to))
  text := solid(s0)
  s1 union text
  s2 union text
  s3 union text
  s4 union text
  s5 union text
  s6 union text
  s7 union text
  s8 union text
}
