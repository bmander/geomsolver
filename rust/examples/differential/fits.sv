// What the sizes that matter may be made to, and what that leaves of each fit, each shim and each
// washer's play.  A size is the one the parts are drawn to and its limits are what it may come to;
// nothing here moves the drawing.  Each claim holds for every part within its limits, whichever
// of them meet.
//
// The bearings' limits are class 4's, and their seats' an automotive pinion's and differential's,
// from Timken's Engineering Manual (tables 28, 29 and 36; 80 and 81).  A letter and a number is ISO
// 286's.  The rest are this design's own.
unit mm
use std
use differential.dims (side, cup_wall, case, mount, cup1, spider_back, washer, cavity, pin_d)
use differential.tapered (m802048, m88048, lm501349)

// What a size may come to, from the one drawn.
interface Limits { lo: Length, hi: Length }

// A shaft in a bore, both drawn `d` across: `grip`, how much the larger the shaft is, is to be from
// `least` to `most`, so a press has both above zero and a running fit both below.  (Drawn line to
// line, a press does not grip: what counts is that it does at every size it is made to.)
component Fit(d: Length, shaft: Limits, hole: Limits, least: Length, most: Length) {
  inner := d +/- (shaft.lo, shaft.hi)
  outer := d +/- (hole.lo, hole.hi)
  grip := inner - outer
  claim grip >= least and grip <= most
}

// -- the bearings ---------------------------------------------------------------------------------
// The cones turn with their shafts and are pressed on, the tail's the lightest, since it must slide
// as the nut is drawn up.  The pinion's cups are pressed home.  The side bearings' go in by hand:
// the shims set them, and the caps hold them.
bore := {lo: 0mm, hi: 0.013mm}
outside := {lo: 0mm, hi: 0.025mm}
head_cone := Fit(d: m802048.d, shaft: {lo: 0.038mm, hi: 0.051mm}, hole: bore,
  least: 0.025mm, most: 0.051mm)
tail_cone := Fit(d: m88048.d, shaft: {lo: 0.018mm, hi: 0.03mm}, hole: bore,
  least: 0.005mm, most: 0.03mm)
side_cones := Fit(d: lm501349.d, shaft: {lo: 0.064mm, hi: 0.102mm}, hole: bore,
  least: 0.051mm, most: 0.102mm)
head_cup := Fit(d: m802048.D, shaft: outside, hole: {lo: -0.051mm, hi: -0.025mm},
  least: 0.025mm, most: 0.076mm)
tail_cup := Fit(d: m88048.D, shaft: outside, hole: {lo: -0.038mm, hi: -0.013mm},
  least: 0.013mm, most: 0.063mm)
side_cups := Fit(d: lm501349.D, shaft: outside, hole: {lo: 0.025mm, hi: 0.051mm},
  least: -0.051mm, most: 0mm)

// -- the gears ------------------------------------------------------------------------------------
// The ring gear is pressed on its pilot, H7/p6, which carries it true; its bolts only hold it on.
// The spiders' pin, h6, slips into the case, F7, and the spiders turn on it, D9.
h6 := {lo: -0.013mm, hi: 0mm}
ring_gear := Fit(d: 2 * case.pilot_r, shaft: {lo: 0.043mm, hi: 0.068mm},
  hole: {lo: 0mm, hi: 0.04mm}, least: 0mm, most: 0.07mm)
pin_in_case := Fit(d: pin_d, shaft: h6, hole: {lo: 0.02mm, hi: 0.041mm},
  least: -0.06mm, most: -0.02mm)
spider_on_pin := Fit(d: pin_d, shaft: h6, hole: {lo: 0.065mm, hi: 0.117mm},
  least: -0.13mm, most: -0.05mm)

// What is left behind each thrust washer, so that none binds and none lets its gear out of mesh.
ball := cavity.r +/- 0.03mm       // the cavity, its spherical seat
flats := cavity.half +/- 0.03mm   // and its flat ones
spider := spider_back +/- 0.03mm
side_gear := side.back +/- 0.03mm
dish := washer +/- 0.02mm
ring := washer +/- 0.02mm
claim ball - spider - dish > 0mm and ball - spider - dish <= 0.2mm
claim flats - side_gear - ring > 0mm and flats - side_gear - ring <= 0.2mm

// -- the shims ------------------------------------------------------------------------------------
// What each must make up, so which the assembler is to have to hand: the pinion's from 1.2 to
// 1.6 mm, which sets its depth, and the side bearings' from 2.1 to 2.6 mm, which set the backlash
// and the preload between them.
// (`seat` is where the head bearing's cup backs on the housing and `head` the pinion's shoulder
// behind its teeth, each from the axle)
seat := mount + cup1 +/- 0.05mm
head := mount +/- 0.03mm
head_bearing := m802048.T +/- (0mm, 0.203mm)
claim seat - head - head_bearing >= 1.2mm and seat - head - head_bearing <= 1.6mm
walls := 2 * cup_wall +/- 0.1mm
shoulders := 2 * case.shoulder +/- 0.05mm
right_bearing := lm501349.T +/- (0mm, 0.203mm)
left_bearing := lm501349.T +/- (0mm, 0.203mm)
claim walls - shoulders - right_bearing - left_bearing >= 2 * 2.1mm
claim walls - shoulders - right_bearing - left_bearing <= 2 * 2.6mm
