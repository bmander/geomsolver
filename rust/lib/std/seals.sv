// Rotary shaft lip seals (ISO 6194-1), drawn about their own axis, `std.z`, their outer face on
// `std.top`, with their port: `seat`, seated in the housing's face, the bore the seal is pressed in
// cut there (`s.seat seats_in st.seat`, the station on the shaft's axis at the face, `toward` out
// of the housing).
unit mm
use std
use std.sets
use std.solids
use std.ports

// A seal's size, as the table gives it: the shaft it runs on, the housing bore it is pressed in,
// both diameters, and its width `b`.
interface SealSize { shaft: Length, bore: Length, b: Length }

// ISO 6194-1, table 1, for shafts up to 400 mm.
seal6x16x7 := {shaft: 6mm, bore: 16mm, b: 7mm}
seal6x22x7 := {shaft: 6mm, bore: 22mm, b: 7mm}
seal7x22x7 := {shaft: 7mm, bore: 22mm, b: 7mm}
seal8x22x7 := {shaft: 8mm, bore: 22mm, b: 7mm}
seal8x24x7 := {shaft: 8mm, bore: 24mm, b: 7mm}
seal9x22x7 := {shaft: 9mm, bore: 22mm, b: 7mm}
seal10x22x7 := {shaft: 10mm, bore: 22mm, b: 7mm}
seal10x25x7 := {shaft: 10mm, bore: 25mm, b: 7mm}
seal12x24x7 := {shaft: 12mm, bore: 24mm, b: 7mm}
seal12x25x7 := {shaft: 12mm, bore: 25mm, b: 7mm}
seal12x30x7 := {shaft: 12mm, bore: 30mm, b: 7mm}
seal15x26x7 := {shaft: 15mm, bore: 26mm, b: 7mm}
seal15x30x7 := {shaft: 15mm, bore: 30mm, b: 7mm}
seal15x35x7 := {shaft: 15mm, bore: 35mm, b: 7mm}
seal16x30x7 := {shaft: 16mm, bore: 30mm, b: 7mm}
seal18x30x7 := {shaft: 18mm, bore: 30mm, b: 7mm}
seal18x35x7 := {shaft: 18mm, bore: 35mm, b: 7mm}
seal20x35x7 := {shaft: 20mm, bore: 35mm, b: 7mm}
seal20x40x7 := {shaft: 20mm, bore: 40mm, b: 7mm}
seal22x35x7 := {shaft: 22mm, bore: 35mm, b: 7mm}
seal22x40x7 := {shaft: 22mm, bore: 40mm, b: 7mm}
seal22x47x7 := {shaft: 22mm, bore: 47mm, b: 7mm}
seal25x40x7 := {shaft: 25mm, bore: 40mm, b: 7mm}
seal25x47x7 := {shaft: 25mm, bore: 47mm, b: 7mm}
seal25x52x7 := {shaft: 25mm, bore: 52mm, b: 7mm}
seal28x40x7 := {shaft: 28mm, bore: 40mm, b: 7mm}
seal28x47x7 := {shaft: 28mm, bore: 47mm, b: 7mm}
seal28x52x7 := {shaft: 28mm, bore: 52mm, b: 7mm}
seal30x42x7 := {shaft: 30mm, bore: 42mm, b: 7mm}
seal30x47x7 := {shaft: 30mm, bore: 47mm, b: 7mm}
seal30x52x7 := {shaft: 30mm, bore: 52mm, b: 7mm}
seal32x45x8 := {shaft: 32mm, bore: 45mm, b: 8mm}
seal32x47x8 := {shaft: 32mm, bore: 47mm, b: 8mm}
seal32x52x8 := {shaft: 32mm, bore: 52mm, b: 8mm}
seal35x50x8 := {shaft: 35mm, bore: 50mm, b: 8mm}
seal35x52x8 := {shaft: 35mm, bore: 52mm, b: 8mm}
seal35x55x8 := {shaft: 35mm, bore: 55mm, b: 8mm}
seal38x55x8 := {shaft: 38mm, bore: 55mm, b: 8mm}
seal38x58x8 := {shaft: 38mm, bore: 58mm, b: 8mm}
seal38x62x8 := {shaft: 38mm, bore: 62mm, b: 8mm}
seal40x55x8 := {shaft: 40mm, bore: 55mm, b: 8mm}
seal40x62x8 := {shaft: 40mm, bore: 62mm, b: 8mm}
seal42x55x8 := {shaft: 42mm, bore: 55mm, b: 8mm}
seal42x62x8 := {shaft: 42mm, bore: 62mm, b: 8mm}
seal45x62x8 := {shaft: 45mm, bore: 62mm, b: 8mm}
seal45x65x8 := {shaft: 45mm, bore: 65mm, b: 8mm}
seal50x68x8 := {shaft: 50mm, bore: 68mm, b: 8mm}
seal50x72x8 := {shaft: 50mm, bore: 72mm, b: 8mm}
seal55x72x8 := {shaft: 55mm, bore: 72mm, b: 8mm}
seal55x80x8 := {shaft: 55mm, bore: 80mm, b: 8mm}
seal60x80x8 := {shaft: 60mm, bore: 80mm, b: 8mm}
seal60x85x8 := {shaft: 60mm, bore: 85mm, b: 8mm}
seal65x85x10 := {shaft: 65mm, bore: 85mm, b: 10mm}
seal65x90x10 := {shaft: 65mm, bore: 90mm, b: 10mm}
seal70x90x10 := {shaft: 70mm, bore: 90mm, b: 10mm}
seal70x95x10 := {shaft: 70mm, bore: 95mm, b: 10mm}
seal75x95x10 := {shaft: 75mm, bore: 95mm, b: 10mm}
seal75x100x10 := {shaft: 75mm, bore: 100mm, b: 10mm}
seal80x100x10 := {shaft: 80mm, bore: 100mm, b: 10mm}
seal80x110x10 := {shaft: 80mm, bore: 110mm, b: 10mm}
seal85x110x12 := {shaft: 85mm, bore: 110mm, b: 12mm}
seal85x120x12 := {shaft: 85mm, bore: 120mm, b: 12mm}
seal90x120x12 := {shaft: 90mm, bore: 120mm, b: 12mm}
seal95x120x12 := {shaft: 95mm, bore: 120mm, b: 12mm}
seal100x125x12 := {shaft: 100mm, bore: 125mm, b: 12mm}
seal110x140x12 := {shaft: 110mm, bore: 140mm, b: 12mm}
seal120x150x12 := {shaft: 120mm, bore: 150mm, b: 12mm}
seal130x160x12 := {shaft: 130mm, bore: 160mm, b: 12mm}
seal140x170x15 := {shaft: 140mm, bore: 170mm, b: 15mm}
seal150x180x15 := {shaft: 150mm, bore: 180mm, b: 15mm}
seal160x190x15 := {shaft: 160mm, bore: 190mm, b: 15mm}
seal170x200x15 := {shaft: 170mm, bore: 200mm, b: 15mm}
seal180x210x15 := {shaft: 180mm, bore: 210mm, b: 15mm}
seal190x220x15 := {shaft: 190mm, bore: 220mm, b: 15mm}
seal200x230x15 := {shaft: 200mm, bore: 230mm, b: 15mm}
seal220x250x15 := {shaft: 220mm, bore: 250mm, b: 15mm}
seal240x270x15 := {shaft: 240mm, bore: 270mm, b: 15mm}
seal260x300x20 := {shaft: 260mm, bore: 300mm, b: 20mm}
seal280x320x20 := {shaft: 280mm, bore: 320mm, b: 20mm}
seal300x340x20 := {shaft: 300mm, bore: 340mm, b: 20mm}
seal320x360x20 := {shaft: 320mm, bore: 360mm, b: 20mm}
seal340x380x20 := {shaft: 340mm, bore: 380mm, b: 20mm}
seal360x400x20 := {shaft: 360mm, bore: 400mm, b: 20mm}
seal380x420x20 := {shaft: 380mm, bore: 420mm, b: 20mm}
seal400x440x20 := {shaft: 400mm, bore: 440mm, b: 20mm}

// A lip seal of size `s`: the room it fills between the shaft and its bore, `b` wide.  Its lip,
// spring and case are the maker's and are not drawn.  The bore is as the standard's table 3 has
// it: 0.9 mm deeper than a seal no wider than 10 mm and 1.2 mm deeper than a wider one, its mouth
// opened for the seal to be pressed in by a chamfer.  The standard has that chamfer 0.7 to 1 mm
// long, or 1.2 to 1.5 for the wider, and 15 to 25 degrees from the axis; it is cut at the middle of
// each.  The bore's corner is drawn sharp, where the standard has a greatest radius.
component LipSeal(s: SealSize) gives (body: solid, seat: std.ports.Seated) {
  deep := s.b + if(s.b > 10mm, 1.2mm, 0.9mm)
  lead := if(s.b > 10mm, 1.35mm, 0.85mm)
  lean := 20deg
  in std.front {
    up := point
    construction ax := line(std.origin, up)
    std.origin distance(0mm, along: u) up
    std.origin distance(10mm, along: v) up
    // the bore's section, from the housing's face down
    mouth := point
    neck := point
    floor := point
    foot := point
    std.origin distance(s.bore / 2 + lead * tan(lean), along: u) mouth
    std.origin distance(0mm, along: v) mouth
    std.origin distance(s.bore / 2, along: u) neck
    std.origin distance(-lead, along: v) neck
    std.origin distance(s.bore / 2, along: u) floor
    std.origin distance(-deep, along: v) floor
    std.origin distance(0mm, along: u) foot
    std.origin distance(-deep, along: v) foot
  }
  body := solid({ q | q in std.sets.Cylinder(ax, r: s.bore / 2)
                      q not in std.sets.Cylinder(ax, r: s.shaft / 2)
                      std.origin distance(in: (-s.b, 0mm), along: ax) q })
  construction room := solid(std.solids.Revolution(
    face(std.origin, mouth, neck, floor, foot, -> close), about: ax))
  seat := {at: std.top, pocket: room}
}
