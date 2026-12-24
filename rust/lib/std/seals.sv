// Rotary shaft lip seals (ISO 6194-1), drawn about their own axis, `std.z`, their outer face on
// `std.top`, with their port: `seat`, seated in the housing's face, the bore the seal is pressed in
// cut there (`s.seat seats_in st.seat`, the station on the shaft's axis at the face, `toward` out
// of the housing).
unit mm
use std
use std.sets
use std.ports

// A seal's size, as the table gives it: the shaft it runs on, the housing bore it is pressed in,
// both diameters, and its width `b`.
interface SealSize { shaft: Length, bore: Length, b: Length }

// ISO 6194-1, table 1, for shafts up to 50 mm.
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

// A lip seal of size `s`: the room it fills between the shaft and its bore, `b` wide.  Its lip,
// spring and case are the maker's and are not drawn.  The bore is `b` and 0.9 mm deep, as the
// standard has it for a seal no wider than 10 mm; its lead-in chamfer, a range there, is not cut.
component LipSeal(s: SealSize) {
  in std.front {
    up := point
    construction ax := line(std.origin, up)
    std.origin distance(0mm, along: u) up
    std.origin distance(10mm, along: v) up
  }
  claim s.b <= 10mm
  body := solid({ q | q in std.sets.Cylinder(ax, r: s.bore / 2)
                      q not in std.sets.Cylinder(ax, r: s.shaft / 2)
                      std.origin distance(in: (-s.b, 0mm), along: ax) q })
  construction room := solid({ q | q in std.sets.Cylinder(ax, r: s.bore / 2)
                                   std.origin distance(in: (-s.b - 0.9mm, 0mm), along: ax) q })
  seat := {at: std.top, pocket: room}
}
