// The differential by itself, every part in place: `unit.sv` draws it and says what it must be, and
// another assembly takes the same unit by `use differential.unit (Differential)`.
unit mm
use std
use differential.unit (Differential)

diff := Differential()
