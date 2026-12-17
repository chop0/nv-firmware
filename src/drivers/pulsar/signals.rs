//! PULSAR gradient driver (NVC-HD-003). Index = channel D0 to D3. EN high turns the current on; DIR low is forward,
//! high reverse (allow 50 ns after a change). All four EN are on HSTX pins (1 ns step).
use crate::drivers::baseboard::signals::{Hstx, Line, Signal};

pub const EN: [Signal<Hstx>; 4] = [
    Signal::hstx(19, "GRAD_EN0"),
    Signal::hstx(18, "GRAD_EN1"),
    Signal::hstx(17, "GRAD_EN2"),
    Signal::hstx(16, "GRAD_EN3"),
];
pub const DIR: [Signal; 4] = [
    Signal::pio(23, "GRAD_DIR0"),
    Signal::pio(22, "GRAD_DIR1"),
    Signal::pio(21, "GRAD_DIR2"),
    Signal::pio(20, "GRAD_DIR3"),
];

pub struct PulsarSignals {
    pub en: [Line; 4],
    pub dir: [Line; 4],
}

impl PulsarSignals {
    pub(crate) fn claim() -> Self {
        Self {
            en: EN.map(Line::claim),
            dir: DIR.map(Line::claim),
        }
    }

    pub fn all(&mut self) -> impl Iterator<Item = &mut Line> {
        self.en.iter_mut().chain(&mut self.dir)
    }
}
