//! Microwave I/Q module (NVC-HD-002). Index = pair: 0 = A, 1 = B, 2 = C. EN low gives 0 V; DIR picks level A (low)
//! or B (high). The enables are tuples because pairs A and B are on HSTX pins and pair C isn't.
use crate::drivers::baseboard::signals::{Hstx, Line, Signal};

pub const I_EN: (Signal<Hstx>, Signal<Hstx>, Signal) = (
    Signal::hstx(15, "MW_I0_EN"),
    Signal::hstx(13, "MW_I1_EN"),
    Signal::pio(9, "MW_I2_EN"),
);
pub const Q_EN: (Signal<Hstx>, Signal<Hstx>, Signal) = (
    Signal::hstx(14, "MW_Q0_EN"),
    Signal::hstx(12, "MW_Q1_EN"),
    Signal::pio(8, "MW_Q2_EN"),
);
pub const I_DIR: [Signal; 3] = [
    Signal::pio(1, "MW_I0_DIR"),
    Signal::pio(7, "MW_I1_DIR"),
    Signal::pio(5, "MW_I2_DIR"),
];
pub const Q_DIR: [Signal; 3] = [
    Signal::pio(0, "MW_Q0_DIR"),
    Signal::pio(6, "MW_Q1_DIR"),
    Signal::pio(4, "MW_Q2_DIR"),
];
/// Carried to J1 but open on the module (rev A.1 schematic, sheet 5). Baseboard names; I3/Q3 is no channel.
/// The fourth spare, RFU1_MW (GPIO2), is playback's count trigger.
pub const SPARE: [Signal; 3] = [
    Signal::pio(11, "MW_I3_DIR"),
    Signal::pio(10, "MW_Q3_DIR"),
    Signal::pio(3, "RFU0_MW"),
];

pub struct MwSignals {
    pub i_en: [Line; 3],
    pub q_en: [Line; 3],
    pub i_dir: [Line; 3],
    pub q_dir: [Line; 3],
    pub spare: [Line; 3],
}

impl MwSignals {
    pub(crate) fn claim() -> Self {
        Self {
            i_en: [Line::claim(I_EN.0), Line::claim(I_EN.1), Line::claim(I_EN.2)],
            q_en: [Line::claim(Q_EN.0), Line::claim(Q_EN.1), Line::claim(Q_EN.2)],
            i_dir: I_DIR.map(Line::claim),
            q_dir: Q_DIR.map(Line::claim),
            spare: SPARE.map(Line::claim),
        }
    }

    pub fn all(&mut self) -> impl Iterator<Item = &mut Line> {
        let Self {
            i_en,
            q_en,
            i_dir,
            q_dir,
            spare,
        } = self;
        i_en.iter_mut().chain(q_en).chain(i_dir).chain(q_dir).chain(spare)
    }
}
