//! Microwave I/Q module (NVC-HD-002, rev A.1): six outputs, each 0 V, level A or level B.
//!
//! | EN   | DIR  | Output  |
//! |------|------|---------|
//! | low  | any  | 0 V     |
//! | high | low  | level A |
//! | high | high | level B |
//!
//! The levels are settings ([`Mw::set_level`]); EN and DIR are timed lines ([`Lines`]).
use super::{
    baseboard::{
        I2CBus,
        signals::{Line, Signal},
    },
    chips::{DacChannel, Eeprom, Mcp4728},
};
mod readdress;

use super::chips::Device;
use crate::{
    bail,
    error::Result,
    support::{AlarmExt, Shared},
};
use rp235x_hal::{clocks::SystemClock, timer::Alarm};
use rtt_target::rprintln;

/// The MW module's EEPROM, there to tell whether the module is fitted.
const EEPROM: u8 = 0x51;
/// Where a DAC answers until it is readdressed.
const NEW_DAC: u8 = 0x60;
/// PULSAR's I/O expander, there to tell whether PULSAR is fitted.
const PULSAR_EXPANDER: u8 = 0x20;

/// The baseboard's names; the module silkscreen calls them IA, QA, IB, QB, IC, QC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    I0,
    Q0,
    I1,
    Q1,
    I2,
    Q2,
}

impl Output {
    pub const ALL: [Output; 6] = [Output::I0, Output::Q0, Output::I1, Output::Q1, Output::I2, Output::Q2];

    pub const fn en(self) -> Signal {
        EN[self as usize]
    }

    pub const fn dir(self) -> Signal {
        DIR[self as usize]
    }
}

/// Indexed by [`Output`]. I0 to Q1 are on HSTX pins (1 ns step).
pub const EN: [Signal; 6] = [
    Signal::new(15, "MW_I0_EN"),
    Signal::new(14, "MW_Q0_EN"),
    Signal::new(13, "MW_I1_EN"),
    Signal::new(12, "MW_Q1_EN"),
    Signal::new(9, "MW_I2_EN"),
    Signal::new(8, "MW_Q2_EN"),
];

/// Indexed by [`Output`]. Low selects level A, high level B.
pub const DIR: [Signal; 6] = [
    Signal::new(1, "MW_I0_DIR"),
    Signal::new(0, "MW_Q0_DIR"),
    Signal::new(7, "MW_I1_DIR"),
    Signal::new(6, "MW_Q1_DIR"),
    Signal::new(5, "MW_I2_DIR"),
    Signal::new(4, "MW_Q2_DIR"),
];

/// Direction lines for a fourth channel that has no enable line on this revision.
pub const I3_DIR: Signal = Signal::new(11, "MW_I3_DIR");
pub const Q3_DIR: Signal = Signal::new(10, "MW_Q3_DIR");
/// Reserved for future use.
pub const RFU0: Signal = Signal::new(3, "RFU0_MW");
pub const RFU1: Signal = Signal::new(2, "RFU1_MW");

pub const ALL: [Signal; 16] = [
    EN[0], EN[1], EN[2], EN[3], EN[4], EN[5], DIR[0], DIR[1], DIR[2], DIR[3], DIR[4], DIR[5], I3_DIR, Q3_DIR, RFU0,
    RFU1,
];

pub struct Lines {
    /// Indexed by [`Output`]: `lines.en[Output::Q1 as usize]`.
    pub en: [Line; 6],
    pub dir: [Line; 6],
    pub i3_dir: Line,
    pub q3_dir: Line,
    pub rfu0: Line,
    pub rfu1: Line,
}

impl Lines {
    pub(crate) fn claim() -> Self {
        Self {
            en: EN.map(Line::claim),
            dir: DIR.map(Line::claim),
            i3_dir: Line::claim(I3_DIR),
            q3_dir: Line::claim(Q3_DIR),
            rfu0: Line::claim(RFU0),
            rfu1: Line::claim(RFU1),
        }
    }

    pub fn all(&mut self) -> impl Iterator<Item = &mut Line> {
        let extra = [&mut self.i3_dir, &mut self.q3_dir, &mut self.rfu0, &mut self.rfu1];
        self.en.iter_mut().chain(self.dir.iter_mut()).chain(extra)
    }

    /// Drive an output directly: `None` = 0 V, `Some(preset)` = that level.
    pub fn set(&mut self, output: Output, state: Option<Preset>) {
        let index = output as usize;
        if let Some(preset) = state {
            self.dir[index].set(preset == Preset::B);
        }
        self.en[index].set(state.is_some());
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Preset {
    A,
    B,
}

/// Outputs are limited to this, into 50 Ω (operating rule 4).
pub const LEVEL_LIMIT_MV: i32 = 500;

pub struct Mw {
    bus: Shared<I2CBus>,
    /// Pair A (I0, Q0), pair B (I1, Q1), pair C (I2, Q2).
    pub dacs: [Mcp4728; 3],
    /// M24C64 identification and calibration memory.
    pub eeprom: Eeprom,
}

impl Mw {
    pub(crate) fn new(bus: Shared<I2CBus>) -> Self {
        Self {
            bus,
            dacs: [
                Mcp4728::new(bus, 0x62),
                Mcp4728::new(bus, 0x63),
                Mcp4728::new(bus, 0x64),
            ],
            eeprom: Eeprom::m24c64(bus, EEPROM),
        }
    }

    /// Run at every start (operating rule 2). Returns whether the module is fitted. A DAC not yet at its
    /// address is new and answers at 0x60, on top of PULSAR's DAC, so it is readdressed here, but only with
    /// PULSAR removed (rule 1).
    pub async fn find_dacs(&mut self, system_clock: &SystemClock, alarm: &mut impl Alarm) -> Result<bool> {
        if !Device::new(self.bus, EEPROM).present().await {
            return Ok(false);
        }
        for (pair, dac) in self.dacs.iter().enumerate() {
            let address = dac.device().address();
            if dac.device().present().await {
                continue;
            }
            if Device::new(self.bus, PULSAR_EXPANDER).present().await {
                bail!("MW: DAC {pair} isn't at 0x{address:02x} yet; remove PULSAR and restart to readdress it");
            }
            if !Device::new(self.bus, NEW_DAC).present().await {
                bail!("MW: DAC {pair} answers at neither 0x{address:02x} nor 0x{NEW_DAC:02x}");
            }
            rprintln!("MW: moving DAC {pair} from 0x{NEW_DAC:02x} to 0x{address:02x}");
            {
                let _bus = self.bus.lock().await;
                readdress::write_address(readdress::LDAC_GPIO[pair], NEW_DAC, address, system_clock)?;
            }
            alarm.delay_us(100_000).await; // the address goes to EEPROM
            if !dac.device().present().await {
                bail!("MW: DAC {pair} didn't move to 0x{address:02x}");
            }
        }
        Ok(true)
    }

    /// Sets one preset level, in millivolts into 50 Ω (nominal: −0.275 mV per DAC code, 0 V at code 2048).
    /// Every EN must be low (operating rule 3), which also means the lines can't be lent to a routing.
    pub async fn set_level(&mut self, lines: &Lines, output: Output, preset: Preset, millivolts: i32) -> Result<()> {
        if lines.en.iter().any(Line::is_set_high) {
            bail!("MW: set levels only while every EN is low");
        }
        if !(-LEVEL_LIMIT_MV..=LEVEL_LIMIT_MV).contains(&millivolts) {
            bail!("MW: {millivolts} mV is outside ±{LEVEL_LIMIT_MV} mV");
        }
        let channel = (output as u8 % 2) * 2 + preset as u8; // per pair: I level A, I level B, Q level A, Q level B
        self.dacs[output as usize / 2].write(channel, DacChannel::internal(level_code(millivolts))).await
    }
}

/// V(OUT) = 563 mV − 0.275 mV × code, rounded to the nearest code.
const fn level_code(millivolts: i32) -> u16 {
    let code = ((563 - millivolts) * 1000 + 137) / 275;
    if code < 0 {
        0
    } else if code > 4095 {
        4095
    } else {
        code as u16
    }
}

// The hardware description's table gives 229, 2048 and 3867 for +0.5, 0 and −0.5 V; the formula lands within a code.
const _: () = assert!(level_code(500) == 229 && level_code(0) == 2047 && level_code(-500) == 3865);
