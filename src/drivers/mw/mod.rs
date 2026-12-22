//! Microwave I/Q module (NVC-HD-002, rev A.1): six outputs, each 0 V, level A or level B.
//!
//! | EN   | DIR  | Output  |
//! |------|------|---------|
//! | low  | any  | 0 V     |
//! | high | low  | level A |
//! | high | high | level B |
//!
//! The levels are settings ([`Mw::set_level`]); EN and DIR are timed lines ([`signals`]).
use super::{
    baseboard::{I2CBus, signals::Line},
    chips::{DacChannel, Eeprom, Mcp4728},
};
mod readdress;
pub mod signals;

use signals::MwSignals;

use super::chips::Device;
use crate::{bail, board::alarm, error::Result, support::Shared};
use rp235x_hal::clocks::SystemClock;

/// The MW module's EEPROM, there to tell whether the module is fitted.
const EEPROM: u8 = 0x51;
/// Where a DAC answers until it is readdressed.
const NEW_DAC: u8 = 0x60;
/// PULSAR's I/O expander, there to tell whether PULSAR is fitted.
const PULSAR_EXPANDER: u8 = 0x20;

/// Which output of a pair. The module silkscreen calls pair 0's outputs IA and QA, and so on to IC, QC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Iq {
    I,
    Q,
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

    /// Run at every start (operating rule 2), with every EN low. Returns whether the module is fitted, with every
    /// level at 0 V. A DAC not yet at its
    /// address is new and answers at 0x60, on top of PULSAR's DAC, so it is readdressed here, but only with
    /// PULSAR removed (rule 1).
    pub async fn find_dacs(&mut self, system_clock: &SystemClock) -> Result<bool> {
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
            crate::log!("MW: moving DAC {pair} from 0x{NEW_DAC:02x} to 0x{address:02x}");
            {
                let _bus = self.bus.lock().await;
                readdress::write_address(readdress::LDAC_GPIO[pair], NEW_DAC, address, system_clock)?;
            }
            alarm::delay_us(100_000).await; // the address goes to EEPROM
            if !dac.device().present().await {
                bail!("MW: DAC {pair} didn't move to 0x{address:02x}");
            }
        }
        // A new DAC powers up at code 0, which is +0.56 V on any output that gets enabled. Every level starts at
        // 0 V instead, and 0 V is stored as the power-up level the first time (the EEPROM write happens once).
        let zero = DacChannel::internal(level_code(0));
        for dac in &self.dacs {
            let (_, stored) = dac.read().await?;
            for (channel, stored) in stored.iter().enumerate() {
                if *stored == zero {
                    dac.write(channel as u8, zero).await?;
                } else {
                    dac.store(channel as u8, zero).await?;
                }
            }
        }
        Ok(true)
    }

    /// Sets one preset level, in millivolts into 50 Ω (nominal: −0.275 mV per DAC code, 0 V at code 2048).
    /// Every EN must be low (operating rule 3), which also means the lines can't be lent to a routing.
    pub async fn set_level(
        &mut self,
        lines: &MwSignals,
        pair: usize,
        iq: Iq,
        preset: Preset,
        millivolts: i32,
    ) -> Result<()> {
        if lines.i_en.iter().chain(&lines.q_en).any(Line::is_set_high) {
            bail!("MW: set levels only while every EN is low");
        }
        if !(-LEVEL_LIMIT_MV..=LEVEL_LIMIT_MV).contains(&millivolts) {
            bail!("MW: {millivolts} mV is outside ±{LEVEL_LIMIT_MV} mV");
        }
        let channel = iq as u8 * 2 + preset as u8; // per pair: I level A, I level B, Q level A, Q level B
        self.dacs[pair].write(channel, DacChannel::internal(level_code(millivolts))).await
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
