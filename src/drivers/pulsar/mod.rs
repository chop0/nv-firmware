//! PULSAR gradient driver (NVC-HD-003, rev A.1): four channels D0 to D3, each up to 2 A in either direction.
//!
//! Timed lines ([`Lines`]): EN high turns a channel's current on; DIR low is forward, high reverse.
//! Settings over I2C ([`Pulsar`]): each channel's current and supply voltage, plus calibration and readback.
//! Start with [`Pulsar::power_up`]; the supplies must come up in that order.
use super::{
    baseboard::{
        I2CBus,
        signals::{Line, Signal},
    },
    chips::{Ads1015, DacChannel, Eeprom, Mcp4728, Pac1934, Tca9534, Tmp75},
};
use crate::{
    bail,
    error::Result,
    support::{AlarmExt, Shared},
};
use rp235x_hal::timer::Alarm;

/// Indexed by channel. All four are on HSTX pins (1 ns step).
pub const EN: [Signal; 4] = [
    Signal::new(19, "GRAD_EN0"),
    Signal::new(18, "GRAD_EN1"),
    Signal::new(17, "GRAD_EN2"),
    Signal::new(16, "GRAD_EN3"),
];

/// Indexed by channel. Allow 50 ns after a change before relying on the new direction.
pub const DIR: [Signal; 4] = [
    Signal::new(23, "GRAD_DIR0"),
    Signal::new(22, "GRAD_DIR1"),
    Signal::new(21, "GRAD_DIR2"),
    Signal::new(20, "GRAD_DIR3"),
];

pub const ALL: [Signal; 8] = [EN[0], EN[1], EN[2], EN[3], DIR[0], DIR[1], DIR[2], DIR[3]];

pub const CHANNELS: usize = 4;

pub struct Lines {
    pub en: [Line; CHANNELS],
    pub dir: [Line; CHANNELS],
}

impl Lines {
    pub(crate) fn claim() -> Self {
        Self {
            en: EN.map(Line::claim),
            dir: DIR.map(Line::claim),
        }
    }

    pub fn all(&mut self) -> impl Iterator<Item = &mut Line> {
        self.en.iter_mut().chain(self.dir.iter_mut())
    }

    pub fn all_off(&mut self) {
        self.en.iter_mut().for_each(Line::set_low);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    Forward,
    Reverse,
}

impl Lines {
    /// Drive a channel directly: `None` = off, `Some(direction)` = on that way.
    pub fn set(&mut self, channel: usize, state: Option<Direction>) {
        if let Some(direction) = state {
            self.dir[channel].set(direction == Direction::Reverse);
        }
        self.en[channel].set(state.is_some());
    }
}

/// Current-sink mode; [`Pulsar::set_current_ma`] picks it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Mode 0: 0.25 mA per DAC code, up to 1 A.
    Fine,
    /// Mode 1 (power-up): 1.25 mA per DAC code, up to 2 A.
    Normal,
}

pub const MAX_CURRENT_MA: u32 = 2000;
/// Channel supply range the converters regulate over (DAC 0.30 to 1.95 V).
pub const SUPPLY_RANGE_MV: core::ops::RangeInclusive<u32> = 3_763..=10_775;

// TCA9534 U39 port bits.
const CALIBRATE: u8 = 1 << 0;
const fn mode_bit(channel: usize) -> u8 {
    1 << (1 + channel)
}
const GRAD_SUPPLY_EN: u8 = 1 << 5;
const VBUS_SWITCH_EN: u8 = 1 << 6;
/// MODE pins are inputs (mode 1) until switched; P7 is unused and stays an input.
const CONFIG_AT_START: u8 = 0b1001_1110;

pub struct Pulsar {
    expander: Tca9534,
    /// ILIM: each channel's current.
    current_dac: Mcp4728,
    /// VSET: each channel's supply voltage.
    supply_dac: Mcp4728,
    monitor: Pac1934,
    adcs: [Ads1015; 2],
    thermometer: Tmp75,
    /// 24C02 calibration memory.
    pub eeprom: Eeprom,
    output: u8,
    config: u8,
}

/// One channel supply, from the power monitor.
#[derive(Clone, Copy, Debug)]
pub struct Supply {
    pub rail_mv: u32,
    pub current_ma: u32,
}

impl Pulsar {
    pub(crate) fn new(bus: Shared<I2CBus>) -> Self {
        Self {
            expander: Tca9534::new(bus, 0x20),
            current_dac: Mcp4728::new(bus, 0x60),
            supply_dac: Mcp4728::new(bus, 0x61),
            monitor: Pac1934::new(bus, 0x10),
            adcs: [Ads1015::new(bus, 0x48), Ads1015::new(bus, 0x49)],
            thermometer: Tmp75::new(bus, 0x4f),
            eeprom: Eeprom::c24c02(bus, 0x50),
            output: 0,
            config: CONFIG_AT_START,
        }
    }

    /// The full start-up sequence (Table 4-2), with every channel's supply set to `supply_mv` and no current.
    /// The baseboard has already negotiated the 20 V contract this needs (step 3).
    pub async fn power_up(
        &mut self,
        lines: &mut Lines,
        supply_mv: [u32; CHANNELS],
        alarm: &mut impl Alarm,
    ) -> Result<()> {
        // 1. Known safe state: expander set up, every enable low, every current zero.
        self.init(lines).await?;
        // 2. The supplies take these values the moment they start.
        for (channel, &mv) in supply_mv.iter().enumerate() {
            self.set_supply_mv(channel, mv).await?;
        }
        // 4, 5. Input switch on (gate rail follows after ~14 ms delay + 8 ms rise), 10 ms more, then the supplies.
        self.set_output(VBUS_SWITCH_EN, true).await?;
        alarm.delay_us(40_000).await;
        self.set_output(GRAD_SUPPLY_EN, true).await
    }

    /// Enables low, then supplies off, then the input switch off.
    pub async fn power_down(&mut self, lines: &mut Lines) -> Result<()> {
        lines.all_off();
        self.set_output(GRAD_SUPPLY_EN, false).await?;
        self.set_output(VBUS_SWITCH_EN, false).await
    }

    /// Step 1 of the start-up sequence; also every time the baseboard starts, as the expander has no reset.
    pub async fn init(&mut self, lines: &mut Lines) -> Result<()> {
        lines.all_off();
        // Its output register starts all ones: clear it before making any port an output, or CALIBRATE goes high.
        self.output = 0;
        self.config = CONFIG_AT_START;
        self.expander.write(Tca9534::OUTPUT, self.output).await?;
        self.expander.write(Tca9534::CONFIG, self.config).await?;
        for channel in 0..CHANNELS as u8 {
            self.current_dac.set_code(channel, 0).await?;
        }
        Ok(())
    }

    /// Sets a channel's supply rail: VGRAD = 12.05 V − 4.25 × VSET. Aim for 1.2 to 1.5 V across the current sink
    /// (see [`Self::read_sense_mv`]); more only heats it. Returns the rail actually set.
    pub async fn set_supply_mv(&mut self, channel: usize, millivolts: u32) -> Result<u32> {
        if !SUPPLY_RANGE_MV.contains(&millivolts) {
            bail!("PULSAR: supply {millivolts} mV is outside {SUPPLY_RANGE_MV:?} mV");
        }
        let vset_mv = (12_050 - millivolts) * 1000 / 4250;
        self.supply_dac.write(channel as u8, DacChannel::internal(vset_mv as u16 * 2)).await?; // 0.5 mV per code
        Ok(12_050 - vset_mv * 4250 / 1000)
    }

    /// Sets a channel's current, choosing the finer mode up to 1 A. The channel's EN must be low (a mode change
    /// rescales the current at once), and allow 6 µs to settle before enabling it. Returns the current actually set.
    pub async fn set_current_ma(&mut self, lines: &Lines, channel: usize, milliamps: u32) -> Result<u32> {
        if lines.en[channel].is_set_high() {
            bail!("PULSAR: set channel {channel}'s current only while its EN is low");
        }
        if milliamps > MAX_CURRENT_MA {
            bail!("PULSAR: {milliamps} mA is over the {MAX_CURRENT_MA} mA limit");
        }
        let mode = if milliamps <= 1000 { Mode::Fine } else { Mode::Normal };
        let (code, set) = match mode {
            Mode::Fine => (milliamps * 4, milliamps),
            Mode::Normal => (milliamps * 4 / 5, milliamps * 4 / 5 * 5 / 4),
        };
        // DAC first, then the mode (Table 4-3).
        self.current_dac.set_code(channel as u8, code as u16).await?;
        self.set_mode(channel, mode).await?;
        Ok(set)
    }

    pub fn mode(&self, channel: usize) -> Mode {
        if self.config & mode_bit(channel) != 0 {
            Mode::Normal
        } else {
            Mode::Fine
        }
    }

    async fn set_mode(&mut self, channel: usize, mode: Mode) -> Result<()> {
        // Mode 1 leaves MODE as an input (pulled high); mode 0 makes it an output driving low.
        // Its output bit stays 0: a 1 there would fight the pull-up.
        let config = match mode {
            Mode::Normal => self.config | mode_bit(channel),
            Mode::Fine => self.config & !mode_bit(channel),
        };
        if config != self.config {
            self.config = config;
            self.expander.write(Tca9534::CONFIG, config).await?;
        }
        Ok(())
    }

    /// Routes every channel's current through the 1 Ω calibration resistor instead of the die (bridge off).
    /// Calibrate at about 1 A with the supply at 4.5 to 5 V, briefly. Every EN must be low.
    pub async fn set_calibrate(&mut self, lines: &Lines, on: bool, alarm: &mut impl Alarm) -> Result<()> {
        if lines.en.iter().any(Line::is_set_high) {
            bail!("PULSAR: change CALIBRATE only while every EN is low");
        }
        self.set_output(CALIBRATE, on).await?;
        alarm.delay_us(100).await; // Q5 turns off slowly
        Ok(())
    }

    /// Voltage at the channel's measurement taps, before the 68k/10k dividers. With CALIBRATE on it is the voltage
    /// across the 1 Ω resistor, so millivolts = milliamps. Wait 15 ms after changing the current, and subtract a
    /// reading taken at zero current with the same supply voltage.
    pub async fn read_sense_mv(&self, channel: usize) -> Result<i32> {
        let adc_uv = self.adcs[channel / 2].read_differential(channel as u8 % 2).await?;
        Ok(adc_uv * 78 / 10 / 1000)
    }

    /// Rail voltage and current of every channel supply.
    pub async fn read_supplies(&self, alarm: &mut impl Alarm) -> Result<[Supply; CHANNELS]> {
        let readings = self.monitor.read(alarm).await?;
        // 10 mΩ shunts: 10 µV per mA.
        Ok(readings.map(|r| Supply {
            rail_mv: r.bus_mv,
            current_ma: r.sense_uv / 10,
        }))
    }

    /// Board temperature beside the die.
    pub async fn read_millicelsius(&self) -> Result<i32> {
        self.thermometer.millicelsius().await
    }

    async fn set_output(&mut self, bit: u8, on: bool) -> Result<()> {
        self.output = if on { self.output | bit } else { self.output & !bit };
        self.expander.write(Tca9534::OUTPUT, self.output).await
    }
}
