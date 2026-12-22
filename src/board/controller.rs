//! The RP2350 itself: clocks, core voltage, timer.
use super::ClockProfile;
use crate::{
    pac::{PLL_SYS, PLL_USB, POWMAN, RESETS},
    support::LockedPllExt,
};
use cortex_m::asm;
use rp235x_hal::{
    Clock, Timer, Watchdog,
    clocks::{HstxClock, ReferenceClock, SystemClock},
    pll::{Locked, PhaseLockedLoop},
    timer::CopyableTimer0,
    xosc::{CrystalOscillator, Stable},
};

/// Core regulator output. `V1_10` is the reset value; above `V1_30` is outside the RP2350's spec.
#[derive(Clone, Copy, Debug)]
#[repr(u8)]
#[rustfmt::skip]
pub enum CoreVoltage {
    // Declared in VSEL order (0b00000 = 0.55 V ... 0b11111 = 3.30 V), so `as u8` is the register value.
    V0_55, V0_60, V0_65, V0_70, V0_75, V0_80, V0_85, V0_90,
    V0_95, V1_00, V1_05, V1_10, V1_15, V1_20, V1_25, V1_30,
    V1_35, V1_40, V1_50, V1_60, V1_65, V1_70, V1_80, V1_90,
    V2_00, V2_35, V2_50, V2_65, V2_80, V3_00, V3_15, V3_30,
}

// Spot checks against the datasheet's VSEL table.
const _: () = assert!(
    CoreVoltage::V1_10 as u8 == 0b01011 && CoreVoltage::V1_60 as u8 == 0b10011 && CoreVoltage::V3_30 as u8 == 0b11111
);

pub struct Controller {
    pub xosc: CrystalOscillator<Stable>,
    pub system_clock: SystemClock,
    pub reference_clock: ReferenceClock,
    pub hstx_clock: HstxClock,
    pub pll_sys: PhaseLockedLoop<Locked, PLL_SYS>,
    pub pll_usb: PhaseLockedLoop<Locked, PLL_USB>,
    pub resets: RESETS,
    pub powman: POWMAN,
    pub watchdog: Watchdog,
    pub timer: Timer<CopyableTimer0>,
}

impl Controller {
    /// Prefer [`super::Board::set_clock_profile`], which also re-times the I2C bus.
    pub(super) async fn set_clock_profile(&mut self, profile: &ClockProfile) {
        // Restarting the PLL that clk_sys runs from locks up the core, so run from the USB PLL meanwhile: 96 MHz,
        // safe at any core voltage. Not clk_ref: USB loses events unless clk_sys stays well above its 48 MHz
        // (erratum RP2350-E12). The HAL still crosses clk_ref for a few cycles each time it changes the source.
        self.system_clock.configure_clock(&self.pll_usb, self.pll_usb.operating_frequency()).unwrap();

        // More volts before more speed, fewer after less: HSTX runs straight from this PLL.
        let rising = profile.core_voltage as u8 > self.powman.vreg().read().vsel().bits();
        if rising {
            set_core_voltage(&mut self.powman, profile.core_voltage, &self.system_clock);
        }
        self.pll_sys.set_frequency(&profile.system_pll, &mut self.resets).await;
        if !rising {
            set_core_voltage(&mut self.powman, profile.core_voltage, &self.system_clock);
        }

        self.system_clock.configure_clock(&self.pll_sys, profile.system_clock).unwrap();
        self.hstx_clock.configure_clock(&self.pll_sys, self.pll_sys.operating_frequency()).unwrap();
    }
}

fn set_core_voltage(powman: &mut POWMAN, voltage: CoreVoltage, system_clock: &SystemClock) {
    const POWMAN_PASSWORD: u32 = 0x5afe_0000;
    const VREG_SETTLE_MS: u32 = 10;

    powman.vreg_ctrl().modify(|r, w| unsafe {
        w.bits(r.bits() | POWMAN_PASSWORD).unlock().set_bit().disable_voltage_limit().set_bit()
    });
    while powman.vreg().read().update_in_progress().bit_is_set() {}
    powman.vreg().modify(|r, w| unsafe { w.bits(r.bits() | POWMAN_PASSWORD).vsel().bits(voltage as u8) });
    while powman.vreg().read().update_in_progress().bit_is_set() {}

    asm::delay(system_clock.freq().to_kHz() * VREG_SETTLE_MS);
}
