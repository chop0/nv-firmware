//! MCP4728 "Write I2C Address Bits". The DAC only takes the command if its LDAC falls between the 8th clock of the
//! second byte and that byte's acknowledge, which the I2C block can't time, so the bus is driven by hand for it.
use crate::{
    bail,
    drivers::baseboard::signals::{Function, set_function},
    error::Result,
    pac,
};
use rp235x_hal::{Clock, clocks::SystemClock};

// High-bank SIO bits: GPIO32 is bit 0.
const SDA: u32 = 1 << (32 - 32);
const SCL: u32 = 1 << (33 - 32);
/// DAC_nLDAC0 to 2: pairs A to C.
pub const LDAC_GPIO: [u8; 3] = [34, 35, 36];

/// Moves the DAC whose load line is `ldac_gpio` from 7-bit address `from` to `to` (both 0x60 to 0x67).
/// The caller holds the I2C bus lock; the new address takes ~50 ms to be stored.
pub(super) fn write_address(ldac_gpio: u8, from: u8, to: u8, system_clock: &SystemClock) -> Result<()> {
    let (from, to) = (from & 7, to & 7);
    let ldac = 1 << (ldac_gpio - 32);
    let bus = Bus {
        sio: unsafe { &*pac::SIO::ptr() },
        half: system_clock.freq().to_Hz() / 100_000,
    }; // 50 kHz

    // Hand SDA and SCL to SIO as open drain: output low, enable toggles between pulling down and letting go.
    bus.sio.gpio_hi_oe_clr().write(|w| unsafe { w.bits(SDA | SCL) });
    bus.sio.gpio_hi_out_clr().write(|w| unsafe { w.bits(SDA | SCL) });
    set_function(32, Function::Sio);
    set_function(33, Function::Sio);

    let acks = cortex_m::interrupt::free(|_| {
        bus.start();
        let acks = [
            bus.write(0xc0 | from << 1, || {}),
            bus.write(0x61 | from << 2, || {
                bus.sio.gpio_hi_out_clr().write(|w| unsafe { w.bits(ldac) })
            }),
            bus.write(0x62 | to << 2, || {}),
            bus.write(0x63 | to << 2, || {}),
        ];
        bus.stop();
        acks
    });
    bus.sio.gpio_hi_out_set().write(|w| unsafe { w.bits(ldac) });

    bus.sio.gpio_hi_oe_clr().write(|w| unsafe { w.bits(SDA | SCL) });
    set_function(32, Function::I2c);
    set_function(33, Function::I2c);

    if let Some(byte) = acks.iter().position(|&ack| !ack) {
        bail!(
            "MW: DAC at 0x{:02x} didn't acknowledge byte {} of the readdress",
            0x60 | from,
            byte + 1
        );
    }
    Ok(())
}

struct Bus {
    sio: &'static pac::sio::RegisterBlock,
    /// System clocks per half bit.
    half: u32,
}

impl Bus {
    fn line(&self, mask: u32, high: bool) {
        if high {
            self.sio.gpio_hi_oe_clr().write(|w| unsafe { w.bits(mask) });
            if mask == SCL {
                while self.sio.gpio_hi_in().read().bits() & SCL == 0 {} // clock stretching
            }
        } else {
            self.sio.gpio_hi_oe_set().write(|w| unsafe { w.bits(mask) });
        }
        cortex_m::asm::delay(self.half);
    }

    fn start(&self) {
        self.line(SDA, true);
        self.line(SCL, true);
        self.line(SDA, false);
        self.line(SCL, false);
    }

    fn stop(&self) {
        self.line(SDA, false);
        self.line(SCL, true);
        self.line(SDA, true);
    }

    /// Sends a byte; `before_ack` runs after the 8th clock falls. Returns whether it was acknowledged.
    fn write(&self, byte: u8, before_ack: impl FnOnce()) -> bool {
        for bit in (0..8).rev() {
            self.line(SDA, byte >> bit & 1 != 0);
            self.line(SCL, true);
            self.line(SCL, false);
        }
        before_ack();
        self.line(SDA, true);
        self.line(SCL, true);
        let ack = self.sio.gpio_hi_in().read().bits() & SDA == 0;
        self.line(SCL, false);
        ack
    }
}
