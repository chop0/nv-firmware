//! The SDK apps get: [`Board`] and its fields.
pub mod alarm;
pub mod console;
pub mod controller;

use crate::{
    block_async, drivers,
    drivers::{
        baseboard::{Baseboard, Wiring, set_i2c_timing, signals::BaseboardSignals},
        mw::{Mw, signals::MwSignals},
        pulsar::{Pulsar, signals::PulsarSignals},
    },
    pac::{CLOCKS, Interrupt, PLL_SYS, PLL_USB, Peripherals, RESETS, XOSC},
};
use console::Console;
use controller::{Controller, CoreVoltage};
use cortex_m::peripheral::NVIC;
use fugit::HertzU32;
use rp235x_hal::{
    Clock, Sio, Timer, Watchdog,
    clocks::ClocksManager,
    gpio::Pins,
    pll::{Locked, PLLConfig, PhaseLockedLoop, common_configs::PLL_SYS_150MHZ},
    usb::UsbBus,
    xosc::{CrystalOscillator, Stable},
};

/// Every timed line, grouped by the board it goes to. Separate from the board drivers, so lending lines to a
/// routing doesn't tie up the drivers.
pub struct Signals {
    pub baseboard: BaseboardSignals,
    pub mw: MwSignals,
    pub pulsar: PulsarSignals,
}

impl Signals {
    /// Every output line, for routing them all at once.
    pub fn all(&mut self) -> impl Iterator<Item = &mut drivers::baseboard::signals::Line> {
        let Self { baseboard, mw, pulsar } = self;
        baseboard.ttl_bnc_out.iter_mut().chain(mw.all()).chain(pulsar.all())
    }
}

pub const XOSC_FREQ: HertzU32 = HertzU32::MHz(12);

/// The USB PLL makes 96 MHz: halved for USB, and whole for clk_sys while the system PLL restarts.
const PLL_USB_96MHZ: PLLConfig = PLLConfig {
    vco_freq: HertzU32::MHz(1440),
    refdiv: 1,
    post_div1: 5,
    post_div2: 3,
};

pub struct ClockProfile {
    pub system_pll: PLLConfig,
    pub core_voltage: CoreVoltage,
    pub system_clock: HertzU32,
}

impl ClockProfile {
    /// HSTX runs from the undivided PLL; this is how many DDR half-clocks fit in one system clock.
    pub const fn ddr_slots(&self) -> u32 {
        2 * (self.hstx_hz() / self.system_clock.to_Hz())
    }

    /// HSTX runs from the undivided system PLL.
    pub const fn hstx_hz(&self) -> u32 {
        let pll = &self.system_pll;
        pll.vco_freq.to_Hz() / pll.post_div1 as u32 / pll.post_div2 as u32
    }

    /// Convert a delay in microseconds to the number of system clock cycles it takes.
    pub const fn micros_to_cycles(&self, micros: u32) -> u32 {
        let sys_hz = self.system_clock.to_Hz();
        let cycles = (micros as u64 * sys_hz as u64) / 1_000_000;
        cycles as u32
    }
}

pub const CLOCK_PROFILE_BASE: ClockProfile = ClockProfile {
    system_pll: PLL_SYS_150MHZ,
    core_voltage: CoreVoltage::V1_10,
    system_clock: HertzU32::MHz(150),
};

pub const CLOCK_PROFILE_OVERCLOCKED: ClockProfile = ClockProfile {
    system_pll: PLLConfig {
        vco_freq: HertzU32::MHz(1002),
        refdiv: 2,
        post_div1: 1,
        post_div2: 1,
    },
    system_clock: HertzU32::MHz(501),
    core_voltage: CoreVoltage::V1_60,
};

pub struct Board {
    pub mcu: Controller,
    pub baseboard: Baseboard,
    pub console: Console,
    /// Every timed line, by board: `signals.baseboard`, `signals.mw`, `signals.pulsar`.
    pub signals: Signals,
    /// Microwave I/Q module settings; its timed lines are `signals.mw`.
    pub mw: Mw,
    /// PULSAR gradient driver settings; its timed lines are `signals.pulsar`.
    pub pulsar: Pulsar,
}

impl Board {
    /// Once per boot. PULSAR is made safe and every MW level set to 0 V. Without 20 V over USB-PD it still starts;
    /// `baseboard.husb238a.contract_volts()` says what it got.
    pub async fn start() -> crate::error::Result<Board> {
        let mut device = Peripherals::take().unwrap();
        let resets = &mut device.RESETS;

        let (mut clocks, xosc, pll_sys, pll_usb) =
            init_crystal_and_plls(device.CLOCKS, device.XOSC, device.PLL_SYS, device.PLL_USB, resets).await;
        clocks.init_default(&xosc, &pll_sys, &pll_usb).expect("Failed to initialise clocks");
        // init_default runs these straight from the USB PLL, which is 96 MHz here.
        clocks.usb_clock.configure_clock(&pll_usb, HertzU32::MHz(48)).unwrap();
        clocks.adc_clock.configure_clock(&pll_usb, HertzU32::MHz(48)).unwrap();
        // init_default leaves HSTX off and puts clk_peri on PLL_SYS, which overclocking would drag along.
        clocks.hstx_clock.configure_clock(&pll_sys, pll_sys.operating_frequency()).unwrap();
        clocks.peripheral_clock.configure_clock(&xosc, XOSC_FREQ).unwrap();
        crate::log!("Crystal and PLLs initialised");
        crate::storage::flash::init(&clocks.system_clock); // quad XIP, before the drive reads it

        let mut watchdog = Watchdog::new(device.WATCHDOG);
        watchdog.enable_tick_generation(XOSC_FREQ.to_MHz() as u16); // timer ticks come from clk_ref
        let timer = Timer::new_timer0(device.TIMER0, resets, &clocks);
        alarm::init();

        let sio = Sio::new(device.SIO);
        let wiring = Wiring {
            pins: Pins::new(device.IO_BANK0, device.PADS_BANK0, sio.gpio_bank0, resets),
            i2c0: device.I2C0,
            pio0: device.PIO0,
            pio1: device.PIO1,
            hstx: device.HSTX_CTRL,
            hstx_fifo: device.HSTX_FIFO,
            dma: device.DMA,
        };
        // Before anything async: I2C and the alarm wake the executor through these.
        unsafe {
            NVIC::unmask(Interrupt::I2C0_IRQ);
            NVIC::unmask(Interrupt::DMA_IRQ_0);
            NVIC::unmask(Interrupt::TIMER0_IRQ_0);
            NVIC::unmask(Interrupt::USBCTRL_IRQ);
            NVIC::unmask(Interrupt::IO_IRQ_BANK0);
        }
        let mut baseboard = Baseboard::new(wiring, &clocks.system_clock, resets).await?;
        let mut signals = Signals {
            baseboard: BaseboardSignals::claim(),
            mw: MwSignals::claim(),
            pulsar: PulsarSignals::claim(),
        };
        // First, before the seconds PD can take: a reset of the RP2350 alone leaves PULSAR as the last run had it.
        let mut pulsar = Pulsar::new(baseboard.i2c);
        if let Err(error) = pulsar.make_safe(&mut signals.pulsar).await {
            crate::log!("PULSAR not fitted ({error})");
        }
        // PULSAR needs 20 V. Without it everything else still runs, so the console comes up on a 5 V port.
        if let Err(error) = baseboard.request_20v().await {
            crate::log!("{error}");
        }
        let mut mw = Mw::new(baseboard.i2c);
        if !mw.find_dacs(&clocks.system_clock).await? {
            crate::log!("MW module not fitted");
        }

        // UsbBus takes the USB clock by value, so the other clocks get kept one by one.
        let console = Console::start(UsbBus::new(
            device.USB,
            device.USB_DPRAM,
            clocks.usb_clock,
            true,
            resets,
        ))
        .await;

        Ok(Board {
            signals,
            mcu: Controller {
                xosc,
                system_clock: clocks.system_clock,
                reference_clock: clocks.reference_clock,
                hstx_clock: clocks.hstx_clock,
                pll_sys,
                pll_usb,
                resets: device.RESETS,
                powman: device.POWMAN,
                watchdog,
                timer,
            },
            mw,
            pulsar,
            baseboard,
            console,
        })
    }

    /// Switch clk_sys, HSTX and the core voltage. The I2C bus keeps its speed.
    pub async fn set_clock_profile(&mut self, profile: &ClockProfile) {
        let _bus = self.baseboard.i2c.lock().await; // no transfer in flight while clk_sys moves
        let _usb = console::USB.lock().await; // the drive reads flash, whose timing is wrong until the end
        self.mcu.set_clock_profile(profile).await;
        set_i2c_timing(&self.mcu.system_clock);
        crate::storage::flash::set_timing(&self.mcu.system_clock);
    }
}

async fn init_crystal_and_plls(
    clocks: CLOCKS,
    xosc: XOSC,
    pll_sys: PLL_SYS,
    pll_usb: PLL_USB,
    resets: &mut RESETS,
) -> (
    ClocksManager,
    CrystalOscillator<Stable>,
    PhaseLockedLoop<Locked, PLL_SYS>,
    PhaseLockedLoop<Locked, PLL_USB>,
) {
    let mut clocks = ClocksManager::new(clocks);
    // A debugger reset leaves clk_sys on PLL_SYS; restarting that PLL under the CPU locks it up. Go back to ROSC first.
    block_async!(clocks.system_clock.reset_source_await()).await.unwrap();
    block_async!(clocks.reference_clock.reset_source_await()).await.unwrap();

    let xosc = CrystalOscillator::new(xosc).initialize(XOSC_FREQ, 64).unwrap();
    let sys_pll = PhaseLockedLoop::new(pll_sys, XOSC_FREQ, PLL_SYS_150MHZ).unwrap().initialize(resets);
    let usb_pll = PhaseLockedLoop::new(pll_usb, XOSC_FREQ, PLL_USB_96MHZ).unwrap().initialize(resets);

    let token = block_async!(xosc.await_stabilization()).await.unwrap();
    let xosc = xosc.get_stable(token);
    let token = block_async!(sys_pll.await_lock()).await.unwrap();
    let sys_pll = sys_pll.get_locked(token);
    let token = block_async!(usb_pll.await_lock()).await.unwrap();
    let usb_pll = usb_pll.get_locked(token);

    (clocks, xosc, sys_pll, usb_pll)
}
