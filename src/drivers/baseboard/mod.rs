//! Everything on the baseboard outside the RP2350: the PD sink, the I2C bus it sits on, and the pulse outputs.
pub mod signals;

use super::{FixedPdo, Husb238a};
use crate::sequencing::{Burst, Count, Counter, Playback};
use crate::{
    anyhow, bail,
    board::alarm,
    error::Result,
    pac::{DMA, HSTX_CTRL, HSTX_FIFO, I2C0, PIO0, PIO1, RESETS},
    shared,
    support::Shared,
};
use fugit::HertzU32;
use rp235x_hal::{
    Clock, I2C,
    clocks::SystemClock,
    dma::DMAExt,
    gpio::{
        FunctionI2C, Pin, PinState, Pins, PullUp,
        bank0::{Gpio32, Gpio33},
    },
};
use rtt_target::rprintln;
use signals::Routing;

/// GPIO0 to GPIO27, the timed outputs.
pub const PIO_OUTPUT_PINS: u8 = 28;
const I2C_FREQ: u32 = 100_000;

pub type I2CPins = (Pin<Gpio32, FunctionI2C, PullUp>, Pin<Gpio33, FunctionI2C, PullUp>);
pub type I2CBus = I2C<I2C0, I2CPins>;

pub struct Baseboard {
    pub i2c: Shared<I2CBus>,
    pub husb238a: Husb238a<I2CBus>,
    pub playback: Playback,
    /// Counts TTL input pulses in bins, alongside playback.
    pub counter: Counter,
}

/// The MCU peripherals the baseboard is wired to.
pub(crate) struct Wiring {
    pub pins: Pins,
    pub i2c0: I2C0,
    pub pio0: PIO0,
    pub pio1: PIO1,
    pub hstx: HSTX_CTRL,
    pub hstx_fifo: HSTX_FIFO,
    pub dma: DMA,
}

impl Baseboard {
    /// Once per boot. clk_sys clocks the I2C block. Asks for 20 V over USB-PD (PULSAR needs it) and carries on
    /// without it, so the console still comes up on a 5 V port; `husb238a.contract_volts()` says what it got.
    /// The I2C0 and TIMER0 interrupts must already be unmasked.
    pub(crate) async fn new(wiring: Wiring, system_clock: &SystemClock, resets: &mut RESETS) -> Result<Self> {
        let (sda, scl) = set_up_pins(wiring.pins);
        let i2c = shared!(
            I2CBus = I2CBus::i2c0_with_external_pull_up(
                wiring.i2c0,
                sda,
                scl,
                HertzU32::Hz(I2C_FREQ),
                resets,
                system_clock.freq()
            )
        );
        let dma = wiring.dma.split(resets);
        let playback = Playback::new(wiring.pio0, wiring.hstx, wiring.hstx_fifo, dma.ch0, dma.ch1, resets);
        let mut baseboard = Self {
            i2c,
            husb238a: Husb238a::new(i2c),
            playback,
            counter: Counter::new(wiring.pio1, dma.ch2, resets),
        };
        if let Err(error) = baseboard.request_20v().await {
            rprintln!("{}", error.as_str());
        }
        Ok(baseboard)
    }

    /// Plays `burst` on the lines in `routing` and waits for it to end. A `count` step in it does nothing here.
    pub async fn play<'a>(&'a mut self, routing: &'a Routing<'a>, burst: impl Into<Burst<'a>>) -> Result<()> {
        self.playback.load(routing, burst)?.play().await;
        Ok(())
    }

    /// Plays `burst` and returns what its `count` step counted: the `N` bins from that step on.
    /// `let bins: [u32; 256] = baseboard.count(&routing![aom], &burst).await?;`
    pub async fn count<'a, const N: usize>(
        &'a mut self,
        routing: &'a Routing<'a>,
        burst: impl Into<Burst<'a>>,
    ) -> Result<[u32; N]> {
        let burst = burst.into();
        let Some(count) = burst.count else {
            bail!("count: this burst has no `count` step");
        };
        let mut bins = [0; N];
        let loaded = self.playback.load(routing, &burst)?;
        let armed = self.counter.arm(count, &mut bins)?;
        loaded.play().await;
        armed.finish().await?;
        Ok(bins)
    }

    /// Counts right now, with nothing playing: `baseboard.count_now(spad_in.every(1000)).await?`.
    pub async fn count_now<const N: usize>(&mut self, count: Count) -> Result<[u32; N]> {
        let mut bins = [0; N];
        self.counter.now(count, &mut bins)?.finish().await?;
        Ok(bins)
    }

    /// Negotiates the 20 V contract and waits for it; an `Err` says why there isn't one.
    pub async fn request_20v(&mut self) -> Result<()> {
        let pd = &mut self.husb238a;
        let i2c = |error| anyhow!("PD: HUSB238A I2C error {error:?}");
        pd.enable().await.map_err(i2c)?;
        if !pd.capabilities_received().await.map_err(i2c)? {
            pd.request_capabilities().await.map_err(i2c)?;
        }
        // The source's capabilities take ~1 s to arrive after enable.
        for _ in 0..20 {
            if let Some(current_ma) = pd.max_current_ma(FixedPdo::V20).await.map_err(i2c)? {
                pd.request(FixedPdo::V20).await.map_err(i2c)?;
                rprintln!("PD: requested 20 V, source max {} mA", current_ma);
                // Offered isn't granted: wait for the contract itself.
                for _ in 0..10 {
                    alarm::delay_us(100_000).await;
                    if pd.contract_volts().await.map_err(i2c)? == Some(20) {
                        return Ok(());
                    }
                }
                let volts = pd.contract_volts().await.map_err(i2c)?;
                bail!("PD: asked for 20 V but the contract is {volts:?} V");
            }
            alarm::delay_us(100_000).await;
        }
        bail!("PD: the USB-C source doesn't offer 20 V")
    }
}

/// I2C is clocked by clk_sys, so its dividers need redoing after a clock change. Same maths as the HAL's constructor.
/// Hold the bus lock while clk_sys changes and until this has run.
pub(crate) fn set_i2c_timing(system_clock: &SystemClock) {
    let sys_hz = system_clock.freq().to_Hz();
    let i2c = unsafe { &*I2C0::ptr() };
    let period = (sys_hz + I2C_FREQ / 2) / I2C_FREQ;
    let lcnt = period * 3 / 5;
    let hcnt = period - lcnt;
    i2c.ic_enable().write(|w| w.enable().disabled());
    unsafe {
        i2c.ic_fs_scl_hcnt().write(|w| w.ic_fs_scl_hcnt().bits(hcnt as u16));
        i2c.ic_fs_scl_lcnt().write(|w| w.ic_fs_scl_lcnt().bits(lcnt as u16));
        i2c.ic_fs_spklen().write(|w| w.ic_fs_spklen().bits(if lcnt < 16 { 1 } else { (lcnt / 16) as u8 }));
        i2c.ic_sda_hold().modify(|_, w| w.ic_sda_tx_hold().bits((sys_hz * 3 / 10_000_000 + 1) as u16));
    }
    i2c.ic_enable().write(|w| w.enable().enabled());
}

/// Every timed output starts as a plain output, low: every module output off, nothing routed to playback.
fn set_up_pins(pins: Pins) -> I2CPins {
    macro_rules! output {
        ($state:expr, $($pin:ident),+) => { $(pins.$pin.into_push_pull_output_in_state($state);)+ };
    }
    output!(
        PinState::Low,
        gpio0,
        gpio1,
        gpio2,
        gpio3,
        gpio4,
        gpio5,
        gpio6,
        gpio7,
        gpio8,
        gpio9,
        gpio10,
        gpio11,
        gpio12,
        gpio13,
        gpio14,
        gpio15,
        gpio16,
        gpio17,
        gpio18,
        gpio19,
        gpio20,
        gpio21,
        gpio22,
        gpio23,
        gpio24,
        gpio25,
        gpio26,
        gpio27
    );
    // DAC_nLDAC0 to 2 for the MW board's DACs: idle high (the module pulls them up too).
    output!(PinState::High, gpio34, gpio35, gpio36);
    // TTL inputs, BNC J5 to J8 (buffered on the baseboard).
    pins.gpio28.into_floating_input();
    pins.gpio29.into_floating_input();
    pins.gpio30.into_floating_input();
    pins.gpio31.into_floating_input();

    (
        pins.gpio32.into_function().into_pull_type(),
        pins.gpio33.into_function().into_pull_type(),
    )
}
