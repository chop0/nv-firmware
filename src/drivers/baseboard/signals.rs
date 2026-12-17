//! The timed outputs, GPIO0 to GPIO27. Each is a [`Line`]: drive it directly, or lend it to a [`Routing`] so
//! playback drives it. Each board names its own lines in its `signals` module; the TTL BNCs are here.
use crate::{
    drivers::{mw::signals as mw, pulsar::signals as pulsar},
    pac,
    sequencing::compile::{COUNT_GPIO, Count},
};
use core::{fmt, future::poll_fn, task::Poll};

/// Timed by the PIO, in whole system-clock cycles: GPIO0 to 11 and 20 to 27.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pio;

/// Timed by HSTX, in fractions of a cycle too: GPIO12 to 19.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hstx;

/// How finely a signal can be timed. `Offset` is what a calibration takes for it: whole cycles (`i32`) for
/// [`Pio`], fractional cycles (`f64`) for [`Hstx`].
pub trait Kind: sealed::Sealed + Copy {
    type Offset: Copy;
    const HSTX: bool;
}

impl Kind for Pio {
    type Offset = i32;
    const HSTX: bool = false;
}

impl Kind for Hstx {
    type Offset = f64;
    const HSTX: bool = true;
}

mod sealed {
    pub trait Sealed {}
    impl Sealed for super::Pio {}
    impl Sealed for super::Hstx {}
}

/// A named GPIO: `mw::I_EN.0`, `pulsar::DIR[3]`, `TTL_BNC_OUT[1]`. Its kind ([`Pio`] or [`Hstx`]) is part of its
/// type. `.bit()` gives its playback mask bit.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Signal<K = Pio> {
    gpio: u8,
    name: &'static str,
    kind: K,
}

impl Signal<Pio> {
    pub const fn pio(gpio: u8, name: &'static str) -> Self {
        assert!(
            gpio < 28 && !(gpio >= 12 && gpio <= 19),
            "PIO signals are GPIO0 to 11 and 20 to 27"
        );
        Self { gpio, name, kind: Pio }
    }

    const fn input(gpio: u8, name: &'static str) -> Self {
        Self { gpio, name, kind: Pio }
    }
}

impl Signal<Hstx> {
    pub const fn hstx(gpio: u8, name: &'static str) -> Self {
        assert!(gpio >= 12 && gpio <= 19, "HSTX signals are GPIO12 to 19");
        Self { gpio, name, kind: Hstx }
    }
}

impl<K: Copy> Signal<K> {
    pub const fn gpio(self) -> u8 {
        self.gpio
    }

    /// For a burst's `count` step: count this signal's rising edges in bins of `bin_cycles` (even, at least 6).
    pub const fn every(self, bin_cycles: u32) -> Count {
        Count::new(self.gpio, bin_cycles)
    }

    pub const fn bit(self) -> u32 {
        1 << self.gpio
    }

    pub const fn name(self) -> &'static str {
        self.name
    }
}

impl<K> fmt::Debug for Signal<K> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (GPIO{})", self.name, self.gpio)
    }
}

/// Buffered TTL BNC outputs, J1 to J4.
pub const TTL_BNC_OUT: [Signal; 4] = [
    Signal::pio(24, "TTL_OUT0"),
    Signal::pio(25, "TTL_OUT1"),
    Signal::pio(26, "TTL_OUT2"),
    Signal::pio(27, "TTL_OUT3"),
];
/// Buffered TTL BNC inputs, J5 to J8.
pub const TTL_BNC_IN: [Signal; 4] = [
    Signal::input(28, "TTL_IN0"),
    Signal::input(29, "TTL_IN1"),
    Signal::input(30, "TTL_IN2"),
    Signal::input(31, "TTL_IN3"),
];

/// The baseboard's own lines: the TTL BNCs.
pub struct BaseboardSignals {
    pub ttl_bnc_out: [Line; 4],
    pub ttl_bnc_in: [Input; 4],
}

impl BaseboardSignals {
    /// Once per boot, after [`super::Baseboard::new`] has set the pins up.
    pub(crate) fn claim() -> Self {
        Self {
            ttl_bnc_out: TTL_BNC_OUT.map(Line::claim),
            ttl_bnc_in: TTL_BNC_IN.map(Input::claim),
        }
    }
}

/// The name of whatever is on `gpio`, for messages.
pub fn name(gpio: u8) -> &'static str {
    let pio = [
        &mw::I_DIR[..],
        &mw::Q_DIR,
        &mw::SPARE,
        &pulsar::DIR,
        &TTL_BNC_OUT,
        &[mw::I_EN.2, mw::Q_EN.2],
        &[Signal::pio(COUNT_GPIO, "count trigger, RFU1_MW")],
    ];
    let hstx = [&pulsar::EN[..], &[mw::I_EN.0, mw::I_EN.1, mw::Q_EN.0, mw::Q_EN.1]];
    let pio = pio.into_iter().flatten().map(|s| (s.gpio, s.name));
    pio.chain(hstx.into_iter().flatten().map(|s| (s.gpio, s.name))).find(|&(g, _)| g == gpio).map_or("?", |(_, n)| n)
}

/// One timed output. While it isn't lent to a [`Routing`], it is a plain GPIO output.
pub struct Line {
    pub signal: Signal<()>,
}

impl Line {
    /// Only [`Signals::claim`] makes lines, once per GPIO, after it has set the pin up as an output.
    pub(crate) fn claim<K>(signal: Signal<K>) -> Self {
        Self {
            signal: Signal {
                gpio: signal.gpio,
                name: signal.name,
                kind: (),
            },
        }
    }

    /// Method-call auto-(de)referencing turns whatever [`routing!`](crate::routing) is given into one `&mut Line`.
    #[doc(hidden)]
    pub fn lend(&mut self) -> &mut Self {
        self
    }

    /// Lets a line stand in for its signal in [`burst!`](crate::burst): `+aom`.
    pub fn gpio(&self) -> u8 {
        self.signal.gpio
    }

    pub fn set_high(&mut self) {
        sio().gpio_out_set().write(|w| unsafe { w.bits(self.signal.bit()) });
    }

    pub fn set_low(&mut self) {
        sio().gpio_out_clr().write(|w| unsafe { w.bits(self.signal.bit()) });
    }

    pub fn set(&mut self, high: bool) {
        if high { self.set_high() } else { self.set_low() }
    }

    /// The level this line drives when it isn't routed.
    pub fn is_set_high(&self) -> bool {
        sio().gpio_out().read().bits() & self.signal.bit() != 0
    }

    fn connect(&self, function: Function) {
        set_function(self.signal.gpio, function);
    }
}

impl fmt::Debug for Line {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.signal.fmt(f)
    }
}

/// `routing![out0, signals.pulsar.en[0]]`: lends each line to a new [`Routing`]. Each can be a `Line`, a
/// `&mut Line` (reborrowed, so it's usable again once the routing drops).
#[macro_export]
macro_rules! routing {
    ($($line:expr),* $(,)?) => {
        $crate::drivers::baseboard::signals::Routing::new()$(.with($line.lend()))*
    };
}

/// The lines playback may drive. Lines are lent (`&mut`), so nothing else can touch them until the routing is
/// dropped, at which point they become plain outputs again at the level they had before.
#[derive(Default)]
pub struct Routing<'a> {
    lines: [Option<&'a mut Line>; 28],
}

impl<'a> Routing<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Routing::new().with(&mut signals.pulsar.en[0]).with(&mut signals.baseboard.ttl_bnc_out[1])`, or [`routing!`](crate::routing).
    pub fn with(mut self, line: &'a mut Line) -> Self {
        self.add(line);
        self
    }

    /// `routing.add_all(signals.pulsar.all())`
    pub fn with_all(mut self, lines: impl IntoIterator<Item = &'a mut Line>) -> Self {
        for line in lines {
            self.add(line);
        }
        self
    }

    pub fn add(&mut self, line: &'a mut Line) {
        let gpio = line.signal.gpio;
        line.connect(if (12..20).contains(&gpio) {
            Function::Hstx
        } else {
            Function::Pio0
        });
        self.lines[gpio as usize] = Some(line);
    }

    /// GPIO bit mask of the routed lines.
    pub fn mask(&self) -> u32 {
        self.lines.iter().flatten().fold(0, |mask, line| mask | line.signal.bit())
    }
}

impl Drop for Routing<'_> {
    fn drop(&mut self) {
        for line in self.lines.iter().flatten() {
            line.connect(Function::Sio);
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) enum Function {
    Hstx = 0, // the PAC calls F0 "JTAG"; on GPIO12 to GPIO19 it is HSTX
    I2c = 3,
    Sio = 5,
    Pio0 = 6,
}

/// Switch which peripheral drives a pad. The pad itself was set up by [`super::Baseboard::new`].
pub(crate) fn set_function(gpio: u8, function: Function) {
    let io = unsafe { &*pac::IO_BANK0::ptr() };
    io.gpio(gpio as usize).gpio_ctrl().modify(|_, w| unsafe { w.funcsel().bits(function as u8) });
}

fn sio() -> &'static pac::sio::RegisterBlock {
    unsafe { &*pac::SIO::ptr() }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    Rising,
    Falling,
}

/// One incoming signal. Edges are latched in hardware, so one arriving while you are busy (between waits, say
/// during playback) isn't lost; several arriving while you are busy count as one.
pub struct Input {
    signal: Signal,
}

impl Input {
    pub(crate) fn claim(signal: Signal) -> Self {
        let input = Self { signal };
        for edge in [Edge::Rising, Edge::Falling] {
            let (register, mask) = input.latch(edge);
            io().intr(register).write(|w| unsafe { w.bits(mask) }); // nothing from before boot counts
        }
        input
    }

    pub fn signal(&self) -> Signal {
        self.signal
    }

    /// For a burst's `count` step: count this input's rising edges in bins of `bin_cycles` (even, at least 6).
    pub fn every(&self, bin_cycles: u32) -> Count {
        self.signal.every(bin_cycles)
    }

    pub fn is_high(&self) -> bool {
        sio().gpio_in().read().bits() & self.signal.bit() != 0
    }

    /// Waits for an edge, or returns at once if one arrived since the last wait.
    pub async fn wait(&mut self, edge: Edge) {
        let (register, mask) = self.latch(edge);
        let io = io();
        poll_fn(|_| {
            if io.intr(register).read().bits() & mask != 0 {
                io.intr(register).write(|w| unsafe { w.bits(mask) });
                return Poll::Ready(());
            }
            // The interrupt wakes the executor; `on_interrupt` masks it again once it fires.
            cortex_m::interrupt::free(|_| {
                io.proc0_inte(register).modify(|r, w| unsafe { w.bits(r.bits() | mask) });
            });
            Poll::Pending
        })
        .await
    }

    /// Calls `f` on every `edge`, forever. Run it alongside other work with `support::join`, or race it against a
    /// stop condition. `f` runs in the app's task, not an interrupt, so it may borrow app state.
    pub async fn on(&mut self, edge: Edge, mut f: impl FnMut()) {
        loop {
            self.wait(edge).await;
            f();
        }
    }

    /// (INTR/INTE register index, bit) of this pin's edge latch.
    fn latch(&self, edge: Edge) -> (usize, u32) {
        let gpio = usize::from(self.signal.gpio);
        let bit = match edge {
            Edge::Falling => 2, // EDGE_LOW
            Edge::Rising => 3,  // EDGE_HIGH
        };
        (gpio / 8, 1 << ((gpio % 8) * 4 + bit))
    }
}

/// IO_IRQ_BANK0: mask whatever fired (the waiting future clears the latch) and wake the executor.
pub fn on_interrupt() {
    let io = io();
    for register in 0..6 {
        let fired = io.proc0_ints(register).read().bits();
        if fired != 0 {
            io.proc0_inte(register).modify(|r, w| unsafe { w.bits(r.bits() & !fired) });
        }
    }
    cortex_m::asm::sev();
}

fn io() -> &'static pac::io_bank0::RegisterBlock {
    unsafe { &*pac::IO_BANK0::ptr() }
}
