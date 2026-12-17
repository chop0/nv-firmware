//! The timed outputs, GPIO0 to GPIO27. Each is a [`Line`]: drive it directly, or lend it to a [`Routing`] so
//! playback drives it. Names ([`Signal`]s) are defined by the board each line goes to: `mw`, `pulsar`, and [`ttl`] here.
use crate::{
    drivers::{mw, pulsar},
    pac,
};
use core::{fmt, future::poll_fn, task::Poll};

/// A named GPIO. Use `.bit()` to build playback event masks: `pulsar::EN[0].bit() | ttl::OUT[1].bit()`.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Signal {
    gpio: u8,
    name: &'static str,
}

impl Signal {
    pub const fn new(gpio: u8, name: &'static str) -> Self {
        assert!(gpio < 28, "timed signals are GPIO0 to GPIO27");
        Self { gpio, name }
    }

    const fn input(gpio: u8, name: &'static str) -> Self {
        Self { gpio, name }
    }

    pub const fn gpio(self) -> u8 {
        self.gpio
    }

    pub const fn bit(self) -> u32 {
        1 << self.gpio
    }

    pub const fn name(self) -> &'static str {
        self.name
    }
}

impl fmt::Debug for Signal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (GPIO{})", self.name, self.gpio)
    }
}

/// The four buffered TTL outputs on BNC J1 to J4.
pub mod ttl {
    use super::Signal;

    pub const OUT: [Signal; 4] = [
        Signal::new(24, "TTL_OUT0"),
        Signal::new(25, "TTL_OUT1"),
        Signal::new(26, "TTL_OUT2"),
        Signal::new(27, "TTL_OUT3"),
    ];

    /// The four buffered TTL inputs on BNC J5 to J8.
    pub const IN: [Signal; 4] = [
        Signal::input(28, "TTL_IN0"),
        Signal::input(29, "TTL_IN1"),
        Signal::input(30, "TTL_IN2"),
        Signal::input(31, "TTL_IN3"),
    ];

    pub struct Lines {
        pub out: [super::Line; 4],
        pub input: [super::Input; 4],
    }

    impl Lines {
        pub(crate) fn claim() -> Self {
            Self {
                out: OUT.map(super::Line::claim),
                input: IN.map(super::Input::claim),
            }
        }

        pub fn all(&mut self) -> impl Iterator<Item = &mut super::Line> {
            self.out.iter_mut()
        }
    }
}

/// Every timed output on the baseboard, grouped by the board it goes to.
pub struct Signals {
    pub mw: mw::Lines,
    pub pulsar: pulsar::Lines,
    pub ttl: ttl::Lines,
}

impl Signals {
    /// Once per boot, after [`super::Baseboard::new`] has made GPIO0 to GPIO27 plain outputs.
    pub(crate) fn claim() -> Self {
        Self {
            mw: mw::Lines::claim(),
            pulsar: pulsar::Lines::claim(),
            ttl: ttl::Lines::claim(),
        }
    }

    /// Every line, for routing them all at once.
    pub fn all(&mut self) -> impl Iterator<Item = &mut Line> {
        self.mw.all().chain(self.pulsar.all()).chain(self.ttl.all())
    }
}

/// The name of whatever is on `gpio`, for messages.
pub fn name(gpio: u8) -> &'static str {
    mw::ALL.iter().chain(pulsar::ALL.iter()).chain(ttl::OUT.iter()).find(|s| s.gpio == gpio).map_or("?", |s| s.name)
}

/// One timed output. While it isn't lent to a [`Routing`], it is a plain GPIO output.
pub struct Line {
    signal: Signal,
}

impl Line {
    /// Only [`Signals::claim`] makes lines, once per GPIO, after it has set the pin up as an output.
    pub(crate) fn claim(signal: Signal) -> Self {
        Self { signal }
    }

    pub fn signal(&self) -> Signal {
        self.signal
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

    /// `Routing::new().with(&mut signals.pulsar.en[0]).with(&mut signals.ttl.out[1])`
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

/// One incoming signal. Edges are latched in hardware, so one arriving while you are busy isn't lost (but several
/// arriving while you are busy count as one).
pub struct Input {
    signal: Signal,
}

impl Input {
    pub(crate) fn claim(signal: Signal) -> Self {
        Self { signal }
    }

    pub fn signal(&self) -> Signal {
        self.signal
    }

    pub fn is_high(&self) -> bool {
        sio().gpio_in().read().bits() & self.signal.bit() != 0
    }

    /// Waits for the next edge after this call.
    pub async fn wait(&mut self, edge: Edge) {
        let (register, mask) = self.latch(edge);
        let io = io();
        io.intr(register).write(|w| unsafe { w.bits(mask) }); // forget edges from before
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
