use crate::{board::ClockProfile, drivers::baseboard as board};
use core::{future::poll_fn, task::Poll};

use super::compile::{Burst, COUNT_GPIO, Error, Event, MARKER_GPIO};
use crate::drivers::baseboard::signals::{self, Function, Routing, set_function};
use pio::{Assembler, JmpCondition, OutDestination, Program, RP2040_MAX_PROGRAM_SIZE, WaitSource};
use rp235x_hal::{
    dma::{
        CH0, CH1, Channel, ReadTarget, SingleChannel, WriteTarget,
        single_buffer::{Config, Transfer},
    },
    pac::{HSTX_CTRL, HSTX_FIFO, PIO0, RESETS, dma::ch::ch_ctrl_trig::TREQ_SEL_A},
    pio::{
        Buffers, PIO, PIO0SM0, PIOBuilder, PIOExt, PinDir, PinState, Running, Rx, StateMachine, Tx, UninitStateMachine,
    },
};

pub struct Playback {
    pio: PIO<PIO0>,
    sm0: Option<UninitStateMachine<PIO0SM0>>,
    hstx: HSTX_CTRL,
    fifo: Option<HstxFifo>,
    pio_channel: Option<Channel<CH0>>,
    hstx_channel: Option<Channel<CH1>>,
}

impl Playback {
    pub fn new(
        pio: PIO0,
        hstx: HSTX_CTRL,
        fifo: HSTX_FIFO,
        pio_channel: Channel<CH0>,
        hstx_channel: Channel<CH1>,
        resets: &mut RESETS,
    ) -> Self {
        let (pio, sm0, _, _, _) = pio.split(resets);
        Self {
            pio,
            sm0: Some(sm0),
            hstx,
            fifo: Some(HstxFifo(fifo)),
            pio_channel: Some(pio_channel),
            hstx_channel: Some(hstx_channel),
        }
    }

    /// Gets a burst (from [`burst!`](crate::burst) or [`Burst::compile`]) ready to go: PIO waiting on the start marker, both DMA channels
    /// feeding their FIFOs. Nothing moves until [`Loaded::play`]; dropping the [`Loaded`] instead cancels it.
    /// Lines the burst drives that aren't in `routing` hold still, with a logged warning. GPIO12 (MW_Q1_EN)
    /// carries the 4-cycle HSTX start marker, routed or not; so a burst that drives it can't play unless it's routed.
    pub fn load<'a>(
        &'a mut self,
        routing: &'a Routing<'a>,
        burst: impl Into<Burst<'a>>,
    ) -> crate::error::Result<Loaded<'a>> {
        let burst = burst.into();
        if burst.pio.words.is_empty() || burst.hstx.is_empty() {
            crate::bail!("playback: the burst is empty");
        }
        let unrouted = burst.touched & !routing.mask();
        if unrouted & 1 << MARKER_GPIO != 0 {
            crate::bail!(
                "playback: the sequence drives GPIO12 ({}); route it",
                signals::name(MARKER_GPIO)
            );
        }
        if unrouted != 0 {
            crate::log!("playback: warning: these lines aren't routed, so their events are skipped:");
            for gpio in (0..28).filter(|gpio| unrouted & 1 << gpio != 0) {
                crate::log!("  {} (GPIO{})", signals::name(gpio), gpio);
            }
        }
        // PIO starts on the marker HSTX puts on GPIO12, so that pad needs HSTX for the run even when unrouted.
        let marker = Pad::lend(MARKER_GPIO, Function::Hstx, routing.mask() & 1 << MARKER_GPIO == 0);
        initialize_hstx(&self.hstx);

        let program = self.pio.install(&pulse_program(burst.pio.lead_cycles)).expect("one pulse program fits in PIO");
        let (mut sm, rx, tx) = PIOBuilder::from_installed_program(program)
            .out_pins(0, board::PIO_OUTPUT_PINS)
            .buffers(Buffers::OnlyTx)
            .autopull(true)
            .build(self.sm0.take().expect("playback owns SM0"));
        sm.clear_fifos();
        sm.set_pins((0..board::PIO_OUTPUT_PINS).map(|pin| (pin, PinState::Low)));
        sm.set_pindirs((0..board::PIO_OUTPUT_PINS).map(|pin| (pin, PinDir::Output)));
        // A counting burst raises the count trigger pin itself; it's low now, so the counter sees one clean rise.
        let count_trigger = Pad::lend(COUNT_GPIO, Function::Pio0, burst.count.is_some());
        let sm = sm.start();
        let pull_address = sm.instruction_address();

        let mut pio_channel = self.pio_channel.take().expect("DMA channel is idle");
        pio_channel.enable_irq0();
        let pio_dma = Config::new(pio_channel, DmaWords(burst.pio.words), tx).start();
        let mut hstx_channel = self.hstx_channel.take().expect("DMA channel is idle");
        hstx_channel.enable_irq0();
        let fifo = self.fifo.take().expect("HSTX FIFO is idle");
        let hstx_dma = Config::new(hstx_channel, DmaWords(burst.hstx), fifo).start();

        // The PIO has taken its first word and is waiting on the marker.
        while sm.instruction_address() == pull_address {}

        Ok(Loaded {
            playback: self,
            sm: Some((sm, rx)),
            tx: None,
            pio_dma: Some(pio_dma),
            hstx_dma: Some(hstx_dma),
            _marker: marker,
            _count_trigger: count_trigger,
            _routing: routing,
        })
    }
}

/// A burst ready to start. [`Self::play`] it, or drop it to cancel.
pub struct Loaded<'a> {
    playback: &'a mut Playback,
    sm: Option<(StateMachine<PIO0SM0, Running>, Rx<PIO0SM0>)>,
    tx: Option<Tx<PIO0SM0>>,
    pio_dma: Option<Transfer<Channel<CH0>, DmaWords<'a>, Tx<PIO0SM0>>>,
    hstx_dma: Option<Transfer<Channel<CH1>, DmaWords<'a>, HstxFifo>>,
    _marker: Pad,
    _count_trigger: Pad,
    /// The routed lines stay lent until the burst is over.
    _routing: &'a Routing<'a>,
}

impl Loaded<'_> {
    /// Starts HSTX (whose marker starts the PIO) and waits until the last level is on the pins.
    pub async fn play(mut self) {
        self.playback.hstx.csr().modify(|_, w| w.en().set_bit());
        poll_fn(|_| {
            let pio = self.pio_dma.as_ref().is_none_or(Transfer::is_done);
            let hstx = self.hstx_dma.as_ref().is_none_or(Transfer::is_done);
            if pio && hstx { Poll::Ready(()) } else { Poll::Pending }
        })
        .await;
        self.finish_dma();
        let tx = self.tx.as_ref().expect("DMA returned the PIO FIFO");
        let fifo = &self.playback.fifo.as_ref().expect("DMA returned the HSTX FIFO").0;
        wait_for_outputs(tx, fifo).await;
    }

    /// Hands the DMA channels and FIFOs back, aborting transfers that haven't finished.
    fn finish_dma(&mut self) {
        if let Some(transfer) = self.pio_dma.take() {
            let (mut channel, _, tx) = if transfer.is_done() {
                transfer.wait()
            } else {
                transfer.abort()
            };
            channel.disable_irq0();
            self.playback.pio_channel = Some(channel);
            self.tx = Some(tx);
        }
        if let Some(transfer) = self.hstx_dma.take() {
            let (mut channel, _, fifo) = if transfer.is_done() {
                transfer.wait()
            } else {
                transfer.abort()
            };
            channel.disable_irq0();
            self.playback.hstx_channel = Some(channel);
            self.playback.fifo = Some(fifo);
        }
    }
}

impl Drop for Loaded<'_> {
    fn drop(&mut self) {
        self.playback.hstx.csr().modify(|_, w| w.en().clear_bit());
        self.finish_dma();
        let (sm, rx) = self.sm.take().expect("PIO program is running");
        let (sm0, program) = sm.uninit(rx, self.tx.take().expect("DMA returned the PIO FIFO"));
        self.playback.sm0 = Some(sm0);
        self.playback.pio.uninstall(program);
    }
}

impl<'a> Burst<'a> {
    /// Compiles `events` at `profile`'s clock speeds: the profile the sequence was written for, which must be the
    /// one set when it plays. Lines the sequence drives get checked against the routing at [`Playback::load`].
    pub fn compile(
        events: &[Event],
        profile: &ClockProfile,
        pio_words: &'a mut [u32],
        hstx_words: &'a mut [u32],
    ) -> Result<Self, Error> {
        Self::compile_at(
            events,
            profile.system_clock.to_Hz(),
            profile.hstx_hz(),
            pio_words,
            hstx_words,
        )
    }
}

/// Lends a pad to a peripheral for one run, then hands it back as a plain output.
struct Pad(Option<u8>);

impl Pad {
    fn lend(gpio: u8, function: Function, lend: bool) -> Self {
        if lend {
            set_function(gpio, function);
        }
        Self(lend.then_some(gpio))
    }
}

impl Drop for Pad {
    fn drop(&mut self) {
        if let Some(gpio) = self.0 {
            set_function(gpio, Function::Sio);
        }
    }
}

async fn wait_for_outputs(tx: &Tx<PIO0SM0>, fifo: &HSTX_FIFO) {
    tx.clear_stalled_flag();
    poll_fn(|cx| {
        if tx.has_stalled() && fifo.stat().read().empty().bit_is_set() {
            Poll::Ready(())
        } else {
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    })
    .await;
    // HSTX still has two shift clocks and its DDR output pipeline to drain.
    cortex_m::asm::delay(16);
}

fn pulse_program(lead_cycles: u8) -> Program<RP2040_MAX_PROGRAM_SIZE> {
    let mut asm = Assembler::new();
    let mut next_block = asm.label();
    let mut hold = asm.label();
    let mut end = asm.label();

    asm.pull(false, true);
    asm.wait(0, WaitSource::GPIO, MARKER_GPIO, false);
    asm.wait_with_delay(1, WaitSource::GPIO, MARKER_GPIO, false, lead_cycles);

    asm.bind(&mut next_block);
    asm.out(OutDestination::PINS, 32);
    asm.out(OutDestination::X, 32);

    asm.bind(&mut hold);
    asm.jmp(JmpCondition::XDecNonZero, &mut hold);

    asm.bind(&mut end);
    asm.assemble_with_wrap(end, next_block)
}

fn initialize_hstx(hstx: &HSTX_CTRL) {
    // Safety: each modify is one uninterrupted read-modify-write; no interrupt handler touches RESETS, and the
    // only other users (init and clock-profile changes) run on this same thread.
    let resets = unsafe { &*RESETS::ptr() };
    resets.reset().modify(|_, w| w.hstx().set_bit());
    resets.reset().modify(|_, w| w.hstx().clear_bit());
    while resets.reset_done().read().hstx().bit_is_clear() {}

    macro_rules! lane {
        ($bit:ident, $index:expr) => {
            hstx.$bit().write(|w| unsafe { w.sel_p().bits($index).sel_n().bits(8 + $index) });
        };
    }
    lane!(bit0, 0);
    lane!(bit1, 1);
    lane!(bit2, 2);
    lane!(bit3, 3);
    lane!(bit4, 4);
    lane!(bit5, 5);
    lane!(bit6, 6);
    lane!(bit7, 7);
    // The compiler emits expander commands. RAW words pass unshifted, one per output-register refill; RAW_REPEAT
    // re-sends its word. N_SHIFTS > 1 gives the expander time to pop commands with no gap (datasheet 12.11.5).
    hstx.expand_shift().write(|w| unsafe { w.raw_shift().bits(0).raw_n_shifts().bits(1) });
    hstx.csr().write(|w| unsafe { w.expand_en().set_bit().shift().bits(16).n_shifts().bits(2) });
}

struct HstxFifo(HSTX_FIFO);

// Safety: DMA writes u32 words to one fixed peripheral register, paced by its TX request.
unsafe impl WriteTarget for HstxFifo {
    type TransmittedWord = u32;

    fn tx_treq() -> Option<u8> {
        Some(TREQ_SEL_A::HSTX.into())
    }
    fn tx_address_count(&mut self) -> (u32, u32) {
        (self.0.fifo().as_ptr() as u32, u32::MAX)
    }
    fn tx_increment(&self) -> bool {
        false
    }
}

// Private DMA source for the arrays owned by run's pinned async frame.
// Each DmaTransfer finishes or aborts its channel before those arrays can be dropped.
struct DmaWords<'a>(&'a [u32]);

unsafe impl ReadTarget for DmaWords<'_> {
    type ReceivedWord = u32;
    fn rx_treq() -> Option<u8> {
        None
    }
    fn rx_address_count(&self) -> (u32, u32) {
        (self.0.as_ptr() as u32, self.0.len() as u32)
    }
    fn rx_increment(&self) -> bool {
        true
    }
}
