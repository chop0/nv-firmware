//! Counts rising edges on an input in fixed bins. A burst's `count` step starts it: playback raises the count
//! trigger pin ([`COUNT_GPIO`], a spare line) at that step and PIO1 starts on its rise. The pin's edge and the
//! counted input both come through the same 2-cycle input synchroniser, so bin 0 starts within a cycle or two of
//! the step (check on a scope; a [`Calibration`](super::Calibration) offset on the input moves it).
//!
//! Usually through [`Baseboard::count`](crate::drivers::baseboard::Baseboard::count) and
//! [`count_now`](crate::drivers::baseboard::Baseboard::count_now).
//!
//! The PIO samples the pin every 2 cycles, except for gaps of up to 4 cycles after each rising edge and at each bin
//! boundary. Pulses at least 6 cycles high and 6 low are always counted (40 ns at 150 MHz); shorter ones can fall in
//! a gap (in simulation, 2-3 cycle pulses lost ~2% at 150-cycle bins, ~20% at 20-cycle bins).
//! ponytail: one input per run; more inputs means one state machine and DMA channel each.
use crate::{bail, error::Result};
use core::{future::poll_fn, task::Poll};
use pio::{Assembler, InSource, JmpCondition, MovDestination, MovOperation, MovSource, WaitSource};
use rp235x_hal::{
    dma::{
        CH2, CH3, Channel, SingleChannel, WriteTarget,
        single_buffer::{Config, Transfer},
    },
    pac::{DMA, PIO1, RESETS},
    pio::{PIO, PIO1SM0, PIOBuilder, PIOExt, Running, Rx, StateMachine, Tx, UninitStateMachine},
};

use super::compile::{COUNT_GPIO, Count};

pub struct Counter {
    pio: PIO<PIO1>,
    sm0: Option<UninitStateMachine<PIO1SM0>>,
    channel: Option<Channel<CH2>>,
    /// Stops the state machine when the last bin is in; see [`Self::start`].
    _stop: Channel<CH3>,
}

impl Counter {
    pub fn new(pio: PIO1, channel: Channel<CH2>, stop: Channel<CH3>, resets: &mut RESETS) -> Self {
        let (pio, sm0, _, _, _) = pio.split(resets);
        Self {
            pio,
            sm0: Some(sm0),
            channel: Some(channel),
            _stop: stop,
        }
    }

    /// Fills `bins` from the `count` step of the burst that plays next. Then [`Armed::finish`].
    pub fn arm<'a>(&'a mut self, count: Count, bins: &'a mut [u32]) -> Result<Armed<'a>> {
        self.start(count, bins, true)
    }

    /// Fills `bins` starting right away. Then [`Armed::finish`].
    pub fn now<'a>(&'a mut self, count: Count, bins: &'a mut [u32]) -> Result<Armed<'a>> {
        self.start(count, bins, false)
    }

    fn start<'a>(&'a mut self, count: Count, bins: &'a mut [u32], on_trigger: bool) -> Result<Armed<'a>> {
        if bins.is_empty() {
            bail!("counter: no bins");
        }
        let program = self.pio.install(&count_program(on_trigger)).expect("the count program fits in PIO1");
        let (sm, rx, mut tx) = PIOBuilder::from_installed_program(program)
            .jmp_pin(count.input)
            .autopush(true)
            .push_threshold(32)
            .build(self.sm0.take().expect("the counter owns SM0"));
        tx.write((count.bin_cycles - 6) / 2); // see count_program
        let mut channel = self.channel.take().expect("DMA channel is idle");
        channel.enable_irq0();
        let dma = Config::new(channel, rx, Bins(bins)).start();
        // Left running after the last bin, the state machine fills its FIFO within four more bins and stalls, which
        // looks just like DMA falling behind. So channel 2 chains to channel 3, whose one write stops it.
        static STOP_SM0: u32 = 1; // CTRL.SM_ENABLE, state machine 0
        let channels = unsafe { &*DMA::ptr() };
        let stop = channels.ch(3);
        unsafe {
            stop.ch_read_addr().write(|w| w.bits(&raw const STOP_SM0 as u32));
            stop.ch_write_addr().write(|w| w.bits(PIO1::ptr() as u32 + 0x3000)); // CTRL's atomic-clear alias
            stop.ch_trans_count().write(|w| w.bits(1));
            // The AL1 alias: set up without starting. Chained to itself, so it ends there.
            stop.ch_al1_ctrl()
                .write(|w| w.en().set_bit().data_size().size_word().treq_sel().permanent().chain_to().bits(3));
            channels.ch(2).ch_al1_ctrl().modify(|_, w| w.chain_to().bits(3));
        }
        Ok(Armed {
            counter: self,
            sm: Some((sm.start(), tx)),
            dma: Some(dma),
        })
    }
}

/// A count waiting for its trigger or running. [`Self::finish`] it, or drop it to cancel.
pub struct Armed<'a> {
    counter: &'a mut Counter,
    sm: Option<(StateMachine<PIO1SM0, Running>, Tx<PIO1SM0>)>,
    dma: Option<Transfer<Channel<CH2>, Rx<PIO1SM0>, Bins<'a>>>,
}

impl Armed<'_> {
    /// Waits until every bin is in. Fails if a bin was too short for DMA to keep up (counts were held back).
    pub async fn finish(mut self) -> Result<()> {
        poll_fn(|_| {
            if self.dma.as_ref().is_some_and(Transfer::is_done) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        let stalled = self.stop();
        if stalled {
            bail!("counter: DMA fell behind; use longer bins");
        }
        Ok(())
    }

    /// Hands PIO1 and the DMA channel back, turning raw samples into counts. Returns whether the PIO ever stalled.
    fn stop(&mut self) -> bool {
        let Some(transfer) = self.dma.take() else { return false };
        let (mut channel, rx, Bins(bins)) = if transfer.is_done() {
            transfer.wait()
        } else {
            transfer.abort()
        };
        channel.disable_irq0();
        self.counter.channel = Some(channel);
        let (sm, tx) = self.sm.take().expect("the count program is running");
        let (sm0, program) = sm.uninit(rx, tx);
        self.counter.sm0 = Some(sm0);
        self.counter.pio.uninstall(program);
        // The PIO counts X down from !0 and pushes it at each bin's end; counts are the differences.
        let mut previous = !0u32;
        for bin in bins.iter_mut() {
            (previous, *bin) = (*bin, previous.wrapping_sub(*bin));
        }
        let pio = unsafe { &*PIO1::ptr() };
        let stalled = pio.fdebug().read().rxstall().bits() & 1 != 0;
        pio.fdebug().write(|w| unsafe { w.rxstall().bits(1) });
        stalled
    }
}

impl Drop for Armed<'_> {
    fn drop(&mut self) {
        self.stop();
    }
}

/// One sample per 2 cycles; Y counts samples down, X counts edges down and is never reset. A rising edge takes 4
/// cycles (sample, X--, two Y--) so it stands for two samples. At Y's end the bin's X is pushed (3 cycles) and Y
/// reloaded from OSR = n, so a bin is n + 1 samples + 3 cycles + 1 delay = 2n + 6 cycles. The one place that ends
/// a bin a cycle late (first Y-- of an edge) skips the delay.
fn count_program(on_trigger: bool) -> pio::Program<{ pio::RP2040_MAX_PROGRAM_SIZE }> {
    let mut asm = Assembler::new();
    let [mut low, mut rise, mut rise2, mut rise3, mut high, mut high2] = [(); 6].map(|_| asm.label());

    asm.pull(false, true);
    asm.mov(MovDestination::X, MovOperation::Invert, MovSource::NULL);
    asm.mov(MovDestination::Y, MovOperation::None, MovSource::OSR);
    if on_trigger {
        // Bin 0 starts on the cycle after the trigger pin's rise is seen.
        asm.wait(0, WaitSource::GPIO, COUNT_GPIO, false);
        asm.wait(1, WaitSource::GPIO, COUNT_GPIO, false);
    }

    // Ends a bin, then carries on in `state`. `late`: this bin's last sample came a cycle late.
    macro_rules! end_bin {
        ($state:expr, $late:expr) => {
            asm.r#in(InSource::X, 32);
            asm.mov(MovDestination::Y, MovOperation::None, MovSource::OSR);
            asm.jmp_with_delay(JmpCondition::Always, $state, if $late { 0 } else { 1 });
        };
    }
    asm.bind(&mut low);
    asm.jmp(JmpCondition::PinHigh, &mut rise);
    asm.jmp(JmpCondition::YDecNonZero, &mut low);
    end_bin!(&mut low, false);
    asm.bind(&mut rise);
    asm.jmp(JmpCondition::XDecNonZero, &mut rise2); // counts; lands on rise2 either way
    asm.bind(&mut rise2);
    asm.jmp(JmpCondition::YDecNonZero, &mut rise3);
    end_bin!(&mut high, true);
    asm.bind(&mut rise3);
    asm.jmp(JmpCondition::YDecNonZero, &mut high);
    end_bin!(&mut high, false);
    asm.bind(&mut high);
    asm.jmp(JmpCondition::PinHigh, &mut high2);
    asm.jmp(JmpCondition::YDecNonZero, &mut low);
    end_bin!(&mut low, false);
    asm.bind(&mut high2);
    asm.jmp(JmpCondition::YDecNonZero, &mut high);
    end_bin!(&mut high, false);
    asm.assemble_program()
}

// Private DMA destination for the caller's bins; Armed finishes or aborts the channel before the borrow ends.
struct Bins<'a>(&'a mut [u32]);

unsafe impl WriteTarget for Bins<'_> {
    type TransmittedWord = u32;
    fn tx_treq() -> Option<u8> {
        None
    }
    fn tx_address_count(&mut self) -> (u32, u32) {
        (self.0.as_mut_ptr() as u32, self.0.len() as u32)
    }
    fn tx_increment(&self) -> bool {
        true
    }
}
